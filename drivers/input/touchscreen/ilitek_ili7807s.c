// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Ilitek ILI7807S SPI touchscreen: the touch part of the TXD panel of some Samsung
 * Galaxy A22 5G (SM-A226B) units.
 *
 * SPI framing, the firmware download into the controller's RAM and the report layout
 * follow Ilitek's GPL ilitek_v3 driver of Samsung's SM-A226B sources
 * (drivers/input/touchscreen/mediatek/ILI7807S; Copyright (C) 2011 ILI Technology
 * Corporation, author Dicky Chiang), as does the experimental mainline driver for the
 * ILI7807 of the Moto G60 (ilitek-hanoip-spi.c of eng-brener/hanoip-mainline,
 * GPL-2.0-or-later) this one started from. Only the bundled firmware goes into the
 * controller's RAM: no flash programming, no factory (MP) interfaces, no gestures.
 *
 * Display and touch are one chip. The panel driver (panel-txd-ili7807s-a22x) owns its
 * resets, the touch reset included, and pulses that right before its init commands;
 * this driver never resets the chip. It binds only on the native ILI7807S panel path
 * (mtk_a22x_display_select.ili_native=1): on the bootloader's framebuffer nothing would
 * initialise the panel again. There it follows the panel and loads the firmware each
 * time the panel has been prepared, as the vendor driver does after the panel init
 * (ili_resume_by_ddi()), and again when the controller stops acknowledging reads
 * (ili_spi_recovery()).
 */

#include <linux/bits.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <drm/drm_panel.h>

#define ILI_PANEL_TOKEN		"ili7807s_fhdp_wt_dsi_vdo_cphy_90hz_txd"
/* mtk-a22x-display-select gives the panel this compatible only with ili_native=1. */
#define ILI_PANEL_COMPATIBLE	"txd,ili7807s-a22x"
/* Korean units: the vendor driver loads FW_TDDI_TRUNK_FB_EA1.ili there, not bundled here. */
#define ILI_BOARD_EA1		"androidboot.board_id=S96806EA1"

/* SPI framing, vendor ilitek_v3_spi.c. */
#define ILI_SPI_WRITE		0x82
#define ILI_SPI_READ		0x83
#define ILI_SPI_ACK		0xa3
#define ILI_SPI_MAX_HZ		10000000	/* vendor SPI_CLK: TP_SPI_CLK_10M */

/* ICE mode, vendor ilitek_v3_ic.c. */
#define ILI_ICE_ENTER		0x25
#define ILI_ICE_EXIT		0x1b
#define ILI_ICE_WRITE		0x25
#define ILI_PID_ADDR		0x4009c		/* TDDI_PID_ADDR */
#define ILI_CHIP_ID		0x7807		/* ILI7807_CHIP */
#define ILI_CODE_RESET_ADDR	0x40040
#define ILI_CODE_RESET		0xae

/* Firmware commands, vendor ilitek_v3.h (P5_X_*); protocol 5.6. */
#define ILI_READ_DATA_CTRL	0xf6
#define ILI_GET_FW_VERSION	0x21
#define ILI_FW_VERSION_LEN	9
#define ILI_MODE_CONTROL	0xf0
#define ILI_DEMO_FORMAT		0x00

/* Demo-mode reports: ID, ten 4-byte points, checksum (vendor ili_report_ap_mode()). */
#define ILI_SLOTS		10
#define ILI_REPORT_LEN		43
#define ILI_REPORT_ID		0x5a
#define ILI_TPD_RANGE		2048		/* TPD_WIDTH, TPD_HEIGHT */
#define ILI_WIDTH		1080
#define ILI_HEIGHT		2408

#define ILI_CHUNK		2048		/* vendor SPI_UPGRADE_LEN when it splits */
#define ILI_VERIFY_CHUNK	1024
#define ILI_XFER		(ILI_CHUNK + 8)
#define ILI_LOAD_ATTEMPTS	3		/* vendor ili_fw_upgrade() */
#define ILI_VERSION_ATTEMPTS	5
#define ILI_MAX_RECOVERIES	3

/* .ili file: vendor ilitek_tddi_fw_ili_convert() and ilitek_tddi_fw_update_block_info(). */
#define ILI_FILE_HEADER		256
#define ILI_HDR_TAGS		4		/* 0xB0 tags: 24-bit RAM address, block */
#define ILI_HDR_BLOCK_MAP	129
#define ILI_HDR_BLOCK_NUM	131
#define ILI_HDR_BLOCKS		132		/* 24-bit start and end per block */
#define ILI_BLOCK_SLOTS		17		/* FW_BLOCK_INFO_NUM */
#define ILI_BLOCK_AP		1
#define ILI_BLOCK_DATA		2
#define ILI_BLOCK_TUNING	3
#define ILI_DLM_START		0x20610		/* DLM_START_ADDRESS */
#define ILI_INFO_OFFSET		0x4f		/* INFO_HEX_ST_ADDR, back from the AP end */
#define ILI_INFO_LEN		76
#define ILI_FW_VERSION		0x30000600
#define ILI_CORE_VERSION	0x01050000

/*
 * FW_TDDI_TRUNK_FB.ili of Samsung's SM-A226B GPL sources, byte for byte. Its vendor
 * driver includes it from ilitek_v3_fw.h, whose notice reads: "ILITEK Touch IC driver.
 * Copyright (C) 2011 ILI Technology Corporation. Author: Dicky Chiang
 * <dicky_chiang@ilitek.com>. This program is free software; you can redistribute it
 * and/or modify it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or (at your option)
 * any later version."
 */
static const u8 ili_firmware[] = {
#include "firmware/ILI7807S_txd.ili"
};

struct ili_block {
	u32 addr;		/* in the controller's RAM */
	const u8 *data;
	u32 len;
};

struct ili7807s_ts {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct ili_block blocks[3];	/* AP, DATA, TUNING */
	u8 *tx, *rx;
	bool ice;

	/* Serialises loads with the panel's callbacks; irq_on tracks enable_irq(). */
	struct mutex lock;
	struct work_struct fw_work;
	struct drm_panel_follower follower;
	bool panel_on, irq_on, running;
	unsigned int recoveries;
};

/* LK names the panel as a bare word of the command line. */
static bool ili_cmdline_word(const char *word)
{
	const char *cmdline = saved_command_line, *p;
	size_t len = strlen(word);

	if (!cmdline)
		return false;
	for (p = cmdline; (p = strstr(p, word)); p += len)
		if ((p == cmdline || p[-1] == ' ') && (!p[len] || p[len] == ' '))
			return true;
	return false;
}

static bool ili_panel_selected(void)
{
	if (!ili_cmdline_word(ILI_PANEL_TOKEN))
		return false;
	/* Another panel of this board named as well: leave the controller to its driver. */
	return !strstr(saved_command_line, "hx83112f") &&
	       !strstr(saved_command_line, "nt36672c") &&
	       !strstr(saved_command_line, "ft8722");
}

static bool ili_native_panel(struct device *dev)
{
	struct device_node *panel = of_parse_phandle(dev->of_node, "panel", 0);
	bool native = panel && of_device_is_compatible(panel, ILI_PANEL_COMPATIBLE) &&
		      of_device_is_available(panel);

	of_node_put(panel);
	return native;
}

static int ili_transfer(struct ili7807s_ts *ts, size_t txlen, size_t rxlen)
{
	size_t offset = ts->ice ? 1 : 3;
	size_t len = rxlen ? offset + rxlen : txlen;
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = rxlen ? ts->rx : NULL,
		.len = len,
	};
	int ret;

	if (len > ILI_XFER || txlen > len)
		return -EINVAL;
	memset(ts->tx + txlen, 0, len - txlen);
	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	if (ret)
		return ret;
	/* Outside ICE mode the controller acknowledges a read in its second byte. */
	if (rxlen && !ts->ice && ts->rx[1] != ILI_SPI_ACK)
		return -EIO;
	return 0;
}

/* Reads answer 0x83 with two status bytes (ACK 0xa3), in ICE mode with none. */
static int ili_read(struct ili7807s_ts *ts, void *data, size_t size)
{
	int ret;

	ts->tx[0] = ILI_SPI_READ;
	ret = ili_transfer(ts, 1, size);
	if (!ret)
		memcpy(data, ts->rx + (ts->ice ? 1 : 3), size);
	return ret;
}

/* A firmware command: 0x82, 16-bit length, payload (vendor ili_spi_wrapper()). */
static int ili_write(struct ili7807s_ts *ts, const u8 *data, size_t size)
{
	if (size > ILI_CHUNK)
		return -EINVAL;
	ts->tx[0] = ILI_SPI_WRITE;
	ts->tx[1] = size >> 8;
	ts->tx[2] = size;
	memcpy(ts->tx + 3, data, size);
	return ili_transfer(ts, size + 3, 0);
}

static int ili_ice_control(struct ili7807s_ts *ts, bool enable)
{
	int ret;

	ts->tx[0] = ILI_SPI_WRITE;
	ts->tx[1] = enable ? ILI_ICE_ENTER : ILI_ICE_EXIT;
	ts->tx[2] = 0x62;
	ts->tx[3] = 0x10;
	ts->tx[4] = 0x18;
	ret = ili_transfer(ts, 5, 0);
	if (!ret)
		ts->ice = enable;
	return ret;
}

static void ili_ice_header(struct ili7807s_ts *ts, u32 addr)
{
	ts->tx[0] = ILI_SPI_WRITE;
	ts->tx[1] = ILI_ICE_WRITE;
	ts->tx[2] = addr;
	ts->tx[3] = addr >> 8;
	ts->tx[4] = addr >> 16;
}

static int ili_ice_write(struct ili7807s_ts *ts, u32 addr, const void *data, size_t size)
{
	if (size > ILI_CHUNK)
		return -EINVAL;
	ili_ice_header(ts, addr);
	memcpy(ts->tx + 5, data, size);
	return ili_transfer(ts, size + 5, 0);
}

static int ili_ice_read(struct ili7807s_ts *ts, u32 addr, void *data, size_t size)
{
	int ret;

	ili_ice_header(ts, addr);
	ret = ili_transfer(ts, 5, 0);
	return ret ? ret : ili_read(ts, data, size);
}

/* Compares the controller's RAM at addr with expect, size bytes at most ILI_VERIFY_CHUNK. */
static int ili_ice_verify(struct ili7807s_ts *ts, u32 addr, const u8 *expect, size_t size)
{
	int ret;

	ili_ice_header(ts, addr);
	ret = ili_transfer(ts, 5, 0);
	if (ret)
		return ret;
	ts->tx[0] = ILI_SPI_READ;
	ret = ili_transfer(ts, 1, size);
	if (ret)
		return ret;
	return memcmp(ts->rx + 1, expect, size) ? -EBADMSG : 0;
}

/* Finds the AP, DATA and TUNING blocks as the vendor driver does and checks the image. */
static int ili_parse_firmware(struct device *dev, struct ili_block *blocks)
{
	static const u8 wanted[] = { ILI_BLOCK_AP, ILI_BLOCK_DATA, ILI_BLOCK_TUNING };
	const u8 *hdr = ili_firmware, *fw = ili_firmware + ILI_FILE_HEADER, *info;
	const size_t size = sizeof(ili_firmware) - ILI_FILE_HEADER;
	u32 fixed[ILI_BLOCK_SLOTS] = { }, start[ILI_BLOCK_SLOTS] = { }, end[ILI_BLOCK_SLOTS] = { };
	unsigned int map, count, i;

	BUILD_BUG_ON(sizeof(ili_firmware) <= ILI_FILE_HEADER);
	map = get_unaligned_be16(hdr + ILI_HDR_BLOCK_MAP);
	count = hdr[ILI_HDR_BLOCK_NUM];
	if (!map || !count || count >= ILI_BLOCK_SLOTS)
		return -EINVAL;

	for (i = 0; i < ILI_BLOCK_SLOTS; i++) {
		const u8 *tag = hdr + ILI_HDR_TAGS + 4 * i;
		u32 addr = get_unaligned_be24(tag);

		if (!tag[3] || !addr)
			continue;
		if (tag[3] >= ILI_BLOCK_SLOTS)
			return -EINVAL;
		fixed[tag[3]] = addr;
	}
	for (i = 0; i + 1 < ILI_BLOCK_SLOTS; i++) {
		if (!(map & BIT(i)))
			continue;
		start[i + 1] = get_unaligned_be24(hdr + ILI_HDR_BLOCKS + 6 * i);
		end[i + 1] = get_unaligned_be24(hdr + ILI_HDR_BLOCKS + 6 * i + 3);
	}

	for (i = 0; i < ARRAY_SIZE(wanted); i++) {
		unsigned int n = wanted[i];
		struct ili_block *b = &blocks[i];
		u32 crc;

		if (!(map & BIT(n - 1)) || end[n] < start[n] || end[n] >= size)
			return -EINVAL;
		b->data = fw + start[n];
		b->len = end[n] - start[n] + 1;
		if (b->len < 8 || b->len % 4)
			return -EINVAL;
		if (fixed[n])
			b->addr = fixed[n];
		else if (n == ILI_BLOCK_AP)
			b->addr = 0;
		else if (n == ILI_BLOCK_DATA)
			b->addr = ILI_DLM_START;
		else
			b->addr = blocks[i - 1].addr + blocks[i - 1].len;
		/* Each block ends with the CRC32 (MSB first, no final inversion) of the rest. */
		crc = crc32_be(~0U, b->data, b->len - 4);
		if (crc != get_unaligned_be32(b->data + b->len - 4))
			return -EBADMSG;
	}

	/* Firmware information near the end of the AP block. */
	if (end[ILI_BLOCK_AP] < ILI_INFO_OFFSET ||
	    end[ILI_BLOCK_AP] - ILI_INFO_OFFSET + ILI_INFO_LEN > size)
		return -EINVAL;
	info = fw + end[ILI_BLOCK_AP] - ILI_INFO_OFFSET;
	/* Host download, coordinates in a 2048 x 2048 range (nReportByPixel clear). */
	if ((info[0] & (BIT(0) | BIT(1))) != BIT(1) ||
	    get_unaligned_le16(info + 16) != ILI_WIDTH ||
	    get_unaligned_le16(info + 18) != ILI_HEIGHT ||
	    get_unaligned_be32(info + 48) != ILI_FW_VERSION ||
	    get_unaligned_be32(info + 68) != ILI_CORE_VERSION)
		return -EINVAL;

	dev_dbg(dev, "firmware %08x: AP %u bytes at %#x, DATA %u at %#x, TUNING %u at %#x\n",
		ILI_FW_VERSION, blocks[0].len, blocks[0].addr, blocks[1].len, blocks[1].addr,
		blocks[2].len, blocks[2].addr);
	return 0;
}

/*
 * Vendor ilitek_tddi_fw_iram_upgrade() after ili_resume_by_ddi(), without the reset:
 * ICE mode, the AP, DATA and TUNING blocks into RAM, code reset, ICE mode off. Every
 * byte is read back instead of the vendor's DMA CRC.
 */
static int ili_load_firmware(struct ili7807s_ts *ts)
{
	struct device *dev = &ts->spi->dev;
	u8 pid[4], code_reset = ILI_CODE_RESET;
	unsigned int i;
	u32 done, n;
	int ret, exit_ret;

	ret = ili_ice_control(ts, true);
	if (ret)
		return ret;
	usleep_range(5000, 6000);

	ret = ili_ice_read(ts, ILI_PID_ADDR, pid, sizeof(pid));
	if (ret)
		goto out;
	if (get_unaligned_le32(pid) >> 16 != ILI_CHIP_ID) {
		dev_err(dev, "not an ILI7807: chip ID %#010x\n", get_unaligned_le32(pid));
		ret = -ENODEV;
		goto out;
	}

	for (i = 0; i < ARRAY_SIZE(ts->blocks); i++) {
		const struct ili_block *b = &ts->blocks[i];

		for (done = 0; done < b->len; done += n) {
			n = min_t(u32, ILI_CHUNK, b->len - done);
			ret = ili_ice_write(ts, b->addr + done, b->data + done, n);
			if (ret)
				goto out;
		}
		for (done = 0; done < b->len; done += n) {
			n = min_t(u32, ILI_VERIFY_CHUNK, b->len - done);
			ret = ili_ice_verify(ts, b->addr + done, b->data + done, n);
			if (ret) {
				dev_err(dev, "RAM check failed at %#x: %d\n", b->addr + done, ret);
				goto out;
			}
		}
	}
	ret = ili_ice_write(ts, ILI_CODE_RESET_ADDR, &code_reset, 1);
out:
	exit_ret = ili_ice_control(ts, false);
	if (!ret)
		ret = exit_ret;
	msleep(20);
	return ret;
}

/*
 * Asks the running firmware for its version (vendor ili_ic_get_fw_ver() without the
 * hex information) and selects demo-mode reports (ili_set_tp_data_len()).
 */
static int ili_check_firmware(struct ili7807s_ts *ts)
{
	static const u8 pre[] = { ILI_READ_DATA_CTRL, ILI_GET_FW_VERSION };
	static const u8 cmd[] = { ILI_GET_FW_VERSION };
	static const u8 demo[] = { ILI_MODE_CONTROL, ILI_DEMO_FORMAT };
	struct device *dev = &ts->spi->dev;
	u8 ver[ILI_FW_VERSION_LEN];
	unsigned int i;
	int ret = -EIO;

	for (i = 0; i < ILI_VERSION_ATTEMPTS; i++) {
		ret = ili_write(ts, pre, sizeof(pre));
		if (!ret) {
			usleep_range(1000, 2000);
			ret = ili_write(ts, cmd, sizeof(cmd));
		}
		/* The vendor driver waits for the interrupt; it stays off until reports. */
		if (!ret) {
			msleep(20);
			ret = ili_read(ts, ver, sizeof(ver));
		}
		if (!ret && ver[0] == ILI_GET_FW_VERSION)
			break;
		if (!ret)
			ret = -EBADMSG;
	}
	if (!ret && get_unaligned_be32(ver + 1) != ILI_FW_VERSION) {
		dev_err(dev, "firmware %*ph is not the one loaded\n", (int)sizeof(ver), ver);
		return -EBADMSG;
	}
	if (ret)
		/* The vendor driver takes the version from the image and asks nothing. */
		dev_warn(dev, "firmware does not answer the version query: %d\n", ret);
	else
		dev_info(dev, "firmware %08x running\n", ILI_FW_VERSION);
	return ili_write(ts, demo, sizeof(demo));
}

static void ili_release_slots(struct ili7807s_ts *ts)
{
	unsigned int i;

	for (i = 0; i < ILI_SLOTS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_inactive(ts->input);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void ili_irq_off(struct ili7807s_ts *ts)
{
	if (!ts->irq_on)
		return;
	disable_irq(ts->spi->irq);
	ts->irq_on = false;
	ili_release_slots(ts);
}

static bool ili_point_empty(const u8 *p)
{
	return p[0] == 0xff && p[1] == 0xff && p[2] == 0xff;
}

/* 12-bit coordinates in a 2048 x 2048 range: x high nibble, y high nibble, x low, y low. */
static unsigned int ili_point_x(const u8 *p)
{
	return ((p[0] & 0xf0) << 4) | p[1];
}

static unsigned int ili_point_y(const u8 *p)
{
	return ((p[0] & 0x0f) << 8) | p[2];
}

static irqreturn_t ili_irq_thread(int irq, void *data)
{
	struct ili7807s_ts *ts = data;
	u8 report[ILI_REPORT_LEN], sum = 0;
	unsigned int i;
	int ret;

	ret = ili_read(ts, report, sizeof(report));
	if (ret == -EIO) {
		/* No acknowledgment: as the vendor driver, load the firmware again. */
		if (!work_pending(&ts->fw_work)) {
			WRITE_ONCE(ts->recoveries, ts->recoveries + 1);
			dev_warn_ratelimited(&ts->spi->dev,
					     "no SPI acknowledgment: loading the firmware again\n");
			schedule_work(&ts->fw_work);
		}
		return IRQ_HANDLED;
	}
	if (ret) {
		dev_err_ratelimited(&ts->spi->dev, "failed to read a report: %d\n", ret);
		return IRQ_HANDLED;
	}

	/* The last byte makes the sum of the report zero. */
	for (i = 0; i < sizeof(report); i++)
		sum += report[i];
	if (sum || report[0] != ILI_REPORT_ID) {
		dev_dbg_ratelimited(&ts->spi->dev, "report rejected: %*ph\n", 4, report);
		return IRQ_HANDLED;
	}
	/* The whole frame is checked before any slot changes. */
	for (i = 0; i < ILI_SLOTS; i++) {
		const u8 *p = report + 1 + 4 * i;

		if (!ili_point_empty(p) &&
		    (ili_point_x(p) >= ILI_TPD_RANGE || ili_point_y(p) >= ILI_TPD_RANGE))
			return IRQ_HANDLED;
	}
	for (i = 0; i < ILI_SLOTS; i++) {
		const u8 *p = report + 1 + 4 * i;
		bool active = !ili_point_empty(p);

		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, active);
		if (active)
			touchscreen_report_pos(ts->input, &ts->prop,
					       ili_point_x(p) * ILI_WIDTH / ILI_TPD_RANGE,
					       ili_point_y(p) * ILI_HEIGHT / ILI_TPD_RANGE, true);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	WRITE_ONCE(ts->recoveries, 0);
	return IRQ_HANDLED;
}

/* With ts->lock held: firmware into the controller, then reports on. */
static int ili_start_locked(struct ili7807s_ts *ts)
{
	struct device *dev = &ts->spi->dev;
	unsigned int attempt;
	int ret = -EIO;

	ili_irq_off(ts);
	ts->running = false;
	for (attempt = 0; attempt < ILI_LOAD_ATTEMPTS; attempt++) {
		ret = ili_load_firmware(ts);
		if (!ret)
			ret = ili_check_firmware(ts);
		if (!ret)
			break;
		dev_warn(dev, "firmware load attempt %u failed: %d\n", attempt + 1, ret);
	}
	if (ret) {
		dev_err(dev, "no firmware after %u attempts: touch off until the panel is prepared again\n",
			ILI_LOAD_ATTEMPTS);
		return ret;
	}
	ts->running = true;
	enable_irq(ts->spi->irq);
	ts->irq_on = true;
	return 0;
}

/* Vendor TP_SUSPEND without gestures: PLL wake-up, then func ctrl "sleep" SLEEP_IN. */
static void ili_sleep_locked(struct ili7807s_ts *ts)
{
	static const u8 wake[] = { 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3 };
	static const u8 sleep_in[] = { 0x01, 0x02, 0x00 };
	int ret;

	if (!ts->running)
		return;
	ts->running = false;
	ret = ili_write(ts, wake, sizeof(wake));
	if (!ret)
		ret = ili_write(ts, sleep_in, sizeof(sleep_in));
	if (ret)
		dev_warn(&ts->spi->dev, "sleep command failed: %d\n", ret);
}

static void ili_fw_work(struct work_struct *work)
{
	struct ili7807s_ts *ts = container_of(work, struct ili7807s_ts, fw_work);

	mutex_lock(&ts->lock);
	/* Nothing to do once the panel has gone off. */
	if (ts->panel_on) {
		if (READ_ONCE(ts->recoveries) <= ILI_MAX_RECOVERIES) {
			ili_start_locked(ts);
		} else {
			ili_irq_off(ts);
			ts->running = false;
			dev_err(&ts->spi->dev,
				"controller keeps failing: touch off until the panel is prepared again\n");
		}
	}
	mutex_unlock(&ts->lock);
}

static int ili_panel_prepared(struct drm_panel_follower *follower)
{
	struct ili7807s_ts *ts = container_of(follower, struct ili7807s_ts, follower);

	mutex_lock(&ts->lock);
	ts->panel_on = true;
	WRITE_ONCE(ts->recoveries, 0);
	mutex_unlock(&ts->lock);
	/* The panel has reset the chip and sent its init; the load does not hold it up. */
	schedule_work(&ts->fw_work);
	return 0;
}

static int ili_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ili7807s_ts *ts = container_of(follower, struct ili7807s_ts, follower);

	cancel_work_sync(&ts->fw_work);
	mutex_lock(&ts->lock);
	ts->panel_on = false;
	ili_irq_off(ts);
	ili_sleep_locked(ts);
	mutex_unlock(&ts->lock);
	return 0;
}

static const struct drm_panel_follower_funcs ili_follower_funcs = {
	.panel_prepared = ili_panel_prepared,
	.panel_unpreparing = ili_panel_unpreparing,
};

static void ili_cancel_work(void *data)
{
	struct ili7807s_ts *ts = data;

	cancel_work_sync(&ts->fw_work);
}

static int ili_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ili7807s_ts *ts;
	unsigned long irq_flags;
	int ret;

	/* Before anything touches the bus: only the native ILI7807S panel path. */
	if (!ili_panel_selected())
		return -ENODEV;
	if (!ili_native_panel(dev)) {
		dev_info(dev, "ILI7807S panel without its native driver (mtk_a22x_display_select.ili_native=1): touch left alone\n");
		return -ENODEV;
	}
	if (strstr(saved_command_line, ILI_BOARD_EA1)) {
		dev_info(dev, "board S96806EA1 takes another ILI7807S firmware: touch left alone\n");
		return -ENODEV;
	}

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ret = ili_parse_firmware(dev, ts->blocks);
	if (ret)
		return dev_err_probe(dev, ret, "bundled firmware rejected\n");

	if (spi->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "missing touchscreen IRQ\n");
	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	spi->max_speed_hz = spi->max_speed_hz ? min_t(u32, spi->max_speed_hz, ILI_SPI_MAX_HZ) :
					       ILI_SPI_MAX_HZ;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure SPI\n");

	ts->spi = spi;
	ts->tx = devm_kzalloc(dev, ILI_XFER, GFP_KERNEL);
	ts->rx = devm_kzalloc(dev, ILI_XFER, GFP_KERNEL);
	if (!ts->tx || !ts->rx)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &ts->lock);
	if (ret)
		return ret;
	INIT_WORK(&ts->fw_work, ili_fw_work);
	ret = devm_add_action_or_reset(dev, ili_cancel_work, ts);
	if (ret)
		return ret;

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "Ilitek ILI7807S Touchscreen";
	ts->input->id.bustype = BUS_SPI;
	input_set_capability(ts->input, EV_KEY, BTN_TOUCH);
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, ILI_WIDTH - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, ILI_HEIGHT - 1, 0, 0);
	input_set_drvdata(ts->input, ts);
	__set_bit(INPUT_PROP_DIRECT, ts->input->propbit);
	touchscreen_parse_properties(ts->input, true, &ts->prop);
	ret = input_mt_init_slots(ts->input, ILI_SLOTS, INPUT_MT_DIRECT);
	if (ret)
		return ret;
	ret = input_register_device(ts->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	irq_flags = irq_get_trigger_type(spi->irq);
	if (irq_flags == IRQ_TYPE_NONE)
		irq_flags = IRQF_TRIGGER_FALLING;
	/* Off until the firmware runs: before it, the controller's answers are not reports. */
	ret = devm_request_threaded_irq(dev, spi->irq, NULL, ili_irq_thread,
					irq_flags | IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");
	spi_set_drvdata(spi, ts);

	ts->follower.funcs = &ili_follower_funcs;
	ret = devm_drm_panel_add_follower(dev, &ts->follower);
	if (ret)
		return dev_err_probe(dev, ret, "cannot follow the display panel\n");
	dev_info(dev, "ILI7807S touchscreen registered, follows its panel\n");
	return 0;
}

static const struct of_device_id ili_of_match[] = {
	{ .compatible = "mediatek,7807s_touch" },
	{ }
};
MODULE_DEVICE_TABLE(of, ili_of_match);

static const struct spi_device_id ili_spi_ids[] = {
	{ "7807s_touch" },
	{ }
};
MODULE_DEVICE_TABLE(spi, ili_spi_ids);

static struct spi_driver ili_driver = {
	.driver = {
		.name = "ilitek-ili7807s-a22x",
		.of_match_table = ili_of_match,
	},
	.id_table = ili_spi_ids,
	.probe = ili_probe,
};
module_spi_driver(ili_driver);

MODULE_DESCRIPTION("Ilitek ILI7807S SPI touchscreen of the Galaxy A22 5G TXD panel");
MODULE_LICENSE("GPL");
