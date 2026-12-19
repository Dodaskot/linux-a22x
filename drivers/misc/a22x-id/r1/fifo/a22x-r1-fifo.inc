// SPDX-License-Identifier: GPL-2.0-only
/* Private k166 mtk_i2c. MT6833 DYA1 v2, one 2+1 WRRD, 8-bit DATA_PORT.
 * AP-DMA EN is sampled with clocks on. No DMA mapping or register
 * writes, warm resets or fallback on this AP channel.
 */
#define R1_MCU_INTR	0x40
#define R1_MCU_ACTIVE	1
#define R1_BUS_ERR	BIT(8)
#define R1_HW_TIMEOUT	BIT(5)
#define R1_INTERRUPTS	(I2C_TRANSAC_COMP | I2C_ARB_LOST | I2C_HS_NACKERR | \
			 I2C_ACKERR | R1_BUS_ERR | R1_HW_TIMEOUT)
#define R1_CONTROL	(I2C_CONTROL_ACKERR_DET_EN | I2C_CONTROL_CLK_EXT_EN)
#define R1_WRRD		(R1_CONTROL | I2C_CONTROL_DIR_CHANGE | I2C_CONTROL_RS)

/* Private AP line only, reserved without sharing under the board lease.
 * On GICv3 disable_irq() can leave a logically disabled line unmasked.
 * A following START may then reach fasteoi before enable_irq(). Require
 * an actual mask and no unaccounted completion. Never clear a pending bit.
 */
static int a22x_irq_quiet(int irq)
{
	bool masked = false, active = true, pending = true;
	int ret;

	if (irq <= 0 || irq_get_trigger_type(irq) != IRQ_TYPE_LEVEL_HIGH)
		return -EXDEV;
	ret = irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked);
	if (!ret)
		ret = irq_get_irqchip_state(irq, IRQCHIP_STATE_ACTIVE, &active);
	if (!ret)
		ret = irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &pending);
	if (ret)
		return ret;
	return masked && !active && !pending ? 0 : -EBUSY;
}

/* Provider clocks held, exclusive AP, no interrupt enabled. Keep the k166
 * clock source. Never reroute a non-AP interrupt, change a clock or
 * silently adopt a pending transaction. v2 MCU_INTR is read in DYA1 dumps.
 */
static int a22x_fifo_idle(struct mtk_i2c *i)
{
	struct a22x_fifo_timing t;
	int ret = a22x_fifo_profile(i, &t);

	if (ret)
		return ret;
	ret = a22x_r1_ap_running(i->dev, i->clocks[I2C_MT65XX_CLK_MAIN].clk,
				  i->clocks[I2C_MT65XX_CLK_DMA].clk);
	if (!ret)
		ret = a22x_irq_quiet(i->a22x_irq);
	if (ret)
		return ret;
	if (readl(i->pdmabase + OFFSET_EN) || readw(i->base + R1_MCU_INTR) != R1_MCU_ACTIVE ||
	    (mtk_i2c_readw(i, OFFSET_START) & I2C_TRANSAC_START) ||
	    mtk_i2c_readw(i, OFFSET_INTR_MASK) || mtk_i2c_readw(i, OFFSET_INTR_STAT))
		return -EBUSY;
	if (mtk_i2c_readw(i, OFFSET_TIMING) != t.high ||
	    mtk_i2c_readw(i, OFFSET_LTIMING) != t.low ||
	    mtk_i2c_readw(i, OFFSET_HS) || mtk_i2c_readw(i, OFFSET_EXT_CONF) != R1_EXT_CONF ||
	    mtk_i2c_readw(i, OFFSET_CLOCK_DIV) != t.divide ||
	    mtk_i2c_readw(i, OFFSET_IO_CONFIG) != I2C_IO_CONFIG_OPEN_DRAIN ||
	    mtk_i2c_readw(i, OFFSET_DELAY_LEN) != R1_DELAY ||
	    mtk_i2c_readw(i, OFFSET_CONTROL) != R1_CONTROL)
		return -ESTALE;
	return 0;
}

static int a22x_fifo_hold(struct mtk_i2c *i, int err)
{
	i->a22x_held = true;
	return err;
}

static int a22x_fifo_transfer(struct mtk_i2c *i, struct i2c_msg *m,
			      int num, int left)
{
	void __iomem *port;
	unsigned long done;
	u16 status, tail;
	u8 value;
	int ret;

	if (num != 2 || left || i->op != I2C_MASTER_WRRD || i->auto_restart ||
	    i->ignore_restart_irq || i->a22x_irq <= 0 ||
	    m[0].flags || m[1].flags != I2C_M_RD || m[0].addr != 0x20 || m[1].addr != 0x20 ||
	    m[0].len != 2 || m[1].len != 1 || !m[0].buf || !m[1].buf ||
	    m[0].buf[0] != 0x07 || (m[0].buf[1] != 0x16 && m[0].buf[1] != 0x17))
		return -EPERM;
	ret = a22x_fifo_idle(i);
	if (ret)
		return a22x_fifo_hold(i, ret);

	port = i->base + i->dev_comp->regs[OFFSET_DATA_PORT];
	i->irq_stat = 0;
	reinit_completion(&i->msg_complete);
	mtk_i2c_writew(i, R1_WRRD, OFFSET_CONTROL);
	mtk_i2c_writew(i, i2c_8bit_addr_from_msg(m), OFFSET_SLAVE_ADDR);
	mtk_i2c_writew(i, I2C_FIFO_ADDR_CLR, OFFSET_FIFO_ADDR_CLR);
	mtk_i2c_writew(i, 2, OFFSET_TRANSFER_LEN);
	mtk_i2c_writew(i, 1, OFFSET_TRANSFER_LEN_AUX);
	mtk_i2c_writew(i, I2C_WRRD_TRANAC_VALUE, OFFSET_TRANSAC_LEN);
	if (mtk_i2c_readw(i, OFFSET_CONTROL) != R1_WRRD ||
	    mtk_i2c_readw(i, OFFSET_SLAVE_ADDR) != 0x40 ||
	    mtk_i2c_readw(i, OFFSET_TRANSFER_LEN) != 2 ||
	    mtk_i2c_readw(i, OFFSET_TRANSFER_LEN_AUX) != 1 ||
	    mtk_i2c_readw(i, OFFSET_TRANSAC_LEN) != I2C_WRRD_TRANAC_VALUE)
		return a22x_fifo_hold(i, -EIO);
	writeb(m[0].buf[0], port);
	writeb(m[0].buf[1], port);
	mtk_i2c_writew(i, R1_INTERRUPTS, OFFSET_INTR_MASK);
	mb();
	mtk_i2c_writew(i, I2C_TRANSAC_START, OFFSET_START);
	/* SPI 114 is level-high. An immediate completion remains pending.
	 * The IRQ cannot race preparation or access a gated controller.
	 */
	enable_irq(i->a22x_irq);
	done = wait_for_completion_timeout(&i->msg_complete, i->adap.timeout);
	disable_irq(i->a22x_irq);
	mtk_i2c_writew(i, 0, OFFSET_INTR_MASK);
	status = READ_ONCE(i->irq_stat);
	tail = mtk_i2c_readw(i, OFFSET_INTR_STAT);
	if (!done || tail || !(status & I2C_TRANSAC_COMP) ||
	    (status & ~(I2C_TRANSAC_COMP | I2C_ACKERR | I2C_HS_NACKERR)) ||
	    (mtk_i2c_readw(i, OFFSET_START) & I2C_TRANSAC_START))
		return a22x_fifo_hold(i, done ? -EIO : -ETIMEDOUT);

	ret = a22x_irq_quiet(i->a22x_irq);
	if (ret)
		return a22x_fifo_hold(i, ret);

	/* Complete NACK: never consume RX, and require the outer observer
	 * to independently confirm electrical idle before the MAIN put.
	 */
	ret = status == I2C_TRANSAC_COMP ? 0 : -ENXIO;
	if (!ret)
		value = readb(port);
	mtk_i2c_writew(i, I2C_FIFO_ADDR_CLR, OFFSET_FIFO_ADDR_CLR);
	mtk_i2c_writew(i, R1_CONTROL, OFFSET_CONTROL);
	if (a22x_fifo_idle(i))
		return a22x_fifo_hold(i, ret ?: -EUCLEAN);
	if (!ret)
		m[1].buf[0] = value;
	return ret;
}

/* The board owner excludes all other masters and proves cold state. The
 * FIFO is independent of the disabled AP-DMA channel. Fail before any write
 * on a mismatched route, inherited activity or unsupported input clock.
 * The MCU route is never changed. DYA1 documents a write to HW_TIMEOUT but
 * does not supply readback semantics, so do not read that register.
 */
static int a22x_fifo_setup(struct mtk_i2c *i)
{
	struct a22x_fifo_timing t;
	int ret = a22x_fifo_profile(i, &t);

	if (ret)
		return ret;
	ret = a22x_r1_ap_running(i->dev, i->clocks[I2C_MT65XX_CLK_MAIN].clk,
				  i->clocks[I2C_MT65XX_CLK_DMA].clk);
	if (!ret)
		ret = a22x_irq_quiet(i->a22x_irq);
	if (ret)
		return ret;
	if (readl(i->pdmabase + OFFSET_EN) || readw(i->base + R1_MCU_INTR) != R1_MCU_ACTIVE ||
	    (mtk_i2c_readw(i, OFFSET_START) & I2C_TRANSAC_START) ||
	    mtk_i2c_readw(i, OFFSET_INTR_MASK) || mtk_i2c_readw(i, OFFSET_INTR_STAT))
		return -EBUSY;
	mtk_i2c_writew(i, 0, OFFSET_INTR_MASK);
	mtk_i2c_writew(i, I2C_SOFT_RST, OFFSET_SOFTRESET);
	mtk_i2c_writew(i, I2C_IO_CONFIG_OPEN_DRAIN, OFFSET_IO_CONFIG);
	mtk_i2c_writew(i, t.high, OFFSET_TIMING);
	mtk_i2c_writew(i, t.low, OFFSET_LTIMING);
	mtk_i2c_writew(i, 0, OFFSET_HS);
	writew(t.timeout, i->base + R1_HW_LOW_LIMIT);
	mtk_i2c_writew(i, t.divide, OFFSET_CLOCK_DIV);
	mtk_i2c_writew(i, R1_CONTROL, OFFSET_CONTROL);
	mtk_i2c_writew(i, R1_EXT_CONF, OFFSET_EXT_CONF);
	mtk_i2c_writew(i, R1_DELAY, OFFSET_DELAY_LEN);
	return a22x_fifo_idle(i);
}
