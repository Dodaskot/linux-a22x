/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_PMU_MARK_H
#define A22X_PMU_MARK_H

#include <linux/i2c.h>
#include <linux/of.h>
#include <linux/sched.h>
#include <linux/string.h>

/* Zero-initialized, embedded, single writer under the existing regmap
 * or adapter mutex. Comparisons only. Never dereference a sampled task.
 */
struct a22x_pmu_mark {
	struct task_struct *actor;
};

const struct a22x_pmu_mark *a22x_r1_pmu_source(struct i2c_client *client);

static inline void a22x_pmu_enter(struct a22x_pmu_mark *mark)
{
	smp_store_release(&mark->actor, current);
}

static inline void a22x_pmu_leave(struct a22x_pmu_mark *mark)
{
	smp_store_release(&mark->actor, NULL);
}

/* SMBus emulation uses a stack command and optionally DMA-safe RX. */
static inline bool a22x_pmu_status_pair(struct i2c_adapter *adap,
				       const struct i2c_msg *m, int n)
{
	struct device_node *np;

	if (n != 2 || !m || m[0].addr != 0x34 || m[1].addr != 0x34 ||
	    m[0].flags || (m[1].flags & ~I2C_M_DMA_SAFE) != I2C_M_RD ||
	    m[0].len != 1 || m[1].len != 1 || !m[0].buf || !m[1].buf)
		return false;
	np = dev_of_node(&adap->dev);
	return np && np->parent == of_root &&
	       !strcmp(kbasename(of_node_full_name(np)), "i2c@11e01000") &&
	       m[0].buf[0] == 0xe7;
}

/* Sample under the existing CCF enable lock, after checking W is on.
 * The inner marker opens only after both clocks were enabled. It closes
 * before either clock may be dropped. Partial pairs fail closed.
 */
static inline bool a22x_pmu_proven(const struct a22x_pmu_mark *source,
				  const struct a22x_pmu_mark *transfer,
				  const struct task_struct *owner)
{
	return source && transfer && source != transfer && owner && owner != current &&
	       smp_load_acquire(&transfer->actor) == owner &&
	       smp_load_acquire(&source->actor) == owner;
}
#endif
