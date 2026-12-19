// SPDX-License-Identifier: GPL-2.0-only
/* Manual, one-shot ID command. No DT knob for authority or electrical facts. */
#include <linux/capability.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/kobject.h>
#include <linux/of.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include "a22x-r1.h"

static const struct a22x_r1_source *authority __ro_after_init;
static struct device_node *profile __ro_after_init;
static struct a22x_r1 record;
static DEFINE_MUTEX(command_lock);
static bool sealed __ro_after_init;
static bool exclude_sleep;

/* Only a built-in platform source, with static storage through shutdown,
 * may register before late init. No symbol export or runtime registration.
 */
int __init a22x_r1_install(const struct a22x_r1_source *source)
{
	int ret = 0;

	if (!source || !source->begin || !source->sample || !source->end)
		return -EINVAL;
	mutex_lock(&command_lock);
	if (sealed || authority)
		ret = -EBUSY;
	else
		authority = source;
	mutex_unlock(&command_lock);
	return ret;
}

static int power_notify(struct notifier_block *nb, unsigned long mode, void *unused)
{
	switch (mode) {
	case PM_HIBERNATION_PREPARE:
	case PM_SUSPEND_PREPARE:
	case PM_RESTORE_PREPARE:
		if (READ_ONCE(exclude_sleep))
			return notifier_from_errno(-EBUSY);
	}
	return NOTIFY_DONE;
}

static struct notifier_block power_guard = {
	.notifier_call = power_notify, .priority = INT_MAX,
};

static bool exact(struct device_node *np, const char *key, const char *value, size_t size)
{
	int len;
	const void *got = of_get_property(np, key, &len);

	return got && len == size && !memcmp(got, value, size);
}

#define EXACT(np, key, value) exact(np, key, value, sizeof(value))
static bool eligible(struct device_node *np)
{
	if (!of_root || !np || np->parent != of_root || !of_device_is_available(np) ||
	    of_node_check_flag(np, OF_DYNAMIC) || of_node_check_flag(np, OF_DETACHED) ||
	    of_node_check_flag(np, OF_OVERLAY) || of_node_check_flag(np, OF_POPULATED) ||
	    of_node_check_flag(np, OF_POPULATED_BUS) || of_property_present(np, "compatible") ||
	    of_get_child_count(np) || !EXACT(np, "samsung,a22x-id-profile", "k166-w1-fifo-v2-g93"))
		return false;
	return EXACT(of_root, "compatible", "samsung,a22x\0mediatek,mt6833") &&
	       (EXACT(of_root, "model", "MT6833V/NZA") ||
		EXACT(of_root, "model", "Samsung Galaxy A22 5G (SM-A226B)"));
}

static ssize_t run_store(struct kobject *k, struct kobj_attribute *a, const char *buf, size_t len)
{
	static const char request[] = "read-id\n";
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (len != sizeof(request) - 1 || memcmp(buf, request, len))
		return -EINVAL;
	if (!mutex_trylock(&command_lock))
		return -EBUSY;
	if (record.step != R1_NEW) {
		ret = -EALREADY;
		goto out;
	}
	if (!eligible(profile)) {
		ret = -EXDEV;
		goto out;
	}
	/* A PM operation already in progress wins. The notifier fences later
	 * sleep transitions, including a terminal HOLD after the caller exits.
	 * No PM transition mutex around provider operations or driver probe.
	 */
	if (!mutex_trylock(&system_transition_mutex)) {
		ret = -EBUSY;
		goto out;
	}
	WRITE_ONCE(exclude_sleep, true);
	mutex_unlock(&system_transition_mutex);
	ret = a22x_r1_run(&record, profile, READ_ONCE(authority));
	if (!record.hold)
		WRITE_ONCE(exclude_sleep, false);
out:
	mutex_unlock(&command_lock);
	if (ret)
		return ret;
	return len;
}

static ssize_t result_show(struct kobject *k, struct kobj_attribute *a, char *buf)
{
	const struct a22x_r1 *r = &record;
	const char *state;
	ssize_t ret;

	if (!mutex_trylock(&command_lock))
		return sysfs_emit(buf, "state=running\n");
	if (r->step == R1_NEW)
		state = authority ? "idle" : "no-source";
	else if (r->hold)
		state = "hold";
	else if (r->error)
		state = "failed";
	else
		state = "match";
	ret = sysfs_emit(buf, "state=%s step=%u error=%d failed=%u cleanup=%d cleanup_at=%u "
			 "evidence=%d pad_reason=%u line=%u edge=%u pc=%u ap=%u "
			 "tries=%u reads=%u restored=%u valid=%u id=%04x\n",
			 state, r->step, r->error, r->failed, r->cleanup, r->cleanup_at,
			 r->evidence_error, r->pads.reason, r->pads.line, r->pc.edge, r->pc.phase,
			 r->bus.phase, r->bus.attempts, r->bus.completed, r->restored,
			 r->restored && !r->error && r->chip == 0x4821, r->chip);
	mutex_unlock(&command_lock);
	return ret;
}

static struct kobj_attribute command = __ATTR(run, 0200, NULL, run_store);
static struct kobj_attribute result = __ATTR(result, 0400, result_show, NULL);
static struct attribute *id_attrs[] = { &command.attr, &result.attr, NULL };
static const struct attribute_group id_group = { .attrs = id_attrs };

static int __init a22x_r1_init(void)
{
	struct kobject *k;
	int ret;

	mutex_lock(&command_lock);
	sealed = true;
	mutex_unlock(&command_lock);
	profile = of_find_node_by_path("/camera-power");
	if (!eligible(profile)) {
		of_node_put(profile);
		profile = NULL;
		return 0;
	}
	ret = register_pm_notifier(&power_guard);
	if (ret)
		goto put;
	k = kobject_create_and_add("a22x_main_id", kernel_kobj);
	if (!k) {
		ret = -ENOMEM;
		goto unregister;
	}
	ret = sysfs_create_group(k, &id_group);
	if (!ret)
		return 0;
	kobject_put(k);
unregister:
	unregister_pm_notifier(&power_guard);
put:
	of_node_put(profile);
	profile = NULL;
	return ret;
}
late_initcall(a22x_r1_init);
