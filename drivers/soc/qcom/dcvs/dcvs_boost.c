// SPDX-License-Identifier: GPL-2.0-only
#define pr_fmt(fmt) "qcom-dcvs-boost: " fmt

#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/hrtimer.h>
#include <linux/workqueue.h>
#include <linux/mutex.h>
#include <linux/bitops.h>
#include <linux/bitmap.h>
#include <linux/export.h>
#include <linux/spinlock.h>
#include <linux/bug.h>

#include <soc/qcom/dcvs.h>
#include <soc/qcom/dcvs_boost.h>

static const enum dcvs_hw_type boost_hw_list[] = {
	DCVS_DDR,
	DCVS_LLCC,
	DCVS_L3,
};

#define BOOSTER_NAME	"dcvs_boost"

static DECLARE_BITMAP(registered_hw, NUM_DCVS_HW_TYPES);
static u32 applied_khz[NUM_DCVS_HW_TYPES];
static DECLARE_BITMAP(uncertain_hw, NUM_DCVS_HW_TYPES);
static DEFINE_MUTEX(boost_lock);

static DEFINE_SPINLOCK(pending_lock);
static ktime_t boost_kick_expires;
static ktime_t boost_max_expires;
static bool boost_ready;
static struct hrtimer boost_timer;
static struct work_struct boost_disable_work;

static enum hrtimer_restart boost_timer_fn(struct hrtimer *timer)
{
	queue_work(system_unbound_wq, &boost_disable_work);
	return HRTIMER_NORESTART;
}

static inline u32 preset_for_hw(enum dcvs_hw_type hw)
{
	switch (hw) {
	case DCVS_DDR:
		return (u32)CONFIG_QCOM_DCVS_BOOST_KHZ_DDR;
	case DCVS_LLCC:
		return (u32)CONFIG_QCOM_DCVS_BOOST_KHZ_LLCC;
	case DCVS_L3:
		return (u32)CONFIG_QCOM_DCVS_BOOST_KHZ_L3;
	default:
		return 0;
	}
}

static int ensure_voter_registered(enum dcvs_hw_type hw)
{
	int ret;

	if (test_bit(hw, registered_hw))
		return 0;

	ret = qcom_dcvs_register_voter(BOOSTER_NAME, hw, DCVS_SLOW_PATH);
	if (!ret)
		set_bit(hw, registered_hw);

	return ret;
}

static int clamp_to_hw_bounds(enum dcvs_hw_type hw, u32 *khz)
{
	int ret;
	u32 min_khz = 0, max_khz = 0;

	ret = qcom_dcvs_hw_minmax_get(hw, &min_khz, &max_khz);
	if (ret)
		return ret;

	if (*khz < min_khz)
		*khz = min_khz;
	else if (*khz > max_khz)
		*khz = max_khz;

	return 0;
}

/* Caller holds pending_lock. Arm the earliest live deadline. */
static void boost_arm_locked(ktime_t now)
{
	ktime_t next = 0;

	if (ktime_after(boost_max_expires, now))
		next = boost_max_expires;
	if (ktime_after(boost_kick_expires, now) &&
	    (!next || ktime_before(boost_kick_expires, next)))
		next = boost_kick_expires;
	if (next)
		hrtimer_start(&boost_timer, next, HRTIMER_MODE_ABS);
}

/* Caller holds boost_lock. Update one voter per hardware domain. */
static void boost_update_hw(enum dcvs_hw_type hw, bool kick, bool max)
{
	struct dcvs_freq votes[NUM_DCVS_HW_TYPES] = { };
	u32 khz = 0, min_khz = 0;
	int ret;

	if (max) {
		ret = qcom_dcvs_hw_minmax_get(hw, &min_khz, &khz);
		if (ret)
			goto error;
	} else if (kick) {
		khz = preset_for_hw(hw);
		if (khz) {
			ret = clamp_to_hw_bounds(hw, &khz);
			if (ret)
				goto error;
		}
	}

	if (khz == applied_khz[hw] && !test_bit(hw, uncertain_hw))
		return;

	ret = ensure_voter_registered(hw);
	if (ret)
		goto error;

	votes[hw].hw_type = hw;
	votes[hw].ib = khz;
	ret = qcom_dcvs_update_votes(BOOSTER_NAME, votes, BIT(hw),
				    DCVS_SLOW_PATH);
	if (ret) {
		set_bit(hw, uncertain_hw);
		goto error;
	}
	applied_khz[hw] = khz;
	clear_bit(hw, uncertain_hw);
	return;

error:
	pr_warn_ratelimited("vote update failed: hw=%d ret=%d\n", hw, ret);
}

static void dcvs_boost_worker(struct work_struct *work)
{
	unsigned long flags;
	ktime_t now;
	bool kick, max;
	int i;

	mutex_lock(&boost_lock);
	spin_lock_irqsave(&pending_lock, flags);
	now = ktime_get();
	kick = boost_ready && ktime_after(boost_kick_expires, now);
	max = boost_ready && ktime_after(boost_max_expires, now);
	if (boost_ready)
		boost_arm_locked(now);
	spin_unlock_irqrestore(&pending_lock, flags);

	for (i = 0; i < ARRAY_SIZE(boost_hw_list); i++)
		boost_update_hw(boost_hw_list[i], kick, max);
	mutex_unlock(&boost_lock);
}

static void dcvs_boost_request(unsigned int duration_ms, ktime_t *deadline)
{
	unsigned long flags;
	ktime_t now, expires;

	if (!duration_ms)
		return;

	spin_lock_irqsave(&pending_lock, flags);
	if (boost_ready) {
		now = ktime_get();
		expires = ktime_add_ms(now, duration_ms);
		if (ktime_after(expires, *deadline))
			*deadline = expires;
		boost_arm_locked(now);
		queue_work(system_unbound_wq, &boost_disable_work);
	}
	spin_unlock_irqrestore(&pending_lock, flags);
}

void qcom_dcvs_bus_boost_kick(unsigned int duration_ms)
{
	dcvs_boost_request(duration_ms, &boost_kick_expires);
}
EXPORT_SYMBOL_GPL(qcom_dcvs_bus_boost_kick);

void qcom_dcvs_bus_boost_kick_max(unsigned int duration_ms)
{
	dcvs_boost_request(duration_ms, &boost_max_expires);
}
EXPORT_SYMBOL_GPL(qcom_dcvs_bus_boost_kick_max);

static int __init dcvs_boost_init(void)
{
	unsigned long flags;

	INIT_WORK(&boost_disable_work, dcvs_boost_worker);
	hrtimer_init(&boost_timer, CLOCK_MONOTONIC, HRTIMER_MODE_ABS);
	boost_timer.function = boost_timer_fn;
	BUILD_BUG_ON(NUM_DCVS_HW_TYPES > 32);
	spin_lock_irqsave(&pending_lock, flags);
	boost_ready = true;
	spin_unlock_irqrestore(&pending_lock, flags);
	pr_info("initialized\n");
	return 0;
}

static void __exit dcvs_boost_exit(void)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&pending_lock, flags);
	boost_ready = false;
	boost_kick_expires = 0;
	boost_max_expires = 0;
	spin_unlock_irqrestore(&pending_lock, flags);
	hrtimer_cancel(&boost_timer);
	cancel_work_sync(&boost_disable_work);

	mutex_lock(&boost_lock);
	for (i = 0; i < ARRAY_SIZE(boost_hw_list); i++)
		boost_update_hw(boost_hw_list[i], false, false);
	mutex_unlock(&boost_lock);
}

module_init(dcvs_boost_init);
module_exit(dcvs_boost_exit);

MODULE_DESCRIPTION("QCOM DCVS timed boost (DDR/LLCC/L3)");
MODULE_LICENSE("GPL");
