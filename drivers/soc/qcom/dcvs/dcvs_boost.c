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
static DECLARE_BITMAP(active_hw, NUM_DCVS_HW_TYPES);
static DECLARE_BITMAP(active_max_hw, NUM_DCVS_HW_TYPES);
static DEFINE_MUTEX(boost_lock);

static DEFINE_SPINLOCK(pending_lock);
static DECLARE_BITMAP(pending_hw, NUM_DCVS_HW_TYPES);
static DECLARE_BITMAP(pending_max_hw, NUM_DCVS_HW_TYPES);

static ktime_t boost_expires;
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

static int apply_votes(const unsigned long *mask, bool clear)
{
	struct dcvs_freq votes[NUM_DCVS_HW_TYPES] = { };
	u32 update_mask = 0;
	int i, ret = 0;

	for (i = 0; i < ARRAY_SIZE(boost_hw_list); i++) {
		enum dcvs_hw_type hw = boost_hw_list[i];
		u32 khz = clear ? 0 : preset_for_hw(hw);
		int rc;

		if (!test_bit(hw, mask))
			continue;

		rc = ensure_voter_registered(hw);
		if (rc)
			continue;

		if (!clear && khz) {
			rc = clamp_to_hw_bounds(hw, &khz);
			if (rc)
				continue;
		}

		votes[hw].hw_type = hw;
		votes[hw].ib = khz;
		votes[hw].ab = 0;
		update_mask |= BIT(hw);
	}

	if (!update_mask)
		return 0;

	ret = qcom_dcvs_update_votes(BOOSTER_NAME, votes, update_mask, DCVS_SLOW_PATH);
	return ret;
}

static int apply_votes_max(const unsigned long *mask, bool clear)
{
	struct dcvs_freq votes[NUM_DCVS_HW_TYPES] = { };
	u32 update_mask = 0;
	int i, ret = 0;

	for (i = 0; i < ARRAY_SIZE(boost_hw_list); i++) {
		enum dcvs_hw_type hw = boost_hw_list[i];
		u32 min_khz = 0, max_khz = 0;
		u32 khz;
		int rc;

		if (!test_bit(hw, mask))
			continue;

		rc = ensure_voter_registered(hw);
		if (rc)
			continue;

		if (clear) {
			khz = 0;
		} else {
			rc = qcom_dcvs_hw_minmax_get(hw, &min_khz, &max_khz);
			if (rc)
				continue;

			khz = max_khz;
		}

		votes[hw].hw_type = hw;
		votes[hw].ib = khz;
		votes[hw].ab = 0;
		update_mask |= BIT(hw);
	}

	if (!update_mask)
		return 0;

	ret = qcom_dcvs_update_votes(BOOSTER_NAME, votes, update_mask, DCVS_SLOW_PATH);
	return ret;
}

static void dcvs_boost_worker(struct work_struct *work)
{
	unsigned long flags;
	unsigned long en_mask[BITS_TO_LONGS(NUM_DCVS_HW_TYPES)] = { 0 };
	unsigned long en_max[BITS_TO_LONGS(NUM_DCVS_HW_TYPES)] = { 0 };
	bool expired;

	spin_lock_irqsave(&pending_lock, flags);
	if (ktime_before(ktime_get(), boost_expires)) {
		bitmap_copy(en_mask, pending_hw, NUM_DCVS_HW_TYPES);
		bitmap_copy(en_max, pending_max_hw, NUM_DCVS_HW_TYPES);
	}

	bitmap_zero(pending_hw, NUM_DCVS_HW_TYPES);
	bitmap_zero(pending_max_hw, NUM_DCVS_HW_TYPES);
	spin_unlock_irqrestore(&pending_lock, flags);

	if (!bitmap_empty(en_mask, NUM_DCVS_HW_TYPES) || !bitmap_empty(en_max, NUM_DCVS_HW_TYPES)) {
		mutex_lock(&boost_lock);
		if (!bitmap_empty(en_mask, NUM_DCVS_HW_TYPES)) {
			bitmap_or(active_hw, active_hw, en_mask, NUM_DCVS_HW_TYPES);
			(void)apply_votes(en_mask, false);
		}
		if (!bitmap_empty(en_max, NUM_DCVS_HW_TYPES)) {
			bitmap_or(active_max_hw, active_max_hw, en_max, NUM_DCVS_HW_TYPES);
			(void)apply_votes_max(en_max, false);
		}
		mutex_unlock(&boost_lock);
	}

	mutex_lock(&boost_lock);
	spin_lock_irqsave(&pending_lock, flags);
	expired = !ktime_before(ktime_get(), boost_expires);
	spin_unlock_irqrestore(&pending_lock, flags);
	if (!expired) {
		mutex_unlock(&boost_lock);
		return;
	}

	if (!bitmap_empty(active_hw, NUM_DCVS_HW_TYPES))
		(void)apply_votes(active_hw, true);

	if (!bitmap_empty(active_max_hw, NUM_DCVS_HW_TYPES))
		(void)apply_votes_max(active_max_hw, true);

	bitmap_zero(active_hw, NUM_DCVS_HW_TYPES);
	bitmap_zero(active_max_hw, NUM_DCVS_HW_TYPES);
	mutex_unlock(&boost_lock);
}

static void dcvs_boost_request(unsigned int duration_ms,
			       unsigned long *pending, const unsigned long *mask)
{
	unsigned long flags;
	ktime_t expires;

	if (!duration_ms || bitmap_empty(mask, NUM_DCVS_HW_TYPES))
		return;

	spin_lock_irqsave(&pending_lock, flags);
	if (!boost_ready) {
		spin_unlock_irqrestore(&pending_lock, flags);
		return;
	}

	expires = ktime_add_ms(ktime_get(), duration_ms);
	bitmap_or(pending, pending, mask, NUM_DCVS_HW_TYPES);
	if (ktime_after(expires, boost_expires)) {
		boost_expires = expires;
		hrtimer_start(&boost_timer, expires, HRTIMER_MODE_ABS);
	}
	queue_work(system_unbound_wq, &boost_disable_work);
	spin_unlock_irqrestore(&pending_lock, flags);
}

void qcom_dcvs_bus_boost_kick(unsigned int duration_ms)
{
	unsigned long mask[BITS_TO_LONGS(NUM_DCVS_HW_TYPES)] = { 0 };
	int i;

	for (i = 0; i < ARRAY_SIZE(boost_hw_list); i++) {
		enum dcvs_hw_type hw = boost_hw_list[i];

		if (preset_for_hw(hw))
			__set_bit(hw, mask);
	}

	dcvs_boost_request(duration_ms, pending_hw, mask);
}
EXPORT_SYMBOL_GPL(qcom_dcvs_bus_boost_kick);

void qcom_dcvs_bus_boost_kick_max(unsigned int duration_ms)
{
	unsigned long mask[BITS_TO_LONGS(NUM_DCVS_HW_TYPES)] = { 0 };
	int i;

	for (i = 0; i < ARRAY_SIZE(boost_hw_list); i++)
		__set_bit(boost_hw_list[i], mask);

	dcvs_boost_request(duration_ms, pending_max_hw, mask);
}
EXPORT_SYMBOL_GPL(qcom_dcvs_bus_boost_kick_max);

static int __init dcvs_boost_init(void)
{
	unsigned long flags;

	INIT_WORK(&boost_disable_work, dcvs_boost_worker);
	hrtimer_init(&boost_timer, CLOCK_MONOTONIC, HRTIMER_MODE_ABS);
	boost_timer.function = boost_timer_fn;
	BUILD_BUG_ON(NUM_DCVS_HW_TYPES > 32);
	bitmap_zero(pending_hw, NUM_DCVS_HW_TYPES);
	bitmap_zero(pending_max_hw, NUM_DCVS_HW_TYPES);
	spin_lock_irqsave(&pending_lock, flags);
	boost_ready = true;
	spin_unlock_irqrestore(&pending_lock, flags);
	pr_info("initialized\n");
	return 0;
}

static void __exit dcvs_boost_exit(void)
{
	unsigned long flags;

	spin_lock_irqsave(&pending_lock, flags);
	boost_ready = false;
	boost_expires = 0;
	spin_unlock_irqrestore(&pending_lock, flags);
	hrtimer_cancel(&boost_timer);
	cancel_work_sync(&boost_disable_work);

	mutex_lock(&boost_lock);
	if (!bitmap_empty(active_hw, NUM_DCVS_HW_TYPES))
		(void)apply_votes(active_hw, true);

	if (!bitmap_empty(active_max_hw, NUM_DCVS_HW_TYPES))
		(void)apply_votes_max(active_max_hw, true);
	bitmap_zero(active_hw, NUM_DCVS_HW_TYPES);
	bitmap_zero(active_max_hw, NUM_DCVS_HW_TYPES);
	mutex_unlock(&boost_lock);
}

module_init(dcvs_boost_init);
module_exit(dcvs_boost_exit);

MODULE_DESCRIPTION("QCOM DCVS timed boost (DDR/LLCC/L3)");
MODULE_LICENSE("GPL");
