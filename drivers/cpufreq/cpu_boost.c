// SPDX-License-Identifier: GPL-2.0
#include <linux/init.h>
#include <linux/export.h>
#include <linux/kernel.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/pm_qos.h>
#include <linux/workqueue.h>
#include <linux/threads.h>
#include <linux/bitops.h>
#include <linux/bitmap.h>
#include <linux/hrtimer.h>
#include <linux/minmax.h>
#include <linux/cpu_boost.h>
#include <linux/spinlock.h>

static struct freq_qos_request boost_max_req[NR_CPUS];
static DECLARE_BITMAP(boost_max_active, NR_CPUS);

static struct freq_qos_request boost_kick_req[NR_CPUS];
static DECLARE_BITMAP(boost_kick_active, NR_CPUS);

static DEFINE_SPINLOCK(pending_lock);
static DECLARE_BITMAP(pending_max_enable, NR_CPUS);
static DECLARE_BITMAP(pending_kick_enable, NR_CPUS);

/* Deadline and pending requests are protected by pending_lock. */
static ktime_t boost_expires;
static bool boost_ready;
static struct hrtimer boost_timer;
static struct work_struct boost_disable_work;

static struct notifier_block boost_policy_nb;

static enum hrtimer_restart boost_timer_fn(struct hrtimer *timer)
{
	queue_work(system_unbound_wq, &boost_disable_work);
	return HRTIMER_NORESTART;
}

static inline s32 kick_khz_for_cpu(int cpu)
{
	if (cpu <= 1)
		return (s32)CONFIG_CPU_BOOST_KICK_KHZ_LITTLE;
	else if (cpu <= 4)
		return (s32)CONFIG_CPU_BOOST_KICK_KHZ_MID;
	else if (cpu <= 6)
		return (s32)CONFIG_CPU_BOOST_KICK_KHZ_BIG;
	else
		return (s32)CONFIG_CPU_BOOST_KICK_KHZ_PRIME;
}

static void cpu_boost_worker(struct work_struct *work)
{
	bool expired;
	unsigned long flags;
	DECLARE_BITMAP(en_max, NR_CPUS);
	DECLARE_BITMAP(en_kick, NR_CPUS);
	int cpu, leader;
	struct cpufreq_policy *policy;
	s32 max_khz, req_khz;

	bitmap_zero(en_max, NR_CPUS);
	bitmap_zero(en_kick, NR_CPUS);

	spin_lock_irqsave(&pending_lock, flags);
	if (ktime_before(ktime_get(), boost_expires)) {
		bitmap_copy(en_max, pending_max_enable, NR_CPUS);
		bitmap_copy(en_kick, pending_kick_enable, NR_CPUS);
	}
	/* Drop requests whose deadline passed before the worker ran. */
	/* Pending requests arriving later queue another worker run. */

	bitmap_zero(pending_max_enable, NR_CPUS);
	bitmap_zero(pending_kick_enable, NR_CPUS);
	spin_unlock_irqrestore(&pending_lock, flags);

	cpus_read_lock();
	for_each_online_cpu(cpu) {
		policy = cpufreq_cpu_get(cpu);
		if (!policy)
			continue;

		leader = policy->cpu;
		if (cpu == leader) {
			if (test_bit(leader, en_max)) {
				max_khz = (s32)policy->cpuinfo.max_freq;
				if (!test_bit(leader, boost_max_active)) {
					if (freq_qos_add_request(&policy->constraints,
								 &boost_max_req[leader],
								 FREQ_QOS_MIN, max_khz) < 0) {
					} else {
						__set_bit(leader, boost_max_active);
					}
				} else {
					(void)freq_qos_update_request(&boost_max_req[leader], max_khz);
				}
			}

			if (test_bit(leader, en_kick)) {
				max_khz = (s32)policy->cpuinfo.max_freq;
				req_khz = kick_khz_for_cpu(leader);
				if (req_khz > 0) {
					if (req_khz > max_khz)
						req_khz = max_khz;
					if (!test_bit(leader, boost_kick_active)) {
						if (freq_qos_add_request(&policy->constraints,
									 &boost_kick_req[leader],
									 FREQ_QOS_MIN, req_khz) < 0) {
						} else {
							__set_bit(leader, boost_kick_active);
						}
					} else {
						(void)freq_qos_update_request(&boost_kick_req[leader], req_khz);
					}
				}
			}
		}
		cpufreq_cpu_put(policy);
	}

	spin_lock_irqsave(&pending_lock, flags);
	expired = !ktime_before(ktime_get(), boost_expires);
	spin_unlock_irqrestore(&pending_lock, flags);
	if (!expired) {
		cpus_read_unlock();
		return;
	}

	for_each_online_cpu(cpu) {
		policy = cpufreq_cpu_get(cpu);
		if (!policy)
			continue;

		leader = policy->cpu;
		if (cpu == leader) {
			if (test_and_clear_bit(leader, boost_max_active))
				freq_qos_remove_request(&boost_max_req[leader]);

			if (test_and_clear_bit(leader, boost_kick_active))
				freq_qos_remove_request(&boost_kick_req[leader]);
		}
		cpufreq_cpu_put(policy);
	}
	cpus_read_unlock();
}

static void cpu_boost_request(unsigned int duration_ms, unsigned long *pending)
{
	unsigned long flags;
	ktime_t expires;

	if (!duration_ms)
		return;

	spin_lock_irqsave(&pending_lock, flags);
	if (!boost_ready) {
		spin_unlock_irqrestore(&pending_lock, flags);
		return;
	}
	expires = ktime_add_ms(ktime_get(), duration_ms);
	if (ktime_after(expires, boost_expires)) {
		boost_expires = expires;
		hrtimer_start(&boost_timer, expires, HRTIMER_MODE_ABS);
	}
	bitmap_fill(pending, NR_CPUS);
	queue_work(system_unbound_wq, &boost_disable_work);
	spin_unlock_irqrestore(&pending_lock, flags);
}

void cpu_boost_max(unsigned int duration_ms)
{
	cpu_boost_request(duration_ms, pending_max_enable);
}
EXPORT_SYMBOL_GPL(cpu_boost_max);

void cpu_boost_kick(unsigned int duration_ms)
{
	cpu_boost_request(duration_ms, pending_kick_enable);
}
EXPORT_SYMBOL_GPL(cpu_boost_kick);

static int boost_policy_notifier(struct notifier_block *nb,
				 unsigned long val, void *data)
{
	struct cpufreq_policy *policy = data;
	int leader = policy ? policy->cpu : -1;

	if (val == CPUFREQ_REMOVE_POLICY) {
		if (leader >= 0 && test_and_clear_bit(leader, boost_max_active))
			freq_qos_remove_request(&boost_max_req[leader]);

		if (leader >= 0 && test_and_clear_bit(leader, boost_kick_active))
			freq_qos_remove_request(&boost_kick_req[leader]);

		if (leader >= 0) {
			unsigned long flags;
			spin_lock_irqsave(&pending_lock, flags);
			__clear_bit(leader, pending_max_enable);
			__clear_bit(leader, pending_kick_enable);
			spin_unlock_irqrestore(&pending_lock, flags);
		}
	}
	return 0;
}

static int __init cpu_boost_init(void)
{
	unsigned long flags;
	int ret;

	INIT_WORK(&boost_disable_work, cpu_boost_worker);
	hrtimer_init(&boost_timer, CLOCK_MONOTONIC, HRTIMER_MODE_ABS);
	boost_timer.function = boost_timer_fn;
	boost_policy_nb.notifier_call = boost_policy_notifier;
	ret = cpufreq_register_notifier(&boost_policy_nb, CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		return ret;
	spin_lock_irqsave(&pending_lock, flags);
	boost_ready = true;
	spin_unlock_irqrestore(&pending_lock, flags);
	pr_info("cpu_boost driver initialized\n");
	return 0;
}

late_initcall(cpu_boost_init);
