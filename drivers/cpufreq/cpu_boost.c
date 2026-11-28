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

/* Deadline and pending requests are protected by pending_lock. */
static ktime_t boost_max_expires;
static ktime_t boost_kick_expires;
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

/* Called with pending_lock held; arm the earliest live deadline. */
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

static void boost_update_qos(struct cpufreq_policy *policy,
			     struct freq_qos_request *req,
			     unsigned long *active, s32 khz)
{
	int leader = policy->cpu;
	int ret;

	if (khz > 0 && !test_bit(leader, active)) {
		ret = freq_qos_add_request(&policy->constraints, req,
					   FREQ_QOS_MIN, khz);
		if (ret >= 0)
			set_bit(leader, active);
	} else if (khz > 0) {
		ret = freq_qos_update_request(req, khz);
	} else if (test_bit(leader, active)) {
		ret = freq_qos_remove_request(req);
		if (ret >= 0)
			clear_bit(leader, active);
	} else {
		return;
	}
	if (ret < 0)
		pr_warn_ratelimited("cpu_boost: policy %d QoS failed: %d\n",
				    leader, ret);
}

static void cpu_boost_worker(struct work_struct *work)
{
	unsigned long flags;
	bool max_active, kick_active;
	ktime_t now;
	int cpu, leader;
	struct cpufreq_policy *policy;
	s32 max_khz, kick_khz;

	spin_lock_irqsave(&pending_lock, flags);
	now = ktime_get();
	max_active = ktime_after(boost_max_expires, now);
	kick_active = ktime_after(boost_kick_expires, now);
	boost_arm_locked(now);
	spin_unlock_irqrestore(&pending_lock, flags);

	cpus_read_lock();
	for_each_online_cpu(cpu) {
		policy = cpufreq_cpu_get(cpu);
		if (!policy)
			continue;
		leader = policy->cpu;
		if (cpu == leader) {
			max_khz = policy->cpuinfo.max_freq;
			kick_khz = min(kick_khz_for_cpu(leader), max_khz);
			/* Install the surviving floor before removing the other. */
			if (kick_active)
				boost_update_qos(policy, &boost_kick_req[leader],
						 boost_kick_active, kick_khz);
			boost_update_qos(policy, &boost_max_req[leader],
					 boost_max_active, max_active ? max_khz : 0);
			if (!kick_active)
				boost_update_qos(policy, &boost_kick_req[leader],
						 boost_kick_active, 0);
		}
		cpufreq_cpu_put(policy);
	}
	cpus_read_unlock();
}

static void cpu_boost_request(unsigned int duration_ms, ktime_t *deadline)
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

void cpu_boost_max(unsigned int duration_ms)
{
	cpu_boost_request(duration_ms, &boost_max_expires);
}
EXPORT_SYMBOL_GPL(cpu_boost_max);

void cpu_boost_kick(unsigned int duration_ms)
{
	cpu_boost_request(duration_ms, &boost_kick_expires);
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
