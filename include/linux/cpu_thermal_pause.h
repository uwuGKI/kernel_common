/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_CPU_THERMAL_PAUSE_H
#define _LINUX_CPU_THERMAL_PAUSE_H

#include <linux/cpumask.h>
#include <linux/errno.h>
#include <linux/kconfig.h>

/*
 * Keep CPUs online, but stop them before CPUHP_AP_ACTIVE. The caller must
 * release its requests before system suspend and serialize controller updates.
 * @applied always receives the actual mask, including after failed rollback.
 */
#ifdef CONFIG_HOTPLUG_CPU
int cpu_thermal_pause_set(const struct cpumask *requested,
			  struct cpumask *applied);
#else
static inline int cpu_thermal_pause_set(const struct cpumask *requested,
				     struct cpumask *applied)
{
	cpumask_clear(applied);
	return cpumask_empty(requested) ? 0 : -EOPNOTSUPP;
}
#endif

#endif /* _LINUX_CPU_THERMAL_PAUSE_H */
