/* SPDX-License-Identifier: GPL-2.0-only */
/* Included by cpu.c so all transitions use the native CPU hotplug locks. */
#ifdef CONFIG_HOTPLUG_CPU

static int cpu_thermal_pause_one(unsigned int cpu, bool pause)
{
	struct cpuhp_cpu_state *st = per_cpu_ptr(&cpuhp_state, cpu);
	int ret;

	if (pause) {
		if (cpu_online(cpu)) {
			/* Do not take ownership of another partial hotplug transition. */
			if (st->state != CPUHP_ONLINE)
				return -EBUSY;
			/* This runs sched_cpu_deactivate (CPUHP_AP_ACTIVE) and leaves CPU online at CPUHP_AP_ACTIVE - 1. */
			ret = cpu_down_maps_locked(cpu, CPUHP_AP_ACTIVE - 1);
			if (ret)
				return ret;
		}
		cpumask_set_cpu(cpu, &thermal_pause_cpus);
	} else {
		/* An independently offlined CPU must remain offline. */
		if (cpu_online(cpu) && st->state == CPUHP_AP_ACTIVE - 1) {
			if (cpu_hotplug_disabled)
				return -EBUSY;
			ret = _cpu_up(cpu, 0, CPUHP_ONLINE);
			/* CPUHP failure injection is one-shot, including on resume. */
			if (ret == -EAGAIN)
				ret = _cpu_up(cpu, 0, CPUHP_ONLINE);
			if (ret)
				return ret;
		}
		cpumask_clear_cpu(cpu, &thermal_pause_cpus);
	}
	return 0;
}

static int cpu_thermal_pause_apply(const struct cpumask *requested)
{
	int cpu, ret;

	/* Restore capacity before withdrawing additional CPUs from scheduling. */
	for_each_cpu(cpu, &thermal_pause_cpus) {
		if (cpumask_test_cpu(cpu, requested))
			continue;
		ret = cpu_thermal_pause_one(cpu, false);
		if (ret)
			return ret;
	}
	for_each_cpu(cpu, requested) {
		if (cpumask_test_cpu(cpu, &thermal_pause_cpus))
			continue;
		ret = cpu_thermal_pause_one(cpu, true);
		if (ret)
			return ret;
	}
	return 0;
}

int cpu_thermal_pause_set(const struct cpumask *requested,
			  struct cpumask *applied)
{
	cpumask_t previous, added;
	int ret = 0, rollback;

	lock_device_hotplug();
	cpu_maps_update_begin();
	cpumask_copy(&previous, &thermal_pause_cpus);
	if (!cpumask_subset(requested, cpu_possible_mask) ||
	    cpumask_test_cpu(cpumask_first(cpu_possible_mask), requested)) {
		ret = -EINVAL;
		goto out;
	}
	cpumask_andnot(&added, requested, &previous);
	if (!cpumask_empty(&added) && cpu_hotplug_disabled) {
		ret = -EBUSY;
		goto out;
	}
	ret = cpu_thermal_pause_apply(requested);
	if (ret) {
		rollback = cpu_thermal_pause_apply(&previous);
		if (rollback)
			pr_err("thermal CPU pause rollback failed: %d (original %d)\n",
			       rollback, ret);
	}
out:
	cpumask_copy(applied, &thermal_pause_cpus);
	cpu_maps_update_done();
	unlock_device_hotplug();
	return ret;
}
EXPORT_SYMBOL_GPL(cpu_thermal_pause_set);

#endif /* CONFIG_HOTPLUG_CPU */
