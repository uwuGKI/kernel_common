/* SPDX-License-Identifier: GPL-2.0-only */
/* Preserve the SM8550 GIC state across firmware suspend and hibernation. */

#include <linux/suspend.h>

#ifdef CONFIG_PM_SLEEP
struct gic_sm8550_pm_state {
	u32 enabled[32];
	u32 pending[32];
	u32 group[32];
	u32 groupmod[32];
	u32 config[64];
	u32 priority[256];
	u64 route[1024];
	u32 control;
	u32 local_enabled;
	u32 local_pending;
	u32 local_group;
	u32 local_groupmod;
	u32 local_config;
	u32 local_priority[8];
	bool requested;
	bool saved;
};

static struct gic_sm8550_pm_state gic_sm8550_pm;

static int gic_sm8550_pm_notify(struct notifier_block *notifier, unsigned long event, void *unused)
{
	switch (event) {
	case PM_HIBERNATION_PREPARE:
		gic_sm8550_pm.requested = true;
		break;
	case PM_SUSPEND_PREPARE:
		gic_sm8550_pm.requested = false;
		break;
	case PM_POST_HIBERNATION:
	case PM_POST_SUSPEND:
	case PM_POST_RESTORE:
		gic_sm8550_pm.requested = false;
		gic_sm8550_pm.saved = false;
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block gic_sm8550_pm_notifier = {
	.notifier_call = gic_sm8550_pm_notify,
};

static int gic_sm8550_pm_suspend(void)
{
	void __iomem *base = gic_data.dist_base;
	void __iomem *local = gic_data_rdist_sgi_base();
	unsigned int irq;

	gic_sm8550_pm.saved = false;
	if (!IS_ENABLED(CONFIG_ARCH_QCOM) ||
	    (!gic_sm8550_pm.requested && !pm_suspend_via_firmware()))
		return 0;
	if (GIC_ESPI_NR || gic_data.ppi_nr != 16) {
		pr_err("deep PM state save requires the standard SM8550 interrupt ranges\n");
		return -EOPNOTSUPP;
	}
	gic_sm8550_pm.control = readl_relaxed(base + GICD_CTLR) & ~GICD_CTLR_RWP;
	for (irq = 32; irq < GIC_LINE_NR; irq += 32) {
		gic_sm8550_pm.enabled[irq / 32] = readl_relaxed(base + GICD_ISENABLER + irq / 8);
		gic_sm8550_pm.pending[irq / 32] = readl_relaxed(base + GICD_ISPENDR + irq / 8);
		gic_sm8550_pm.group[irq / 32] = readl_relaxed(base + GICD_IGROUPR + irq / 8);
		gic_sm8550_pm.groupmod[irq / 32] = readl_relaxed(base + GICD_IGRPMODR + irq / 8);
	}
	for (irq = 32; irq < GIC_LINE_NR; irq += 16)
		gic_sm8550_pm.config[irq / 16] = readl_relaxed(base + GICD_ICFGR + irq / 4);
	for (irq = 32; irq < GIC_LINE_NR; irq += 4)
		gic_sm8550_pm.priority[irq / 4] = readl_relaxed(base + GICD_IPRIORITYR + irq);
	for (irq = 32; irq < GIC_LINE_NR; irq++)
		gic_sm8550_pm.route[irq] = readq_relaxed(base + GICD_IROUTER + irq * 8);
	gic_sm8550_pm.local_enabled = readl_relaxed(local + GICD_ISENABLER);
	gic_sm8550_pm.local_pending = readl_relaxed(local + GICD_ISPENDR);
	gic_sm8550_pm.local_group = readl_relaxed(local + GICD_IGROUPR);
	gic_sm8550_pm.local_groupmod = readl_relaxed(local + GICD_IGRPMODR);
	gic_sm8550_pm.local_config = readl_relaxed(local + GICD_ICFGR + 4);
	for (irq = 0; irq < 32; irq += 4)
		gic_sm8550_pm.local_priority[irq / 4] = readl_relaxed(local + GICD_IPRIORITYR + irq);
	gic_sm8550_pm.saved = true;
	return 0;
}

static void gic_sm8550_pm_resume(void)
{
	void __iomem *base = gic_data.dist_base;
	void __iomem *local;
	unsigned int irq;

	if (!gic_sm8550_pm.saved)
		return;
	gic_cpu_sys_reg_enable();
	gic_v3_dist_init();
	gic_v3_cpu_init();
	local = gic_data_rdist_sgi_base();
	writel_relaxed(gic_sm8550_pm.control & ~(GICD_CTLR_ENABLE_G1 | GICD_CTLR_ENABLE_G1A),
		       base + GICD_CTLR);
	gic_v3_dist_wait_for_rwp();
	for (irq = 32; irq < GIC_LINE_NR; irq += 32) {
		writel_relaxed(~0U, base + GICD_ICENABLER + irq / 8);
		writel_relaxed(gic_sm8550_pm.group[irq / 32], base + GICD_IGROUPR + irq / 8);
		writel_relaxed(gic_sm8550_pm.groupmod[irq / 32], base + GICD_IGRPMODR + irq / 8);
	}
	gic_v3_dist_wait_for_rwp();
	for (irq = 32; irq < GIC_LINE_NR; irq += 16)
		writel_relaxed(gic_sm8550_pm.config[irq / 16], base + GICD_ICFGR + irq / 4);
	for (irq = 32; irq < GIC_LINE_NR; irq += 4)
		writel_relaxed(gic_sm8550_pm.priority[irq / 4], base + GICD_IPRIORITYR + irq);
	for (irq = 32; irq < GIC_LINE_NR; irq++)
		gic_write_irouter(gic_sm8550_pm.route[irq], base + GICD_IROUTER + irq * 8);
	for (irq = 32; irq < GIC_LINE_NR; irq += 32) {
		/* Preserve any new interrupt that became pending while suspended. */
		writel_relaxed(gic_sm8550_pm.pending[irq / 32], base + GICD_ISPENDR + irq / 8);
		writel_relaxed(gic_sm8550_pm.enabled[irq / 32], base + GICD_ISENABLER + irq / 8);
	}
	gic_v3_dist_wait_for_rwp();
	writel_relaxed(~0U, local + GICD_ICENABLER);
	gic_redist_wait_for_rwp();
	writel_relaxed(gic_sm8550_pm.local_group, local + GICD_IGROUPR);
	writel_relaxed(gic_sm8550_pm.local_groupmod, local + GICD_IGRPMODR);
	writel_relaxed(gic_sm8550_pm.local_config, local + GICD_ICFGR + 4);
	for (irq = 0; irq < 32; irq += 4)
		writel_relaxed(gic_sm8550_pm.local_priority[irq / 4], local + GICD_IPRIORITYR + irq);
	writel_relaxed(gic_sm8550_pm.local_pending, local + GICD_ISPENDR);
	writel_relaxed(gic_sm8550_pm.local_enabled, local + GICD_ISENABLER);
	gic_redist_wait_for_rwp();
	writel_relaxed(gic_sm8550_pm.control, base + GICD_CTLR);
	gic_v3_dist_wait_for_rwp();
	gic_sm8550_pm.saved = false;
}

static void __init gic_sm8550_pm_init(void)
{
	if (IS_ENABLED(CONFIG_ARCH_QCOM) && register_pm_notifier(&gic_sm8550_pm_notifier))
		pr_err("cannot register deep PM notifier\n");
}
#else
static inline int gic_sm8550_pm_suspend(void) { return 0; }
static inline void gic_sm8550_pm_resume(void) { }
static inline void gic_sm8550_pm_init(void) { }
#endif
