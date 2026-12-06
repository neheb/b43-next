/* SPDX-License-Identifier: GPL-2.0 */
#ifndef LINUX_SSBN_PRIVATE_H_
#define LINUX_SSBN_PRIVATE_H_

#define PFX		"ssb-next: "
#define pr_fmt(fmt)	PFX fmt

#include <ssb-next/ssbn.h>
#include <linux/types.h>

/* pci.c */
#ifdef CONFIG_SSBN_PCIHOST
extern int ssbn_pci_switch_core(struct ssbn_bus *bus,
			       struct ssbn_device *dev);
extern int ssbn_pci_switch_coreidx(struct ssbn_bus *bus,
				  u8 coreidx);
extern int ssbn_pci_xtal(struct ssbn_bus *bus, u32 what,
			int turn_on);
extern int ssbn_pci_get_invariants(struct ssbn_bus *bus,
				  struct ssbn_init_invariants *iv);
extern void ssbn_pci_init(struct ssbn_bus *bus);
extern const struct attribute_group *ssbn_pci_groups[];
extern const struct ssbn_bus_ops ssbn_pci_ops;

#else /* CONFIG_SSBN_PCIHOST */

static inline int ssbn_pci_switch_core(struct ssbn_bus *bus,
				      struct ssbn_device *dev)
{
	return 0;
}
static inline int ssbn_pci_switch_coreidx(struct ssbn_bus *bus,
					 u8 coreidx)
{
	return 0;
}
static inline int ssbn_pci_xtal(struct ssbn_bus *bus, u32 what,
			       int turn_on)
{
	return 0;
}
static inline void ssbn_pci_init(struct ssbn_bus *bus)
{
}
#endif /* CONFIG_SSBN_PCIHOST */

/* sdio.c */
#ifdef CONFIG_SSBN_SDIOHOST
extern int ssbn_sdio_get_invariants(struct ssbn_bus *bus,
				     struct ssbn_init_invariants *iv);

extern u32 ssbn_sdio_scan_read32(struct ssbn_bus *bus, u16 offset);
extern int ssbn_sdio_scan_switch_coreidx(struct ssbn_bus *bus, u8 coreidx);
extern void ssbn_sdio_exit(struct ssbn_bus *bus);
extern int ssbn_sdio_init(struct ssbn_bus *bus);

extern const struct ssbn_bus_ops ssbn_sdio_ops;
#else /* CONFIG_SSBN_SDIOHOST */
static inline u32 ssbn_sdio_scan_read32(struct ssbn_bus *bus, u16 offset)
{
	return 0;
}
static inline int ssbn_sdio_scan_switch_coreidx(struct ssbn_bus *bus, u8 coreidx)
{
	return 0;
}
static inline void ssbn_sdio_exit(struct ssbn_bus *bus)
{
}
static inline int ssbn_sdio_init(struct ssbn_bus *bus)
{
	return 0;
}
#endif /* CONFIG_SSBN_SDIOHOST */

/**************************************************
 * host_soc.c
 **************************************************/

/* scan.c */
extern const char *ssbn_core_name(u16 coreid);
extern int ssbn_bus_scan(struct ssbn_bus *bus,
			unsigned long baseaddr);
extern void ssbn_iounmap(struct ssbn_bus *ssb);

/* sprom.c */
extern
ssize_t ssbn_attr_sprom_show(struct ssbn_bus *bus, char *buf,
			    int (*sprom_read)(struct ssbn_bus *bus, u16 *sprom));
extern
ssize_t ssbn_attr_sprom_store(struct ssbn_bus *bus,
			     const char *buf, size_t count,
			     int (*sprom_check_crc)(const u16 *sprom, size_t size),
			     int (*sprom_write)(struct ssbn_bus *bus, const u16 *sprom));
extern int ssbn_fill_sprom_with_fallback(struct ssbn_bus *bus,
					struct ssbn_sprom *out);

/* core.c */
extern u32 ssbn_calc_clock_rate(u32 plltype, u32 n, u32 m);
extern struct ssbn_bus *ssbn_pci_dev_to_bus(struct pci_dev *pdev);

struct ssbn_freeze_context {
	/* Pointer to the bus */
	struct ssbn_bus *bus;
	/* Boolean list to indicate whether a device is frozen on this bus. */
	bool device_frozen[SSBN_MAX_NR_CORES];
};
extern int ssbn_devices_freeze(struct ssbn_bus *bus, struct ssbn_freeze_context *ctx);
extern int ssbn_devices_thaw(struct ssbn_freeze_context *ctx);

/* b43_pci_bridge.c */
#ifdef CONFIG_SSBN_B43_PCI_BRIDGE
extern int __init b43_pci_ssb_bridge_init(void);
extern void b43_pci_ssb_bridge_exit(void);
#else /* CONFIG_SSBN_B43_PCI_BRIDGE */
static inline int b43_pci_ssb_bridge_init(void)
{
	return 0;
}
static inline void b43_pci_ssb_bridge_exit(void)
{
}
#endif /* CONFIG_SSBN_B43_PCI_BRIDGE */

extern u32 ssbn_pmu_get_controlclock(struct ssbn_chipcommon *cc);

#endif /* LINUX_SSBN_PRIVATE_H_ */
