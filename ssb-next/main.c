/*
 * Sonics Silicon Backplane
 * Subsystem core
 *
 * Copyright 2005, Broadcom Corporation
 * Copyright 2006, 2007, Michael Buesch <m@bues.ch>
 *
 * Licensed under the GNU/GPL. See COPYING for details.
 */

#include "ssbn_private.h"

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <ssb-next/ssbn.h>
#include <ssb-next/ssbn_regs.h>

#include <linux/dma-mapping.h>
#include <linux/pci.h>
#include <linux/mmc/sdio_func.h>
#include <linux/slab.h>

/* List if running buses */
static LIST_HEAD(buses);
/* Software ID counter */
static unsigned int next_busnumber;
/* buses_mutex locks the bus list and the next_busnumber */
static DEFINE_MUTEX(buses_mutex);

/* The driver of the cores the bus does not handle itself: b43 */
static struct ssbn_driver *ssbn_drv;

#ifdef CONFIG_SSBN_PCIHOST
struct ssbn_bus *ssbn_pci_dev_to_bus(struct pci_dev *pdev)
{
	struct ssbn_bus *bus;

	guard(mutex)(&buses_mutex);
	list_for_each_entry(bus, &buses, list) {
		if (bus->bustype == SSBN_BUSTYPE_PCI &&
		    bus->host_pci == pdev)
			return bus;
	}
	return NULL;
}
#endif /* CONFIG_SSBN_PCIHOST */

int ssbn_bus_resume(struct ssbn_bus *bus)
{
	int err;

	/* Reset HW state information in memory, so that HW is
	 * completely reinitialized.
	 */
	bus->mapped_device = NULL;
#ifdef CONFIG_SSBN_DRIVER_PCICORE
	bus->pcicore.setup_done = 0;
#endif

	err = ssbn_bus_powerup(bus, 0);
	if (err)
		return err;
	ssbn_chipco_resume(&bus->chipco);
	ssbn_bus_may_powerdown(bus);

	return 0;
}

int ssbn_bus_suspend(struct ssbn_bus *bus)
{
	ssbn_chipco_suspend(&bus->chipco);
	ssbn_pci_xtal(bus, SSBN_GPIO_XTAL | SSBN_GPIO_PLL, 0);

	return 0;
}

#ifdef CONFIG_SSBN_SPROM
/** ssbn_devices_freeze - Freeze all devices on the bus.
 *
 * After freezing no device driver will be handling a device
 * on this bus anymore. ssbn_devices_thaw() must be called after
 * a successful freeze to reactivate the devices.
 *
 * @bus: The bus.
 * @ctx: Context structure. Pass this to ssbn_devices_thaw().
 */
int ssbn_devices_freeze(struct ssbn_bus *bus, struct ssbn_freeze_context *ctx)
{
	unsigned int i;

	memset(ctx, 0, sizeof(*ctx));
	ctx->bus = bus;
	WARN_ON(bus->nr_devices > ARRAY_SIZE(ctx->device_frozen));

	for (i = 0; i < bus->nr_devices; i++) {
		if (!bus->devices[i].dev)
			continue;
		ssbn_drv->remove(&bus->devices[i]);
		ctx->device_frozen[i] = 1;
	}

	return 0;
}

/** ssbn_devices_thaw - Unfreeze all devices on the bus.
 *
 * This will re-attach the device drivers and re-init the devices.
 *
 * @ctx: The context structure from ssbn_devices_freeze()
 */
int ssbn_devices_thaw(struct ssbn_freeze_context *ctx)
{
	struct ssbn_bus *bus = ctx->bus;
	struct ssbn_device *sdev;
	unsigned int i;
	int err, result = 0;

	for (i = 0; i < bus->nr_devices; i++) {
		if (!ctx->device_frozen[i])
			continue;
		sdev = &bus->devices[i];

		err = ssbn_drv->probe(sdev, &sdev->id);
		if (err) {
			dev_err(sdev->dev, "Failed to thaw device %s\n",
				dev_name(sdev->dev));
			device_unregister(sdev->dev);
			sdev->dev = NULL;
			result = err;
		}

	}

	return result;
}
#endif /* CONFIG_SSBN_SPROM */

static int ssbn_match_devid(const struct ssbn_device_id *tabid,
			   const struct ssbn_device_id *devid)
{
	if ((tabid->vendor != devid->vendor) &&
	    tabid->vendor != SSBN_ANY_VENDOR)
		return 0;
	if ((tabid->coreid != devid->coreid) &&
	    tabid->coreid != SSBN_ANY_ID)
		return 0;
	if ((tabid->revision != devid->revision) &&
	    tabid->revision != SSBN_ANY_REV)
		return 0;
	return 1;
}

static bool ssbn_driver_match(const struct ssbn_driver *drv,
			      const struct ssbn_device *sdev)
{
	const struct ssbn_device_id *id;

	for (id = drv->id_table; id->vendor || id->coreid || id->revision; id++) {
		if (ssbn_match_devid(id, &sdev->id))
			return true;
	}
	return false;
}

static void ssbn_devices_unregister(struct ssbn_bus *bus)
{
	struct ssbn_device *sdev;
	int i;

	for (i = bus->nr_devices - 1; i >= 0; i--) {
		sdev = &(bus->devices[i]);
		if (!sdev->dev)
			continue;
		ssbn_drv->remove(sdev);
		device_unregister(sdev->dev);
		sdev->dev = NULL;
	}
}

void ssbn_bus_unregister(struct ssbn_bus *bus)
{
	scoped_guard(mutex, &buses_mutex) {
		ssbn_devices_unregister(bus);
		list_del(&bus->list);
	}

	ssbn_iounmap(bus);
}

static void ssbn_release_dev(struct device *dev)
{
	struct __ssbn_dev_wrapper *devwrap;

	devwrap = container_of(dev, struct __ssbn_dev_wrapper, dev);
	kfree(devwrap);
}

/*
 * Each core the driver takes becomes a device under the host's, the parent
 * of its wiphy, and is probed here.
 */
static int ssbn_devices_register(struct ssbn_bus *bus)
{
	struct ssbn_device *sdev;
	struct device *dev;
	struct __ssbn_dev_wrapper *devwrap;
	int i, err;
	int dev_idx = -1;

	for (i = 0; i < bus->nr_devices; i++) {
		sdev = &(bus->devices[i]);

		/* The bus drives its system cores itself */
		switch (sdev->id.coreid) {
		case SSBN_DEV_CHIPCOMMON:
		case SSBN_DEV_PCI:
		case SSBN_DEV_PCIE:
		case SSBN_DEV_PCMCIA:
		case SSBN_DEV_MIPS:
		case SSBN_DEV_MIPS_3302:
		case SSBN_DEV_EXTIF:
			continue;
		}
		dev_idx++;
		if (!ssbn_drv || !ssbn_driver_match(ssbn_drv, sdev))
			continue;

		devwrap = kzalloc_obj(*devwrap);
		if (!devwrap) {
			ssbn_devices_unregister(bus);
			return -ENOMEM;
		}
		dev = &devwrap->dev;
		devwrap->sdev = sdev;

		dev->release = ssbn_release_dev;
		dev_set_name(dev, "ssbn%u:%d", bus->busnumber, dev_idx);

		switch (bus->bustype) {
		case SSBN_BUSTYPE_PCI:
#ifdef CONFIG_SSBN_PCIHOST
			sdev->irq = bus->host_pci->irq;
			dev->parent = &bus->host_pci->dev;
			sdev->dma_dev = dev->parent;
#endif
			break;
		case SSBN_BUSTYPE_SDIO:
#ifdef CONFIG_SSBN_SDIOHOST
			dev->parent = &bus->host_sdio->dev;
#endif
			break;
		default:
			break;
		}

		err = device_register(dev);
		if (err) {
			pr_err("Could not register %s\n", dev_name(dev));
			put_device(dev);
			continue;
		}

		sdev->dev = dev;
		err = ssbn_drv->probe(sdev, &sdev->id);
		if (err) {
			dev_err(dev, "probe failed: %d\n", err);
			device_unregister(dev);
			sdev->dev = NULL;
		}
	}

	return 0;
}

static int ssbn_fetch_invariants(struct ssbn_bus *bus,
				ssbn_invariants_func_t get_invariants)
{
	struct ssbn_init_invariants iv = {};
	int err;

	err = get_invariants(bus, &iv);
	if (err)
		goto out;
	memcpy(&bus->boardinfo, &iv.boardinfo, sizeof(iv.boardinfo));
	memcpy(&bus->sprom, &iv.sprom, sizeof(iv.sprom));
	bus->has_cardbus_slot = iv.has_cardbus_slot;
out:
	return err;
}

static int __maybe_unused
ssbn_bus_register(struct ssbn_bus *bus,
		 ssbn_invariants_func_t get_invariants,
		 unsigned long baseaddr)
{
	int err;

	spin_lock_init(&bus->bar_lock);
	INIT_LIST_HEAD(&bus->list);

	/* Powerup the bus */
	err = ssbn_pci_xtal(bus, SSBN_GPIO_XTAL | SSBN_GPIO_PLL, 1);
	if (err)
		goto out;

	/* Init SDIO-host device (if any), before the scan */
	err = ssbn_sdio_init(bus);
	if (err)
		goto err_disable_xtal;

	mutex_lock(&buses_mutex);
	bus->busnumber = next_busnumber;
	/* Scan for devices (cores) */
	err = ssbn_bus_scan(bus, baseaddr);
	if (err)
		goto err_sdio_exit;

	/* Init PCI-host device (if any) */
	ssbn_pci_init(bus);

	/* Initialize basic system devices (if available) */
	err = ssbn_bus_powerup(bus, 0);
	if (err)
		goto err_unmap;
	ssbn_chipcommon_init(&bus->chipco);
	err = ssbn_fetch_invariants(bus, get_invariants);
	if (err) {
		ssbn_bus_may_powerdown(bus);
		goto err_unmap;
	}
	ssbn_pcicore_init(&bus->pcicore);
	ssbn_bus_may_powerdown(bus);

	err = ssbn_devices_register(bus);
	if (err)
		goto err_unmap;
	list_add_tail(&bus->list, &buses);
	next_busnumber++;
	mutex_unlock(&buses_mutex);

out:
	return err;

err_unmap:
	ssbn_iounmap(bus);
err_sdio_exit:
	ssbn_sdio_exit(bus);
	mutex_unlock(&buses_mutex);
err_disable_xtal:
	ssbn_pci_xtal(bus, SSBN_GPIO_XTAL | SSBN_GPIO_PLL, 0);
	return err;
}

#ifdef CONFIG_SSBN_PCIHOST
int ssbn_bus_pcibus_register(struct ssbn_bus *bus, struct pci_dev *host_pci)
{
	int err;

	bus->bustype = SSBN_BUSTYPE_PCI;
	bus->host_pci = host_pci;
	bus->ops = &ssbn_pci_ops;

	err = ssbn_bus_register(bus, ssbn_pci_get_invariants, 0);
	if (!err) {
		dev_info(&host_pci->dev,
			 "Sonics Silicon Backplane found on PCI device %s\n",
			 dev_name(&host_pci->dev));
	} else {
		dev_err(&host_pci->dev,
			"Failed to register PCI version of SSB with error %d\n",
			err);
	}

	return err;
}
#endif /* CONFIG_SSBN_PCIHOST */

#ifdef CONFIG_SSBN_SDIOHOST
int ssbn_bus_sdiobus_register(struct ssbn_bus *bus, struct sdio_func *func,
			     unsigned int quirks)
{
	int err;

	bus->bustype = SSBN_BUSTYPE_SDIO;
	bus->host_sdio = func;
	bus->ops = &ssbn_sdio_ops;
	bus->quirks = quirks;

	err = ssbn_bus_register(bus, ssbn_sdio_get_invariants, ~0);
	if (!err) {
		dev_info(&func->dev,
			 "Sonics Silicon Backplane found on SDIO device %s\n",
			 sdio_func_id(func));
	}

	return err;
}
#endif /* CONFIG_SSBN_PCMCIAHOST */

/* Before the hosts: they probe the driver's cores as they come */
int __ssbn_driver_register(struct ssbn_driver *drv, struct module *owner)
{
	ssbn_drv = drv;
	return 0;
}

/* After the hosts, which have removed the cores */
void ssbn_driver_unregister(struct ssbn_driver *drv)
{
	ssbn_drv = NULL;
}

void ssbn_set_devtypedata(struct ssbn_device *dev, void *data)
{
	struct ssbn_bus *bus = dev->bus;
	struct ssbn_device *ent;
	int i;

	for (i = 0; i < bus->nr_devices; i++) {
		ent = &(bus->devices[i]);
		if (ent->id.vendor != dev->id.vendor)
			continue;
		if (ent->id.coreid != dev->id.coreid)
			continue;

		ent->devtypedata = data;
	}
}

static u32 clkfactor_f6_resolve(u32 v)
{
	/* map the magic values */
	switch (v) {
	case SSBN_CHIPCO_CLK_F6_2:
		return 2;
	case SSBN_CHIPCO_CLK_F6_3:
		return 3;
	case SSBN_CHIPCO_CLK_F6_4:
		return 4;
	case SSBN_CHIPCO_CLK_F6_5:
		return 5;
	case SSBN_CHIPCO_CLK_F6_6:
		return 6;
	case SSBN_CHIPCO_CLK_F6_7:
		return 7;
	}
	return 1;
}

/* Calculate the speed the backplane would run at a given set of clockcontrol values */
u32 ssbn_calc_clock_rate(u32 plltype, u32 n, u32 m)
{
	u32 n1, n2, clock, m1, m2, m3, mc;

	n1 = (n & SSBN_CHIPCO_CLK_N1);
	n2 = FIELD_GET(SSBN_CHIPCO_CLK_N2, n);

	switch (plltype) {
	case SSBN_PLLTYPE_6: /* 100/200 or 120/240 only */
		if (m & SSBN_CHIPCO_CLK_T6_MMASK)
			return SSBN_CHIPCO_CLK_T6_M1;
		return SSBN_CHIPCO_CLK_T6_M0;
	case SSBN_PLLTYPE_1: /* 48Mhz base, 3 dividers */
	case SSBN_PLLTYPE_3: /* 25Mhz, 2 dividers */
	case SSBN_PLLTYPE_4: /* 48Mhz, 4 dividers */
	case SSBN_PLLTYPE_7: /* 25Mhz, 4 dividers */
		n1 = clkfactor_f6_resolve(n1);
		n2 += SSBN_CHIPCO_CLK_F5_BIAS;
		break;
	case SSBN_PLLTYPE_2: /* 48Mhz, 4 dividers */
		n1 += SSBN_CHIPCO_CLK_T2_BIAS;
		n2 += SSBN_CHIPCO_CLK_T2_BIAS;
		WARN_ON(!((n1 >= 2) && (n1 <= 7)));
		WARN_ON(!((n2 >= 5) && (n2 <= 23)));
		break;
	case SSBN_PLLTYPE_5: /* 25Mhz, 4 dividers */
		return 100000000;
	default:
		WARN_ON(1);
	}

	switch (plltype) {
	case SSBN_PLLTYPE_3: /* 25Mhz, 2 dividers */
	case SSBN_PLLTYPE_7: /* 25Mhz, 4 dividers */
		clock = SSBN_CHIPCO_CLK_BASE2 * n1 * n2;
		break;
	default:
		clock = SSBN_CHIPCO_CLK_BASE1 * n1 * n2;
	}
	if (!clock)
		return 0;

	m1 = (m & SSBN_CHIPCO_CLK_M1);
	m2 = FIELD_GET(SSBN_CHIPCO_CLK_M2, m);
	m3 = FIELD_GET(SSBN_CHIPCO_CLK_M3, m);
	mc = FIELD_GET(SSBN_CHIPCO_CLK_MC, m);

	switch (plltype) {
	case SSBN_PLLTYPE_1: /* 48Mhz base, 3 dividers */
	case SSBN_PLLTYPE_3: /* 25Mhz, 2 dividers */
	case SSBN_PLLTYPE_4: /* 48Mhz, 4 dividers */
	case SSBN_PLLTYPE_7: /* 25Mhz, 4 dividers */
		m1 = clkfactor_f6_resolve(m1);
		if ((plltype == SSBN_PLLTYPE_1) ||
		    (plltype == SSBN_PLLTYPE_3))
			m2 += SSBN_CHIPCO_CLK_F5_BIAS;
		else
			m2 = clkfactor_f6_resolve(m2);
		m3 = clkfactor_f6_resolve(m3);

		switch (mc) {
		case SSBN_CHIPCO_CLK_MC_BYPASS:
			return clock;
		case SSBN_CHIPCO_CLK_MC_M1:
			return (clock / m1);
		case SSBN_CHIPCO_CLK_MC_M1M2:
			return (clock / (m1 * m2));
		case SSBN_CHIPCO_CLK_MC_M1M2M3:
			return (clock / (m1 * m2 * m3));
		case SSBN_CHIPCO_CLK_MC_M1M3:
			return (clock / (m1 * m3));
		}
		return 0;
	case SSBN_PLLTYPE_2:
		m1 += SSBN_CHIPCO_CLK_T2_BIAS;
		m2 += SSBN_CHIPCO_CLK_T2M2_BIAS;
		m3 += SSBN_CHIPCO_CLK_T2_BIAS;
		WARN_ON(!((m1 >= 2) && (m1 <= 7)));
		WARN_ON(!((m2 >= 3) && (m2 <= 10)));
		WARN_ON(!((m3 >= 2) && (m3 <= 7)));

		if (!(mc & SSBN_CHIPCO_CLK_T2MC_M1BYP))
			clock /= m1;
		if (!(mc & SSBN_CHIPCO_CLK_T2MC_M2BYP))
			clock /= m2;
		if (!(mc & SSBN_CHIPCO_CLK_T2MC_M3BYP))
			clock /= m3;
		return clock;
	default:
		WARN_ON(1);
	}
	return 0;
}

/* Get the current speed the backplane is running at */
u32 ssbn_clockspeed(struct ssbn_bus *bus)
{
	u32 rate;
	u32 plltype;
	u32 clkctl_n, clkctl_m;

	if (bus->chipco.capabilities & SSBN_CHIPCO_CAP_PMU)
		return ssbn_pmu_get_controlclock(&bus->chipco);

	if (bus->chipco.dev)
		ssbn_chipco_get_clockcontrol(&bus->chipco, &plltype,
					    &clkctl_n, &clkctl_m);
	else
		return 0;

	if (bus->chip_id == 0x5365) {
		rate = 100000000;
	} else {
		rate = ssbn_calc_clock_rate(plltype, clkctl_n, clkctl_m);
		if (plltype == SSBN_PLLTYPE_3) /* 25Mhz, 2 dividers */
			rate /= 2;
	}

	return rate;
}

static u32 ssbn_tmslow_reject_bitmask(struct ssbn_device *dev)
{
	u32 rev = ssbn_read32(dev, SSBN_IDLOW) & SSBN_IDLOW_SSBREV;

	/* The REJECT bit seems to be different for Backplane rev 2.3 */
	switch (rev) {
	case SSBN_IDLOW_SSBREV_22:
	case SSBN_IDLOW_SSBREV_24:
	case SSBN_IDLOW_SSBREV_26:
		return SSBN_TMSLOW_REJECT;
	case SSBN_IDLOW_SSBREV_23:
		return SSBN_TMSLOW_REJECT_23;
	case SSBN_IDLOW_SSBREV_25:     /* TODO - find the proper REJECT bit */
	case SSBN_IDLOW_SSBREV_27:     /* same here */
		return SSBN_TMSLOW_REJECT;	/* this is a guess */
	case SSBN_IDLOW_SSBREV:
		break;
	default:
		WARN(1, KERN_INFO "ssb: Backplane Revision 0x%.8X\n", rev);
	}
	return (SSBN_TMSLOW_REJECT | SSBN_TMSLOW_REJECT_23);
}

int ssbn_device_is_enabled(struct ssbn_device *dev)
{
	u32 val;
	u32 reject;

	reject = ssbn_tmslow_reject_bitmask(dev);
	val = ssbn_read32(dev, SSBN_TMSLOW);
	val &= SSBN_TMSLOW_CLOCK | SSBN_TMSLOW_RESET | reject;

	return (val == SSBN_TMSLOW_CLOCK);
}

static void ssbn_flush_tmslow(struct ssbn_device *dev)
{
	/* Make _really_ sure the device has finished the TMSLOW
	 * register write transaction, as we risk running into
	 * a machine check exception otherwise.
	 * Do this by reading the register back to commit the
	 * PCI write and delay an additional usec for the device
	 * to react to the change.
	 */
	ssbn_read32(dev, SSBN_TMSLOW);
	udelay(1);
}

void ssbn_device_enable(struct ssbn_device *dev, u32 core_specific_flags)
{
	u32 val;

	ssbn_device_disable(dev, core_specific_flags);
	ssbn_write32(dev, SSBN_TMSLOW,
		    SSBN_TMSLOW_RESET | SSBN_TMSLOW_CLOCK |
		    SSBN_TMSLOW_FGC | core_specific_flags);
	ssbn_flush_tmslow(dev);

	/* Clear SERR if set. This is a hw bug workaround. */
	if (ssbn_read32(dev, SSBN_TMSHIGH) & SSBN_TMSHIGH_SERR)
		ssbn_write32(dev, SSBN_TMSHIGH, 0);

	val = ssbn_read32(dev, SSBN_IMSTATE);
	if (val & (SSBN_IMSTATE_IBE | SSBN_IMSTATE_TO)) {
		val &= ~(SSBN_IMSTATE_IBE | SSBN_IMSTATE_TO);
		ssbn_write32(dev, SSBN_IMSTATE, val);
	}

	ssbn_write32(dev, SSBN_TMSLOW,
		    SSBN_TMSLOW_CLOCK | SSBN_TMSLOW_FGC |
		    core_specific_flags);
	ssbn_flush_tmslow(dev);

	ssbn_write32(dev, SSBN_TMSLOW, SSBN_TMSLOW_CLOCK |
		    core_specific_flags);
	ssbn_flush_tmslow(dev);
}

/* Wait for bitmask in a register to get set or cleared.
 * timeout is in units of ten-microseconds
 */
static int ssbn_wait_bits(struct ssbn_device *dev, u16 reg, u32 bitmask,
			 int timeout, int set)
{
	u32 val;

	if (!read_poll_timeout_atomic(ssbn_read32, val,
				      set ? (val & bitmask) == bitmask :
					    !(val & bitmask),
				      10, timeout * 10, false, dev, reg))
		return 0;
	dev_err(dev->dev,
		"Timeout waiting for bitmask %08X on register %04X to %s\n",
		bitmask, reg, set ? "set" : "clear");

	return -ETIMEDOUT;
}

void ssbn_device_disable(struct ssbn_device *dev, u32 core_specific_flags)
{
	u32 reject, val;

	if (ssbn_read32(dev, SSBN_TMSLOW) & SSBN_TMSLOW_RESET)
		return;

	reject = ssbn_tmslow_reject_bitmask(dev);

	if (ssbn_read32(dev, SSBN_TMSLOW) & SSBN_TMSLOW_CLOCK) {
		ssbn_write32(dev, SSBN_TMSLOW, reject | SSBN_TMSLOW_CLOCK);
		ssbn_wait_bits(dev, SSBN_TMSLOW, reject, 1000, 1);
		ssbn_wait_bits(dev, SSBN_TMSHIGH, SSBN_TMSHIGH_BUSY, 1000, 0);

		if (ssbn_read32(dev, SSBN_IDLOW) & SSBN_IDLOW_INITIATOR) {
			val = ssbn_read32(dev, SSBN_IMSTATE);
			val |= SSBN_IMSTATE_REJECT;
			ssbn_write32(dev, SSBN_IMSTATE, val);
			ssbn_wait_bits(dev, SSBN_IMSTATE, SSBN_IMSTATE_BUSY, 1000,
				      0);
		}

		ssbn_write32(dev, SSBN_TMSLOW,
			SSBN_TMSLOW_FGC | SSBN_TMSLOW_CLOCK |
			reject | SSBN_TMSLOW_RESET |
			core_specific_flags);
		ssbn_flush_tmslow(dev);

		if (ssbn_read32(dev, SSBN_IDLOW) & SSBN_IDLOW_INITIATOR) {
			val = ssbn_read32(dev, SSBN_IMSTATE);
			val &= ~SSBN_IMSTATE_REJECT;
			ssbn_write32(dev, SSBN_IMSTATE, val);
		}
	}

	ssbn_write32(dev, SSBN_TMSLOW,
		    reject | SSBN_TMSLOW_RESET |
		    core_specific_flags);
	ssbn_flush_tmslow(dev);
}

/* Some chipsets need routing known for PCIe and 64-bit DMA */
static bool ssbn_dma_translation_special_bit(struct ssbn_device *dev)
{
	u16 chip_id = dev->bus->chip_id;

	if (dev->id.coreid == SSBN_DEV_80211) {
		return (chip_id == 0x4322 || chip_id == 43221 ||
			chip_id == 43231 || chip_id == 43222);
	}

	return false;
}

u32 ssbn_dma_translation(struct ssbn_device *dev)
{
	switch (dev->bus->bustype) {
	case SSBN_BUSTYPE_SSB:
		return 0;
	case SSBN_BUSTYPE_PCI:
		if (pci_is_pcie(dev->bus->host_pci) &&
		    ssbn_read32(dev, SSBN_TMSHIGH) & SSBN_TMSHIGH_DMA64) {
			return SSBN_PCIE_DMA_H32;
		} else {
			if (ssbn_dma_translation_special_bit(dev))
				return SSBN_PCIE_DMA_H32;
			else
				return SSBN_PCI_DMA;
		}
	default:
		break;
	}
	return 0;
}

int ssbn_bus_may_powerdown(struct ssbn_bus *bus)
{
	struct ssbn_chipcommon *cc;
	int err = 0;

	/* On buses where more than one core may be working
	 * at a time, we must not powerdown stuff if there are
	 * still cores that may want to run.
	 */
	if (bus->bustype == SSBN_BUSTYPE_SSB)
		goto out;

	cc = &bus->chipco;

	if (!cc->dev)
		goto out;
	if (cc->dev->id.revision < 5)
		goto out;

	ssbn_chipco_set_clockmode(cc, SSBN_CLKMODE_SLOW);
	err = ssbn_pci_xtal(bus, SSBN_GPIO_XTAL | SSBN_GPIO_PLL, 0);
	if (err)
		goto error;
out:
	bus->powered_up = 0;
	return err;
error:
	pr_err("Bus powerdown failed\n");
	goto out;
}

int ssbn_bus_powerup(struct ssbn_bus *bus, bool dynamic_pctl)
{
	int err;
	enum ssbn_clkmode mode;

	err = ssbn_pci_xtal(bus, SSBN_GPIO_XTAL | SSBN_GPIO_PLL, 1);
	if (err)
		goto error;

	bus->powered_up = 1;

	mode = dynamic_pctl ? SSBN_CLKMODE_DYNAMIC : SSBN_CLKMODE_FAST;
	ssbn_chipco_set_clockmode(&bus->chipco, mode);

	return 0;
error:
	pr_err("Bus powerup failed\n");
	return err;
}

static void ssbn_broadcast_value(struct ssbn_device *dev,
				u32 address, u32 data)
{
#ifdef CONFIG_SSBN_DRIVER_PCICORE
	/* This is used for both, PCI and ChipCommon core, so be careful. */
	BUILD_BUG_ON(SSBN_PCICORE_BCAST_ADDR != SSBN_CHIPCO_BCAST_ADDR);
	BUILD_BUG_ON(SSBN_PCICORE_BCAST_DATA != SSBN_CHIPCO_BCAST_DATA);
#endif

	ssbn_write32(dev, SSBN_CHIPCO_BCAST_ADDR, address);
	ssbn_read32(dev, SSBN_CHIPCO_BCAST_ADDR); /* flush */
	ssbn_write32(dev, SSBN_CHIPCO_BCAST_DATA, data);
	ssbn_read32(dev, SSBN_CHIPCO_BCAST_DATA); /* flush */
}

void ssbn_commit_settings(struct ssbn_bus *bus)
{
	struct ssbn_device *dev;

#ifdef CONFIG_SSBN_DRIVER_PCICORE
	dev = bus->chipco.dev ? bus->chipco.dev : bus->pcicore.dev;
#else
	dev = bus->chipco.dev;
#endif
	if (WARN_ON(!dev))
		return;
	/* This forces an update of the cached registers. */
	ssbn_broadcast_value(dev, 0xFD8, 0);
}

int __init ssbn_modinit(void)
{
	if (b43_pci_ssb_bridge_init())
		pr_err("Broadcom 43xx PCI-SSB-bridge initialization failed\n");
	return 0;
}

void ssbn_modexit(void)
{
	b43_pci_ssb_bridge_exit();
}
