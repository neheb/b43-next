/*
 * Broadcom specific AMBA
 * Bus subsystem
 *
 * Licensed under the GNU/GPL. See COPYING for details.
 */

#include "bcmn_private.h"
#include <linux/iopoll.h>
#include <bcma-next/bcmn.h>
#include <linux/slab.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>

/* contains the number the next bus should get. */
static unsigned int bcmn_bus_next_num;

/* bcmn_buses_mutex locks the bcmn_bus_next_num */
static DEFINE_MUTEX(bcmn_buses_mutex);

/* The driver of the cores the buses do not handle themselves: b43 */
static struct bcmn_driver *bcmn_drv;

static u16 bcmn_cc_core_id(struct bcmn_bus *bus)
{
	if (bus->chipinfo.id == BCMN_CHIP_ID_BCM4706)
		return BCMN_CORE_4706_CHIPCOMMON;
	return BCMN_CORE_CHIPCOMMON;
}

struct bcmn_device *bcmn_find_core_unit(struct bcmn_bus *bus, u16 coreid,
					u8 unit)
{
	struct bcmn_device *core;

	list_for_each_entry(core, &bus->cores, list) {
		if (core->id.id == coreid && core->core_unit == unit)
			return core;
	}
	return NULL;
}

bool bcmn_wait_value(struct bcmn_device *core, u16 reg, u32 mask, u32 value,
		     int timeout)
{
	u32 val;

	if (!read_poll_timeout_atomic(bcmn_read32, val, (val & mask) == value,
				      10, jiffies_to_usecs(timeout), false,
				      core, reg))
		return true;

	bcmn_warn(core->bus, "Timeout waiting for register 0x%04X!\n", reg);

	return false;
}

static void bcmn_release_core_dev(struct device *dev)
{
	struct bcmn_device *core = container_of(dev, struct bcmn_device, dev);
	if (core->io_addr)
		iounmap(core->io_addr);
	if (core->io_wrap)
		iounmap(core->io_wrap);
	kfree(core);
}

static struct device_node *bcmn_of_find_child_device(struct device *parent,
						     struct bcmn_device *core)
{
	struct device_node *node;
	int ret;

	if (!parent->of_node)
		return NULL;

	for_each_child_of_node(parent->of_node, node) {
		struct resource res;
		ret = of_address_to_resource(node, 0, &res);
		if (ret)
			continue;
		if (res.start == core->addr)
			return node;
	}
	return NULL;
}

static int bcmn_of_irq_parse(struct device *parent,
			     struct bcmn_device *core,
			     struct of_phandle_args *out_irq, int num)
{
	__be32 laddr[1];
	int rc;

	if (core->dev.of_node) {
		rc = of_irq_parse_one(core->dev.of_node, num, out_irq);
		if (!rc)
			return rc;
	}

	out_irq->np = parent->of_node;
	out_irq->args_count = 1;
	out_irq->args[0] = num;

	laddr[0] = cpu_to_be32(core->addr);
	return of_irq_parse_raw(laddr, out_irq);
}

static unsigned int bcmn_of_get_irq(struct device *parent,
				    struct bcmn_device *core, int num)
{
	struct of_phandle_args out_irq;
	int ret;

	if (!IS_ENABLED(CONFIG_OF_IRQ) || !parent->of_node)
		return 0;

	ret = bcmn_of_irq_parse(parent, core, &out_irq, num);
	if (ret) {
		bcmn_debug(core->bus, "bcmn_of_get_irq() failed with rc=%d\n",
			   ret);
		return 0;
	}

	return irq_create_of_mapping(&out_irq);
}

static void bcmn_of_fill_device(struct device *parent,
				struct bcmn_device *core)
{
	struct device_node *node;

	node = bcmn_of_find_child_device(parent, core);
	if (node)
		core->dev.of_node = node;

	core->irq = bcmn_of_get_irq(parent, core, 0);
}

void bcmn_prepare_core(struct bcmn_bus *bus, struct bcmn_device *core)
{
	device_initialize(&core->dev);
	core->dev.release = bcmn_release_core_dev;
	dev_set_name(&core->dev, "bcmn%d:%d", bus->num, core->core_index);
	core->dev.parent = bus->dev;
	if (bus->dev)
		bcmn_of_fill_device(bus->dev, core);

	switch (bus->hosttype) {
	case BCMN_HOSTTYPE_PCI:
		core->dma_dev = bus->dev;
		core->irq = bus->host_pci->irq;
		break;
	case BCMN_HOSTTYPE_SOC:
		core->dma_dev = bus->dev;
		break;
	case BCMN_HOSTTYPE_SDIO:
		break;
	}
}

void bcmn_init_bus(struct bcmn_bus *bus)
{
	scoped_guard(mutex, &bcmn_buses_mutex)
		bus->num = bcmn_bus_next_num++;

	INIT_LIST_HEAD(&bus->cores);
	bus->nr_cores = 0;

	bcmn_detect_chip(bus);
}

static bool bcmn_core_match(const struct bcmn_driver *drv,
			    const struct bcmn_device *core)
{
	const struct bcmn_device_id *cid = &core->id;
	const struct bcmn_device_id *did;

	for (did = drv->id_table; did->manuf || did->id || did->rev; did++) {
		if ((did->manuf == cid->manuf || did->manuf == BCMN_ANY_MANUF) &&
		    (did->id == cid->id || did->id == BCMN_ANY_ID) &&
		    (did->rev == cid->rev || did->rev == BCMN_ANY_REV) &&
		    (did->class == cid->class || did->class == BCMN_ANY_CLASS))
			return true;
	}
	return false;
}

/*
 * Each core the driver takes becomes a device under the host's, the parent
 * of its wiphy, and is probed here.
 */
static void bcmn_probe_cores(struct bcmn_bus *bus)
{
	struct bcmn_device *core;
	int err;

	if (!bcmn_drv)
		return;

	list_for_each_entry(core, &bus->cores, list) {
		struct device_node *np = core->dev.of_node;

		if (!bcmn_core_match(bcmn_drv, core) ||
		    (np && !of_device_is_available(np)))
			continue;

		err = device_add(&core->dev);
		if (err) {
			bcmn_err(bus, "Could not register dev for core 0x%03X\n",
				 core->id.id);
			continue;
		}

		err = bcmn_drv->probe(core);
		if (err) {
			dev_err(&core->dev, "probe failed: %d\n", err);
			device_del(&core->dev);
			continue;
		}
		core->probed = true;
	}
}

void bcmn_unregister_cores(struct bcmn_bus *bus)
{
	struct bcmn_device *core, *tmp;

	list_for_each_entry_safe(core, tmp, &bus->cores, list) {
		if (!core->probed)
			continue;
		list_del(&core->list);
		if (bcmn_drv->remove)
			bcmn_drv->remove(core);
		device_unregister(&core->dev);
	}

	/* Now no one uses internally-handled cores, we can free them */
	list_for_each_entry_safe(core, tmp, &bus->cores, list) {
		list_del(&core->list);
		put_device(&core->dev);
	}
}

int bcmn_bus_register(struct bcmn_bus *bus)
{
	int err;
	struct bcmn_device *core;

	/* Scan for devices (cores) */
	err = bcmn_bus_scan(bus);
	if (err) {
		bcmn_err(bus, "Failed to scan: %d\n", err);
		return err;
	}

	/* Early init CC core */
	core = bcmn_find_core(bus, bcmn_cc_core_id(bus));
	if (core) {
		bus->drv_cc.core = core;
		bcmn_core_chipcommon_early_init(&bus->drv_cc);
	}

	/* Early init PCIE core */
	core = bcmn_find_core(bus, BCMN_CORE_PCIE);
	if (core) {
		bus->drv_pci[0].core = core;
		bcmn_core_pci_early_init(&bus->drv_pci[0]);
	}

	if (bus->dev)
		of_platform_default_populate(bus->dev->of_node, NULL, bus->dev);

	/* Try to get SPROM */
	err = bcmn_sprom_get(bus);
	if (err == -ENOENT) {
		bcmn_err(bus, "No SPROM available\n");
	} else if (err)
		bcmn_err(bus, "Failed to get SPROM: %d\n", err);

	/* Init CC core */
	core = bcmn_find_core(bus, bcmn_cc_core_id(bus));
	if (core) {
		bus->drv_cc.core = core;
		bcmn_core_chipcommon_init(&bus->drv_cc);
	}

	/* Init PCIE core */
	core = bcmn_find_core_unit(bus, BCMN_CORE_PCIE, 0);
	if (core) {
		bus->drv_pci[0].core = core;
		bcmn_core_pci_init(&bus->drv_pci[0]);
	}

	/* Init PCIE core */
	core = bcmn_find_core_unit(bus, BCMN_CORE_PCIE, 1);
	if (core) {
		bus->drv_pci[1].core = core;
		bcmn_core_pci_init(&bus->drv_pci[1]);
	}

	/* Init PCIe Gen 2 core */
	core = bcmn_find_core_unit(bus, BCMN_CORE_PCIE2, 0);
	if (core) {
		bus->drv_pcie2.core = core;
		bcmn_core_pcie2_init(&bus->drv_pcie2);
	}

	bcmn_probe_cores(bus);

	bcmn_info(bus, "Bus registered\n");

	return 0;
}

void bcmn_bus_unregister(struct bcmn_bus *bus)
{
	bcmn_unregister_cores(bus);
}

int bcmn_bus_suspend(struct bcmn_bus *bus)
{
	struct bcmn_device *core;

	list_for_each_entry(core, &bus->cores, list) {
		if (core->probed && bcmn_drv->suspend)
			bcmn_drv->suspend(core);
	}
	return 0;
}

int bcmn_bus_resume(struct bcmn_bus *bus)
{
	struct bcmn_device *core;

	/* Init CC core */
	if (bus->drv_cc.core) {
		bus->drv_cc.setup_done = false;
		bcmn_core_chipcommon_init(&bus->drv_cc);
	}

	list_for_each_entry(core, &bus->cores, list) {
		if (core->probed && bcmn_drv->resume)
			bcmn_drv->resume(core);
	}

	return 0;
}

/* Before bcmn_modinit(): the hosts probe the driver's cores as they come */
int __bcmn_driver_register(struct bcmn_driver *drv, struct module *owner)
{
	bcmn_drv = drv;
	return 0;
}

/* After bcmn_modexit(), which has removed the cores */
void bcmn_driver_unregister(struct bcmn_driver *drv)
{
	bcmn_drv = NULL;
}

/* Main initialization has to be done with SPI/mtd/NAND/SPROM available */
int __init bcmn_modinit(void)
{
	int err;

	err = bcmn_host_soc_bcm6362_register_driver();
	if (err) {
		pr_err("BCM6362 WLAN host initialization failed\n");
		err = 0;
	}
#ifdef CONFIG_BCMN_HOST_PCI
	err = bcmn_host_pci_init();
	if (err) {
		pr_err("PCI host initialization failed\n");
		err = 0;
	}
#endif

	return err;
}

void bcmn_modexit(void)
{
#ifdef CONFIG_BCMN_HOST_PCI
	bcmn_host_pci_exit();
#endif
	bcmn_host_soc_bcm6362_unregister_driver();
}
