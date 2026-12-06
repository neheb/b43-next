/*
 * Sonics Silicon Backplane
 * Broadcom PCI-core driver
 *
 * Copyright 2005, Broadcom Corporation
 * Copyright 2006, 2007, Michael Buesch <m@bues.ch>
 *
 * Licensed under the GNU/GPL. See COPYING for details.
 */

#include "ssbn_private.h"

#include <ssb-next/ssbn.h>
#include <linux/bitfield.h>
#include <linux/pci.h>
#include <linux/delay.h>
#include <linux/iopoll.h>

static u32 ssbn_pcie_read(struct ssbn_pcicore *pc, u32 address);
static void ssbn_pcie_write(struct ssbn_pcicore *pc, u32 address, u32 data);
static u16 ssbn_pcie_mdio_read(struct ssbn_pcicore *pc, u8 device, u8 address);
static void ssbn_pcie_mdio_write(struct ssbn_pcicore *pc, u8 device,
				u8 address, u16 data);

static inline
u32 pcicore_read32(struct ssbn_pcicore *pc, u16 offset)
{
	return ssbn_read32(pc->dev, offset);
}

static inline
void pcicore_write32(struct ssbn_pcicore *pc, u16 offset, u32 value)
{
	ssbn_write32(pc->dev, offset, value);
}

static inline
u16 pcicore_read16(struct ssbn_pcicore *pc, u16 offset)
{
	return ssbn_read16(pc->dev, offset);
}

static inline
void pcicore_write16(struct ssbn_pcicore *pc, u16 offset, u16 value)
{
	ssbn_write16(pc->dev, offset, value);
}

/**************************************************
 * Code for hostmode operation.
 **************************************************/

/**************************************************
 * Workarounds.
 **************************************************/

static void ssbn_pcicore_fix_sprom_core_index(struct ssbn_pcicore *pc)
{
	u16 tmp = pcicore_read16(pc, SSBN_PCICORE_SPROM(0));
	if (((tmp & 0xF000) >> 12) != pc->dev->core_index) {
		tmp &= ~0xF000;
		tmp |= (pc->dev->core_index << 12);
		pcicore_write16(pc, SSBN_PCICORE_SPROM(0), tmp);
	}
}

static u8 ssbn_pcicore_polarity_workaround(struct ssbn_pcicore *pc)
{
	return (ssbn_pcie_read(pc, 0x204) & 0x10) ? 0xC0 : 0x80;
}

static void ssbn_pcicore_serdes_workaround(struct ssbn_pcicore *pc)
{
	const u8 serdes_pll_device = 0x1D;
	const u8 serdes_rx_device = 0x1F;
	u16 tmp;

	ssbn_pcie_mdio_write(pc, serdes_rx_device, 1 /* Control */,
			    ssbn_pcicore_polarity_workaround(pc));
	tmp = ssbn_pcie_mdio_read(pc, serdes_pll_device, 1 /* Control */);
	if (tmp & 0x4000)
		ssbn_pcie_mdio_write(pc, serdes_pll_device, 1, tmp & ~0x4000);
}

static void ssbn_pcicore_pci_setup_workarounds(struct ssbn_pcicore *pc)
{
	struct ssbn_device *pdev = pc->dev;
	struct ssbn_bus *bus = pdev->bus;
	u32 tmp;

	tmp = pcicore_read32(pc, SSBN_PCICORE_SBTOPCI2);
	tmp |= SSBN_PCICORE_SBTOPCI_PREF;
	tmp |= SSBN_PCICORE_SBTOPCI_BURST;
	pcicore_write32(pc, SSBN_PCICORE_SBTOPCI2, tmp);

	if (pdev->id.revision < 5) {
		tmp = ssbn_read32(pdev, SSBN_IMCFGLO);
		tmp &= ~SSBN_IMCFGLO_SERTO;
		tmp |= 2;
		tmp &= ~SSBN_IMCFGLO_REQTO;
		tmp |= FIELD_PREP(SSBN_IMCFGLO_REQTO, 3);
		ssbn_write32(pdev, SSBN_IMCFGLO, tmp);
		ssbn_commit_settings(bus);
	} else if (pdev->id.revision >= 11) {
		tmp = pcicore_read32(pc, SSBN_PCICORE_SBTOPCI2);
		tmp |= SSBN_PCICORE_SBTOPCI_MRM;
		pcicore_write32(pc, SSBN_PCICORE_SBTOPCI2, tmp);
	}
}

static void ssbn_pcicore_pcie_setup_workarounds(struct ssbn_pcicore *pc)
{
	u32 tmp;
	u8 rev = pc->dev->id.revision;

	if (rev == 0 || rev == 1) {
		/* TLP Workaround register. */
		tmp = ssbn_pcie_read(pc, 0x4);
		tmp |= 0x8;
		ssbn_pcie_write(pc, 0x4, tmp);
	}
	if (rev == 1) {
		/* DLLP Link Control register. */
		tmp = ssbn_pcie_read(pc, 0x100);
		tmp |= 0x40;
		ssbn_pcie_write(pc, 0x100, tmp);
	}

	if (rev == 0) {
		const u8 serdes_rx_device = 0x1F;

		ssbn_pcie_mdio_write(pc, serdes_rx_device,
					2 /* Timer */, 0x8128);
		ssbn_pcie_mdio_write(pc, serdes_rx_device,
					6 /* CDR */, 0x0100);
		ssbn_pcie_mdio_write(pc, serdes_rx_device,
					7 /* CDR BW */, 0x1466);
	} else if (rev == 3 || rev == 4 || rev == 5) {
		/* TODO: DLLP Power Management Threshold */
		ssbn_pcicore_serdes_workaround(pc);
		/* TODO: ASPM */
	} else if (rev == 7) {
		/* TODO: No PLL down */
	}

	if (rev >= 6) {
		/* Miscellaneous Configuration Fixup */
		tmp = pcicore_read16(pc, SSBN_PCICORE_SPROM(5));
		if (!(tmp & 0x8000))
			pcicore_write16(pc, SSBN_PCICORE_SPROM(5),
					tmp | 0x8000);
	}
}

/**************************************************
 * Generic and Clientmode operation code.
 **************************************************/

static void ssbn_pcicore_init_clientmode(struct ssbn_pcicore *pc)
{
	struct ssbn_device *pdev = pc->dev;
	struct ssbn_bus *bus = pdev->bus;

	if (bus->bustype == SSBN_BUSTYPE_PCI)
		ssbn_pcicore_fix_sprom_core_index(pc);

	/* Disable PCI interrupts. */
	ssbn_write32(pdev, SSBN_INTVEC, 0);

	/* Additional PCIe always once-executed workarounds */
	if (pc->dev->id.coreid == SSBN_DEV_PCIE) {
		ssbn_pcicore_serdes_workaround(pc);
		/* TODO: ASPM */
		/* TODO: Clock Request Update */
	}
}

void ssbn_pcicore_init(struct ssbn_pcicore *pc)
{
	struct ssbn_device *dev = pc->dev;

	if (!dev)
		return;
	if (!ssbn_device_is_enabled(dev))
		ssbn_device_enable(dev, 0);

	if (!pc->hostmode)
		ssbn_pcicore_init_clientmode(pc);
}

static u32 ssbn_pcie_read(struct ssbn_pcicore *pc, u32 address)
{
	pcicore_write32(pc, 0x130, address);
	return pcicore_read32(pc, 0x134);
}

static void ssbn_pcie_write(struct ssbn_pcicore *pc, u32 address, u32 data)
{
	pcicore_write32(pc, 0x130, address);
	pcicore_write32(pc, 0x134, data);
}

static void ssbn_pcie_mdio_set_phy(struct ssbn_pcicore *pc, u8 phy)
{
	const u16 mdio_control = 0x128;
	const u16 mdio_data = 0x12C;
	u32 v;

	v = BIT(30); /* Start of Transaction */
	v |= BIT(28); /* Write Transaction */
	v |= BIT(17); /* Turnaround */
	v |= (0x1F << 18);
	v |= (phy << 4);
	pcicore_write32(pc, mdio_data, v);

	udelay(10);
	read_poll_timeout(pcicore_read32, v, v & 0x100 /* Trans complete */,
			  1000, 200 * USEC_PER_MSEC, false, pc, mdio_control);
}

static u16 ssbn_pcie_mdio_read(struct ssbn_pcicore *pc, u8 device, u8 address)
{
	const u16 mdio_control = 0x128;
	const u16 mdio_data = 0x12C;
	int max_retries = 10;
	u16 ret = 0;
	u32 v;

	v = 0x80; /* Enable Preamble Sequence */
	v |= 0x2; /* MDIO Clock Divisor */
	pcicore_write32(pc, mdio_control, v);

	if (pc->dev->id.revision >= 10) {
		max_retries = 200;
		ssbn_pcie_mdio_set_phy(pc, device);
	}

	v = BIT(30); /* Start of Transaction */
	v |= BIT(29); /* Read Transaction */
	v |= BIT(17); /* Turnaround */
	if (pc->dev->id.revision < 10)
		v |= (u32)device << 22;
	v |= (u32)address << 18;
	pcicore_write32(pc, mdio_data, v);
	/* Wait for the device to complete the transaction */
	udelay(10);
	if (!read_poll_timeout(pcicore_read32, v,
			       v & 0x100 /* Trans complete */,
			       1000, max_retries * USEC_PER_MSEC, false,
			       pc, mdio_control)) {
		udelay(10);
		ret = pcicore_read32(pc, mdio_data);
	}
	pcicore_write32(pc, mdio_control, 0);
	return ret;
}

static void ssbn_pcie_mdio_write(struct ssbn_pcicore *pc, u8 device,
				u8 address, u16 data)
{
	const u16 mdio_control = 0x128;
	const u16 mdio_data = 0x12C;
	int max_retries = 10;
	u32 v;

	v = 0x80; /* Enable Preamble Sequence */
	v |= 0x2; /* MDIO Clock Divisor */
	pcicore_write32(pc, mdio_control, v);

	if (pc->dev->id.revision >= 10) {
		max_retries = 200;
		ssbn_pcie_mdio_set_phy(pc, device);
	}

	v = BIT(30); /* Start of Transaction */
	v |= BIT(28); /* Write Transaction */
	v |= BIT(17); /* Turnaround */
	if (pc->dev->id.revision < 10)
		v |= (u32)device << 22;
	v |= (u32)address << 18;
	v |= data;
	pcicore_write32(pc, mdio_data, v);
	/* Wait for the device to complete the transaction */
	udelay(10);
	read_poll_timeout(pcicore_read32, v, v & 0x100 /* Trans complete */,
			  1000, max_retries * USEC_PER_MSEC, false,
			  pc, mdio_control);
	pcicore_write32(pc, mdio_control, 0);
}

int ssbn_pcicore_dev_irqvecs_enable(struct ssbn_pcicore *pc,
				   struct ssbn_device *dev)
{
	struct ssbn_device *pdev = pc->dev;
	struct ssbn_bus *bus;
	int err = 0;
	u32 tmp;

	if (dev->bus->bustype != SSBN_BUSTYPE_PCI) {
		/* This SSB device is not on a PCI host-bus. So the IRQs are
		 * not routed through the PCI core.
		 * So we must not enable routing through the PCI core.
		 */
		goto out;
	}

	if (!pdev)
		goto out;
	bus = pdev->bus;

	might_sleep_if(pdev->id.coreid != SSBN_DEV_PCI);

	/* Enable interrupts for this device. */
	if ((pdev->id.revision >= 6) || (pdev->id.coreid == SSBN_DEV_PCIE)) {
		u32 coremask;

		/* Calculate the "coremask" for the device. */
		coremask = (BIT(dev->core_index));

		WARN_ON(bus->bustype != SSBN_BUSTYPE_PCI);
		err = pci_read_config_dword(bus->host_pci, SSBN_PCI_IRQMASK, &tmp);
		if (err)
			goto out;
		tmp |= coremask << 8;
		err = pci_write_config_dword(bus->host_pci, SSBN_PCI_IRQMASK, tmp);
		if (err)
			goto out;
	} else {
		u32 intvec;

		intvec = ssbn_read32(pdev, SSBN_INTVEC);
		tmp = ssbn_read32(dev, SSBN_TPSFLAG);
		tmp &= SSBN_TPSFLAG_BPFLAG;
		intvec |= BIT(tmp);
		ssbn_write32(pdev, SSBN_INTVEC, intvec);
	}

	/* Setup PCIcore operation. */
	if (pc->setup_done)
		goto out;
	if (pdev->id.coreid == SSBN_DEV_PCI) {
		ssbn_pcicore_pci_setup_workarounds(pc);
	} else {
		WARN_ON(pdev->id.coreid != SSBN_DEV_PCIE);
		ssbn_pcicore_pcie_setup_workarounds(pc);
	}
	pc->setup_done = 1;
out:
	return err;
}
