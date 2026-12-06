/*
 * Sonics Silicon Backplane
 * Broadcom ChipCommon core driver
 *
 * Copyright 2005, Broadcom Corporation
 * Copyright 2006, 2007, Michael Buesch <m@bues.ch>
 * Copyright 2012, Hauke Mehrtens <hauke@hauke-m.de>
 *
 * Licensed under the GNU/GPL. See COPYING for details.
 */

#include "ssbn_private.h"

#include <ssb-next/ssbn.h>
#include <ssb-next/ssbn_regs.h>
#include <linux/bitfield.h>
#include <linux/pci.h>

/* Clock sources */
enum ssbn_clksrc {
	/* PCI clock */
	SSBN_CHIPCO_CLKSRC_PCI,
	/* Crystal slow clock oscillator */
	SSBN_CHIPCO_CLKSRC_XTALOS,
	/* Low power oscillator */
	SSBN_CHIPCO_CLKSRC_LOPWROS,
};

static inline u32 chipco_write32_masked(struct ssbn_chipcommon *cc, u16 offset,
					u32 mask, u32 value)
{
	value &= mask;
	value |= chipco_read32(cc, offset) & ~mask;
	chipco_write32(cc, offset, value);

	return value;
}

void ssbn_chipco_set_clockmode(struct ssbn_chipcommon *cc,
			      enum ssbn_clkmode mode)
{
	struct ssbn_device *ccdev = cc->dev;
	struct ssbn_bus *bus;
	u32 tmp;

	if (!ccdev)
		return;
	bus = ccdev->bus;

	/* We support SLOW only on 6..9 */
	if (ccdev->id.revision >= 10 && mode == SSBN_CLKMODE_SLOW)
		mode = SSBN_CLKMODE_DYNAMIC;

	if (cc->capabilities & SSBN_CHIPCO_CAP_PMU)
		return; /* PMU controls clockmode, separated function needed */
	WARN_ON(ccdev->id.revision >= 20);

	/* chipcommon cores prior to rev6 don't support dynamic clock control */
	if (ccdev->id.revision < 6)
		return;

	/* ChipCommon cores rev10+ need testing */
	if (ccdev->id.revision >= 10)
		return;

	if (!(cc->capabilities & SSBN_CHIPCO_CAP_PCTL))
		return;

	switch (mode) {
	case SSBN_CLKMODE_SLOW: /* For revs 6..9 only */
		tmp = chipco_read32(cc, SSBN_CHIPCO_SLOWCLKCTL);
		tmp |= SSBN_CHIPCO_SLOWCLKCTL_FSLOW;
		chipco_write32(cc, SSBN_CHIPCO_SLOWCLKCTL, tmp);
		break;
	case SSBN_CLKMODE_FAST:
		if (ccdev->id.revision < 10) {
			ssbn_pci_xtal(bus, SSBN_GPIO_XTAL, 1); /* Force crystal on */
			tmp = chipco_read32(cc, SSBN_CHIPCO_SLOWCLKCTL);
			tmp &= ~SSBN_CHIPCO_SLOWCLKCTL_FSLOW;
			tmp |= SSBN_CHIPCO_SLOWCLKCTL_IPLL;
			chipco_write32(cc, SSBN_CHIPCO_SLOWCLKCTL, tmp);
		} else {
			chipco_write32(cc, SSBN_CHIPCO_SYSCLKCTL,
				(chipco_read32(cc, SSBN_CHIPCO_SYSCLKCTL) |
				 SSBN_CHIPCO_SYSCLKCTL_FORCEHT));
			/* udelay(150); TODO: not available in early init */
		}
		break;
	case SSBN_CLKMODE_DYNAMIC:
		if (ccdev->id.revision < 10) {
			tmp = chipco_read32(cc, SSBN_CHIPCO_SLOWCLKCTL);
			tmp &= ~SSBN_CHIPCO_SLOWCLKCTL_FSLOW;
			tmp &= ~SSBN_CHIPCO_SLOWCLKCTL_IPLL;
			tmp &= ~SSBN_CHIPCO_SLOWCLKCTL_ENXTAL;
			if ((tmp & SSBN_CHIPCO_SLOWCLKCTL_SRC) !=
			    SSBN_CHIPCO_SLOWCLKCTL_SRC_XTAL)
				tmp |= SSBN_CHIPCO_SLOWCLKCTL_ENXTAL;
			chipco_write32(cc, SSBN_CHIPCO_SLOWCLKCTL, tmp);

			/* For dynamic control, we have to release our xtal_pu
			 * "force on" */
			if (tmp & SSBN_CHIPCO_SLOWCLKCTL_ENXTAL)
				ssbn_pci_xtal(bus, SSBN_GPIO_XTAL, 0);
		} else {
			chipco_write32(cc, SSBN_CHIPCO_SYSCLKCTL,
				(chipco_read32(cc, SSBN_CHIPCO_SYSCLKCTL) &
				 ~SSBN_CHIPCO_SYSCLKCTL_FORCEHT));
		}
		break;
	default:
		WARN_ON(1);
	}
}

/* Get the Slow Clock Source */
static enum ssbn_clksrc chipco_pctl_get_slowclksrc(struct ssbn_chipcommon *cc)
{
	struct ssbn_bus *bus = cc->dev->bus;
	u32 tmp;

	if (cc->dev->id.revision < 6) {
		if (bus->bustype == SSBN_BUSTYPE_SSB ||
		    bus->bustype == SSBN_BUSTYPE_PCMCIA)
			return SSBN_CHIPCO_CLKSRC_XTALOS;
		if (bus->bustype == SSBN_BUSTYPE_PCI) {
			pci_read_config_dword(bus->host_pci, SSBN_GPIO_OUT, &tmp);
			if (tmp & 0x10)
				return SSBN_CHIPCO_CLKSRC_PCI;
			return SSBN_CHIPCO_CLKSRC_XTALOS;
		}
	}
	if (cc->dev->id.revision < 10) {
		tmp = chipco_read32(cc, SSBN_CHIPCO_SLOWCLKCTL);
		tmp &= 0x7;
		if (tmp == 0)
			return SSBN_CHIPCO_CLKSRC_LOPWROS;
		if (tmp == 1)
			return SSBN_CHIPCO_CLKSRC_XTALOS;
		if (tmp == 2)
			return SSBN_CHIPCO_CLKSRC_PCI;
	}

	return SSBN_CHIPCO_CLKSRC_XTALOS;
}

/* Get maximum or minimum (depending on get_max flag) slowclock frequency. */
static int chipco_pctl_clockfreqlimit(struct ssbn_chipcommon *cc, int get_max)
{
	int limit;
	enum ssbn_clksrc clocksrc;
	int divisor = 1;
	u32 tmp;

	clocksrc = chipco_pctl_get_slowclksrc(cc);
	if (cc->dev->id.revision < 6) {
		switch (clocksrc) {
		case SSBN_CHIPCO_CLKSRC_PCI:
			divisor = 64;
			break;
		case SSBN_CHIPCO_CLKSRC_XTALOS:
			divisor = 32;
			break;
		default:
			WARN_ON(1);
		}
	} else if (cc->dev->id.revision < 10) {
		switch (clocksrc) {
		case SSBN_CHIPCO_CLKSRC_LOPWROS:
			break;
		case SSBN_CHIPCO_CLKSRC_XTALOS:
		case SSBN_CHIPCO_CLKSRC_PCI:
			tmp = chipco_read32(cc, SSBN_CHIPCO_SLOWCLKCTL);
			divisor = FIELD_GET(SSBN_CHIPCO_SLOWCLKCTL_CLKDIV, tmp) + 1;
			divisor *= 4;
			break;
		}
	} else {
		tmp = chipco_read32(cc, SSBN_CHIPCO_SYSCLKCTL);
		divisor = FIELD_GET(SSBN_CHIPCO_SYSCLKCTL_CLKDIV, tmp) + 1;
		divisor *= 4;
	}

	switch (clocksrc) {
	case SSBN_CHIPCO_CLKSRC_LOPWROS:
		if (get_max)
			limit = 43000;
		else
			limit = 25000;
		break;
	case SSBN_CHIPCO_CLKSRC_XTALOS:
		if (get_max)
			limit = 20200000;
		else
			limit = 19800000;
		break;
	case SSBN_CHIPCO_CLKSRC_PCI:
		if (get_max)
			limit = 34000000;
		else
			limit = 25000000;
		break;
	}
	limit /= divisor;

	return limit;
}

static void chipco_powercontrol_init(struct ssbn_chipcommon *cc)
{
	struct ssbn_bus *bus = cc->dev->bus;

	if (bus->chip_id == 0x4321) {
		if (bus->chip_rev == 0)
			chipco_write32(cc, SSBN_CHIPCO_CHIPCTL, 0x3A4);
		else if (bus->chip_rev == 1)
			chipco_write32(cc, SSBN_CHIPCO_CHIPCTL, 0xA4);
	}

	if (!(cc->capabilities & SSBN_CHIPCO_CAP_PCTL))
		return;

	if (cc->dev->id.revision >= 10) {
		/* Set Idle Power clock rate to 1Mhz */
		chipco_write32(cc, SSBN_CHIPCO_SYSCLKCTL,
			       (chipco_read32(cc, SSBN_CHIPCO_SYSCLKCTL) &
				0x0000FFFF) | 0x00040000);
	} else {
		int maxfreq;

		maxfreq = chipco_pctl_clockfreqlimit(cc, 1);
		chipco_write32(cc, SSBN_CHIPCO_PLLONDELAY,
			       (maxfreq * 150 + 999999) / 1000000);
		chipco_write32(cc, SSBN_CHIPCO_FREFSELDELAY,
			       (maxfreq * 15 + 999999) / 1000000);
	}
}

/* https://bcm-v4.sipsolutions.net/802.11/PmuFastPwrupDelay */
static u16 pmu_fast_powerup_delay(struct ssbn_chipcommon *cc)
{
	struct ssbn_bus *bus = cc->dev->bus;

	switch (bus->chip_id) {
	case 0x4312:
	case 0x4322:
	case 0x4328:
		return 7000;
	case 0x4325:
		/* TODO: */
	default:
		return 15000;
	}
}

/* https://bcm-v4.sipsolutions.net/802.11/ClkctlFastPwrupDelay */
static void calc_fast_powerup_delay(struct ssbn_chipcommon *cc)
{
	struct ssbn_bus *bus = cc->dev->bus;
	int minfreq;
	unsigned int tmp;
	u32 pll_on_delay;

	if (bus->bustype != SSBN_BUSTYPE_PCI)
		return;

	if (cc->capabilities & SSBN_CHIPCO_CAP_PMU) {
		cc->fast_pwrup_delay = pmu_fast_powerup_delay(cc);
		return;
	}

	if (!(cc->capabilities & SSBN_CHIPCO_CAP_PCTL))
		return;

	minfreq = chipco_pctl_clockfreqlimit(cc, 0);
	pll_on_delay = chipco_read32(cc, SSBN_CHIPCO_PLLONDELAY);
	tmp = (((pll_on_delay + 2) * 1000000) + (minfreq - 1)) / minfreq;
	WARN_ON(tmp & ~0xFFFF);

	cc->fast_pwrup_delay = tmp;
}

void ssbn_chipcommon_init(struct ssbn_chipcommon *cc)
{
	if (!cc->dev)
		return; /* We don't have a ChipCommon */

	spin_lock_init(&cc->gpio_lock);

	if (cc->dev->id.revision >= 11)
		cc->status = chipco_read32(cc, SSBN_CHIPCO_CHIPSTAT);
	dev_dbg(cc->dev->dev, "chipcommon status is 0x%x\n", cc->status);

	if (cc->dev->id.revision >= 20) {
		chipco_write32(cc, SSBN_CHIPCO_GPIOPULLUP, 0);
		chipco_write32(cc, SSBN_CHIPCO_GPIOPULLDOWN, 0);
	}

	ssbn_pmu_init(cc);
	chipco_powercontrol_init(cc);
	ssbn_chipco_set_clockmode(cc, SSBN_CLKMODE_FAST);
	calc_fast_powerup_delay(cc);
}

void ssbn_chipco_suspend(struct ssbn_chipcommon *cc)
{
	if (!cc->dev)
		return;
	ssbn_chipco_set_clockmode(cc, SSBN_CLKMODE_SLOW);
}

void ssbn_chipco_resume(struct ssbn_chipcommon *cc)
{
	if (!cc->dev)
		return;
	chipco_powercontrol_init(cc);
	ssbn_chipco_set_clockmode(cc, SSBN_CLKMODE_FAST);
}

/* Get the bus clock */
void ssbn_chipco_get_clockcontrol(struct ssbn_chipcommon *cc,
				 u32 *plltype, u32 *n, u32 *m)
{
	*n = chipco_read32(cc, SSBN_CHIPCO_CLOCK_N);
	*plltype = (cc->capabilities & SSBN_CHIPCO_CAP_PLLT);
	switch (*plltype) {
	case SSBN_PLLTYPE_6: /* 100/200 or 120/240 only */
		*m = chipco_read32(cc, SSBN_CHIPCO_CLOCK_MIPS);
		break;
	case SSBN_PLLTYPE_3: /* 25Mhz, 2 dividers */
		if (cc->dev->bus->chip_id != 0x5365) {
			*m = chipco_read32(cc, SSBN_CHIPCO_CLOCK_M2);
			break;
		}
		fallthrough;
	default:
		*m = chipco_read32(cc, SSBN_CHIPCO_CLOCK_SB);
	}
}

u32 ssbn_chipco_gpio_control(struct ssbn_chipcommon *cc, u32 mask, u32 value)
{
	guard(spinlock_irqsave)(&cc->gpio_lock);
	return chipco_write32_masked(cc, SSBN_CHIPCO_GPIOCTL, mask, value);
}

