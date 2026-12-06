/*
 * Broadcom specific AMBA
 * ChipCommon core driver
 *
 * Copyright 2005, Broadcom Corporation
 * Copyright 2006, 2007, Michael Buesch <m@bues.ch>
 * Copyright 2012, Hauke Mehrtens <hauke@hauke-m.de>
 *
 * Licensed under the GNU/GPL. See COPYING for details.
 */

#include "bcmn_private.h"
#include <linux/bitfield.h>
#include <bcma-next/bcmn.h>

static inline u32 bcmn_cc_write32_masked(struct bcmn_drv_cc *cc, u16 offset,
					 u32 mask, u32 value)
{
	value &= mask;
	value |= bcmn_cc_read32(cc, offset) & ~mask;
	bcmn_cc_write32(cc, offset, value);

	return value;
}

u32 bcmn_chipco_get_alp_clock(struct bcmn_drv_cc *cc)
{
	if (cc->capabilities & BCMN_CC_CAP_PMU)
		return bcmn_pmu_get_alp_clock(cc);

	return 20000000;
}

void bcmn_core_chipcommon_early_init(struct bcmn_drv_cc *cc)
{
	if (cc->early_setup_done)
		return;

	spin_lock_init(&cc->gpio_lock);

	if (cc->core->id.rev >= 11)
		cc->status = bcmn_cc_read32(cc, BCMN_CC_CHIPSTAT);
	cc->capabilities = bcmn_cc_read32(cc, BCMN_CC_CAP);
	if (cc->core->id.rev >= 35)
		cc->capabilities_ext = bcmn_cc_read32(cc, BCMN_CC_CAP_EXT);

	if (cc->capabilities & BCMN_CC_CAP_PMU)
		bcmn_pmu_early_init(cc);

	cc->early_setup_done = true;
}

void bcmn_core_chipcommon_init(struct bcmn_drv_cc *cc)
{
	u32 leddc_on = 10;
	u32 leddc_off = 90;

	if (cc->setup_done)
		return;

	bcmn_core_chipcommon_early_init(cc);

	if (cc->core->id.rev >= 20) {
		u32 pullup = 0, pulldown = 0;

		if (cc->core->bus->chipinfo.id == BCMN_CHIP_ID_BCM43142) {
			pullup = 0x402e0;
			pulldown = 0x20500;
		}

		bcmn_cc_write32(cc, BCMN_CC_GPIOPULLUP, pullup);
		bcmn_cc_write32(cc, BCMN_CC_GPIOPULLDOWN, pulldown);
	}

	if (cc->capabilities & BCMN_CC_CAP_PMU)
		bcmn_pmu_init(cc);
	if (cc->capabilities & BCMN_CC_CAP_PCTL)
		bcmn_err(cc->core->bus, "Power control not implemented!\n");

	if (cc->core->id.rev >= 16) {
		if (cc->core->bus->sprom.leddc_on_time &&
		    cc->core->bus->sprom.leddc_off_time) {
			leddc_on = cc->core->bus->sprom.leddc_on_time;
			leddc_off = cc->core->bus->sprom.leddc_off_time;
		}
		bcmn_cc_write32(cc, BCMN_CC_GPIOTIMER,
			FIELD_PREP(BCMN_CC_GPIOTIMER_ONTIME, leddc_on) |
			FIELD_PREP(BCMN_CC_GPIOTIMER_OFFTIME, leddc_off));
	}

	/*
	 * Bits 5:2 of corecontrol, which the stock driver sets next to the
	 * GPIO timer: wl 6.30.223 writes 0x3c on the Archer T5E, wl 6.30.102.7
	 * pulses the bits low and back high on the DSL-3580L; wl sets bit 2
	 * alone on the HP 2230's BCM43142. Bit 3 is UARTCLKEN; bits 2, 4 and
	 * 5 are not named here.
	 */
	if (cc->core->bus->chipinfo.id == BCMN_CHIP_ID_BCM4352 ||
	    cc->core->bus->chipinfo.id == BCMN_CHIP_ID_BCM4360)
		bcmn_cc_set32(cc, BCMN_CC_CORECTL, 0x3c);
	else if (cc->core->bus->chipinfo.id == BCMN_CHIP_ID_BCM43142)
		bcmn_cc_set32(cc, BCMN_CC_CORECTL, 0x4);

	cc->setup_done = true;
}

u32 bcmn_chipco_gpio_out(struct bcmn_drv_cc *cc, u32 mask, u32 value)
{
	guard(spinlock_irqsave)(&cc->gpio_lock);
	return bcmn_cc_write32_masked(cc, BCMN_CC_GPIOOUT, mask, value);
}

u32 bcmn_chipco_gpio_outen(struct bcmn_drv_cc *cc, u32 mask, u32 value)
{
	guard(spinlock_irqsave)(&cc->gpio_lock);
	return bcmn_cc_write32_masked(cc, BCMN_CC_GPIOOUTEN, mask, value);
}

/*
 * If the bit is set to 0, chipcommon controls this GPIO,
 * if the bit is set to 1, it is used by some part of the chip and not our code.
 */
u32 bcmn_chipco_gpio_control(struct bcmn_drv_cc *cc, u32 mask, u32 value)
{
	guard(spinlock_irqsave)(&cc->gpio_lock);
	return bcmn_cc_write32_masked(cc, BCMN_CC_GPIOCTL, mask, value);
}

