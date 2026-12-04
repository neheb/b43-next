// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom B43 wireless driver
 *
 * The LCN40-PHY (BCM43142, radio 2065), from the stock driver's bus
 * traffic.
 */

#include <linux/bitfield.h>
#include "b43.h"
#include "main.h"
#include "phy_lcn_common.h"
#include "phy_lcn40.h"
#include "radio_2065.h"
#include "tables_phy_lcn_common.h"
#include "tables_phy_lcn40.h"
#include "calstat.h"
#include "ppr.h"

/* The entries of the calibration statistics, see b43_phy_lcn40_cal_entries[] */
enum {
	LCN40_CAL_RCCAL_TIMEOUT,
	LCN40_CAL_RCCAL_CODE,
	LCN40_CAL_RCCAL_STAT,
	LCN40_CAL_TEMP_SENSE,
	LCN40_CAL_IDLE_TSSI,
	LCN40_CAL_TXIQLO,
	LCN40_CAL_PAPD_GAIN,
	LCN40_CAL_PAPD_VALID,
	LCN40_CAL_PAPD_LAST,
	LCN40_CAL_PAPD_IDX,
	LCN40_CAL_PAPD,
	LCN40_CAL_PAPD_REGS,
	LCN40_CAL_TXPWR,
};

/*
 * The board's values come from a rev 9 or 10 SPROM: its rates' powers, its
 * CCK offset, its PA and RSSI parameters. Read wrong, bcma leaves the SPROM
 * zeroed, and the PHY would run on none of them. Under pmap's changes of
 * the SROM b43 follows wl only with the HP 2230's aa2g, tssipos2g, chains
 * and byte 1 of swctrlmap_2g's last word, and a maxp2ga0 below 0x80.
 */
static int b43_phy_lcn40_op_allocate(struct b43_wldev *dev)
{
	const struct ssbn_sprom *sprom = dev->dev->bus_sprom;
	u8 rev = sprom->revision;

	if (rev != 9 && rev != 10) {
		b43err(dev->wl, "LCN40-PHY: SPROM revision %u, not 9 or 10: "
		       "not starting without the board's values\n", rev);
		return -ENODEV;
	}
	if ((sprom->swctrlmap_2g[4] >> 8 & 0xff) != 2)
		b43warn(dev->wl, "LCN40-PHY: swctrlmap_2g's last word is %#x: "
			"b43's antenna switch table follows only a byte 1 of 2\n",
			sprom->swctrlmap_2g[4]);
	if (sprom->ant_available_bg != 3 || sprom->fem.ghz2.tssipos ||
	    sprom->txchain != 1 || sprom->rxchain > 1 ||
	    sprom->core_pwr_info[0].maxpwr_2g >= 0x80)
		b43warn(dev->wl, "LCN40-PHY: aa2g %u, tssipos2g %u, txchain %u, "
			"rxchain %u, maxp2ga0 %#x: b43 follows wl only with 3, "
			"0, 1, 0 or 1, below 0x80\n", sprom->ant_available_bg,
			sprom->fem.ghz2.tssipos, sprom->txchain, sprom->rxchain,
			sprom->core_pwr_info[0].maxpwr_2g);
	dev->phy.lcn40 = devm_kzalloc(dev->dev->dev, sizeof(*dev->phy.lcn40),
				      GFP_KERNEL);
	return dev->phy.lcn40 ? 0 : -ENOMEM;
}

static void b43_phy_lcn40_op_prepare_structs(struct b43_wldev *dev)
{
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;

	memset(lcn40, 0, sizeof(*lcn40));
	lcn40->tssi_idx = B43_LCN_TX_PWR_CTRL_START_IDX;
}

/*
 * wl's read and write back of a register no bit of which changes on the
 * HP 2230: which bits it means is not known
 */
void b43_phy_lcn40_rewrite(struct b43_wldev *dev, u16 reg)
{
	b43_phy_set(dev, reg, 0);
}

/* The field @mask of a radio register set to @val */
static void b43_radio_2065_mod(struct b43_wldev *dev, u16 reg, u16 mask,
			       u16 val)
{
	b43_radio_maskset(dev, reg, (u16)~mask, val & mask);
}

static void b43_phy_lcn40_set_tx_gain_override(struct b43_wldev *dev,
					       bool enable)
{
	b43_phy_maskset(dev, B43_PHY_LCN_RF_OVR2, ~0x80, enable << 7);
	b43_phy_maskset(dev, B43_PHY_LCN_AFE_CTL_OVR, ~0x40, enable << 6);
	b43_phy_maskset(dev, B43_PHY_LCN40_RF_OVR6, ~0x1000, enable << 12);
}

struct lcn40_tx_gains {
	u8 gm, pga, pad, dac;
};

static void b43_phy_lcn40_get_tx_gain(struct b43_wldev *dev,
				      struct lcn40_tx_gains *gains)
{
	u16 rfgain0, rfgain1;

	gains->dac = (b43_phy_read(dev, B43_PHY_LCN_AFE_DAC_CTL) & 0x380) >> 7;
	rfgain0 = b43_phy_read(dev, B43_PHY_LCN_TX_GAIN_OVR_VAL0);
	rfgain1 = b43_phy_read(dev, B43_PHY_LCN_TX_GAIN_OVR_VAL1);
	gains->gm = rfgain0 & 0xff;
	gains->pga = rfgain0 >> 8;
	gains->pad = rfgain1 & 0xff;
}

/* As the LCN-PHY's, less 0x4fc and 0x4fd */
static void b43_phy_lcn40_set_tx_gain(struct b43_wldev *dev,
				      const struct lcn40_tx_gains *gains)
{
	u16 pa = b43_phy_read(dev, B43_PHY_LCN_TX_GAIN_OVR_VAL1) & 0xff00;
	u16 dac_ctrl;

	b43_phy_maskset(dev, B43_PHY_LCN_TX_GAIN_OVR_VAL0, 0,
			gains->gm | gains->pga << 8);
	b43_phy_maskset(dev, B43_PHY_LCN_TX_GAIN_OVR_VAL1, 0, gains->pad | pa);
	dac_ctrl = (b43_phy_read(dev, B43_PHY_LCN_AFE_DAC_CTL) & 0xc7f) |
		   gains->dac << 7;
	b43_phy_maskset(dev, B43_PHY_LCN_AFE_DAC_CTL, ~0xfff, dac_ctrl);
	b43_phy_lcn40_set_tx_gain_override(dev, true);
}

static u8 b43_phy_lcn40_get_pa_gain(struct b43_wldev *dev)
{
	return (b43_phy_read(dev, B43_PHY_LCN_TX_GAIN_OVR_VAL1) & 0x7f00) >> 8;
}

static void b43_phy_lcn40_set_pa_gain(struct b43_wldev *dev, u8 gain)
{
	b43_phy_maskset(dev, B43_PHY_LCN_TX_GAIN_OVR_VAL1, ~0x7f00, gain << 8);
}

static u8 b43_phy_lcn40_get_bbmult(struct b43_wldev *dev)
{
	return b43_lcntab_read(dev, B43_LCNTAB16(0x0, 0x57)) >> 8;
}

static void b43_phy_lcn40_set_bbmult(struct b43_wldev *dev, u8 m0)
{
	b43_lcntab_write(dev, B43_LCNTAB16(0x0, 0x57), m0 << 8);
}

/* As the LCN-PHY's, with the rates' 20 offsets and wl's 0x44b around each */
static void b43_phy_lcn40_clear_tx_power_offsets(struct b43_wldev *dev)
{
	u16 save;

	save = b43_lcn40tab_txpwr_lock(dev);
	b43_lcntab_fill(dev, B43_LCNTAB32(0x7, B43_LCN_TX_PWR_CTRL_RATE_OFFSET),
			B43_LCN_TX_PWR_RATES, 0);
	b43_lcn40tab_txpwr_unlock(dev, save);

	save = b43_lcn40tab_txpwr_lock(dev);
	b43_lcntab_fill(dev, B43_LCNTAB32(0x7, B43_LCN_TX_PWR_CTRL_MAC_OFFSET),
			B43_LCN_TX_PWR_MACS, 0);
	b43_lcn40tab_txpwr_unlock(dev, save);
}

/*
 * The rates' offsets, then the MACs' ones, which wl sets on the BCM43142: 0
 * for the first, -12 for the others; then the target
 */
static void b43_phy_lcn40_write_tx_pwr_target(struct b43_wldev *dev)
{
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	u32 offsets[B43_LCN_TX_PWR_RATES], mac[B43_LCN_TX_PWR_MACS];
	u16 save;
	int i;

	for (i = 0; i < B43_LCN_TX_PWR_RATES; i++)
		offsets[i] = (s32)lcn40->tx_pwr_offset[i];
	for (i = 0; i < ARRAY_SIZE(mac); i++)
		mac[i] = i ? (u32)-12 : 0;

	save = b43_lcn40tab_txpwr_lock(dev);
	b43_lcntab_write_bulk(dev, B43_LCNTAB32(0x7,
					B43_LCN_TX_PWR_CTRL_RATE_OFFSET),
			      B43_LCN_TX_PWR_RATES, offsets);
	b43_lcn40tab_txpwr_unlock(dev, save);
	save = b43_lcn40tab_txpwr_lock(dev);
	b43_lcntab_write_bulk(dev, B43_LCNTAB32(0x7,
					B43_LCN_TX_PWR_CTRL_MAC_OFFSET),
			      ARRAY_SIZE(mac), mac);
	b43_lcn40tab_txpwr_unlock(dev, save);
	b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_TARGET, ~0xff,
			lcn40->tx_pwr_target);
}

static u16 b43_phy_lcn40_get_tx_pwr_ctrl(struct b43_wldev *dev)
{
	return b43_phy_read(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD) &
	       B43_LCN_TX_PWR_CTRL_MASK;
}

/*
 * As the LCN-PHY's, 0x4d0's bit 2 and 0x478's bit 0 with the hardware control
 * as 0x6da's bit 6, and 0x46e set on entering it and cleared on leaving it.
 * To the hardware control, wl leaves npt as it is and sets its mode in one
 * write, with no target, 0x4a9 or 0x525.
 */
static void b43_phy_lcn40_set_tx_pwr_ctrl(struct b43_wldev *dev, u16 mode)
{
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	u16 old = b43_phy_lcn40_get_tx_pwr_ctrl(dev);
	bool hw = mode == B43_LCN_TX_PWR_CTRL_HW;

	b43_phy_maskset(dev, B43_PHY_LCN_CALIB_CLK_EN, ~0x40, hw ? 0x40 : 0);
	b43_phy_maskset(dev, 0x6a3, ~0x10, hw ? 0 : 0x10);
	b43_phy_maskset(dev, 0x4d0, ~0x4, hw ? 0x4 : 0);
	b43_phy_maskset(dev, 0x478, ~0x3, hw ? 0x1 : 0);
	if (old == mode)
		return;

	if (old == B43_LCN_TX_PWR_CTRL_HW) {
		b43_phy_lcn40_clear_tx_power_offsets(dev);
		b43_phy_write(dev, 0x46e, 0);
	}
	if (hw) {
		if (lcn40->tx_pwr_target)
			b43_phy_lcn40_write_tx_pwr_target(dev);
		b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD, ~0x1ff,
				lcn40->tssi_idx);
		b43_phy_mask(dev, B43_PHY_LCN_TX_PWR_CTRL_NNUM, ~0x1c00);
		b43_phy_write(dev, 0x46e, 0x1);
		lcn40->tssi_tx_cnt = b43_shm_read16(dev, B43_SHM_SHARED,
						    B43_SHM_SH_TXALLFRM);
		b43_phy_lcn40_set_tx_gain_override(dev, false);
	} else {
		b43_phy_lcn40_set_tx_gain_override(dev, true);
	}
	b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD,
			(u16)~B43_LCN_TX_PWR_CTRL_MASK, mode);
}

/* As the LCN-PHY's */
static u8 b43_phy_lcn40_get_current_tx_pwr_idx(struct b43_wldev *dev)
{
	if (b43_phy_lcn40_get_tx_pwr_ctrl(dev) != B43_LCN_TX_PWR_CTRL_HW)
		return dev->phy.lcn40->tx_pwr_curr_idx;
	return (b43_phy_read(dev, B43_PHY_LCN_TX_PWR_CTRL_CUR_IDX) & 0x1ff) / 2;
}

static void b43_phy_lcn40_set_tx_iqcc(struct b43_wldev *dev, u16 a, u16 b)
{
	u16 iqcc[2] = { a, b };

	b43_lcntab_write_bulk(dev, B43_LCNTAB16(0x0, 0x50), 2, iqcc);
}

static void b43_phy_lcn40_set_tx_locc(struct b43_wldev *dev, u16 didq)
{
	b43_lcntab_write(dev, B43_LCNTAB16(0x0, 0x55), didq);
}

/*
 * The gains of an index of the TX power table and, once the TX I/Q-LO
 * calibration has filled the table, its coefficients: wl writes them on no
 * load before it
 */
static void b43_phy_lcn40_load_tx_pwr_index(struct b43_wldev *dev, u8 index)
{
	u32 iq = b43_lcntab_read(dev, B43_LCNTAB32(0x7, 0x140 + index));
	u32 gain = b43_lcntab_read(dev, B43_LCNTAB32(0x7, 0xc0 + index));
	struct lcn40_tx_gains gains = {
		.gm = gain & 0xff,
		.pga = (gain >> 8) & 0xff,
		.pad = (gain >> 16) & 0xff,
		.dac = (iq >> 28) & 0x7,
	};

	b43_phy_lcn40_set_tx_gain(dev, &gains);
	b43_phy_lcn40_set_pa_gain(dev, (gain >> 24) & 0x7f);
	b43_phy_lcn40_set_bbmult(dev, (iq >> 20) & 0xff);
	b43_phy_lcn40_set_tx_gain_override(dev, true);
	if (dev->phy.lcn40->tx_iqlo_done) {
		b43_phy_lcn40_set_tx_iqcc(dev, (iq >> 10) & 0x3ff, iq & 0x3ff);
		b43_phy_lcn40_set_tx_locc(dev, b43_lcntab_read(dev,
				B43_LCNTAB32(0x7, 0x1c0 + index)));
	}

	b43_phy_maskset(dev, 0x6a6, ~0x1fff,
		8 * b43_lcntab_read(dev, B43_LCNTAB32(0x7, 0x240 + index)));
}

static void b43_phy_lcn40_set_tx_pwr_by_index(struct b43_wldev *dev, u8 index)
{
	dev->phy.lcn40->tx_pwr_curr_idx = index;
	b43_phy_lcn40_set_tx_pwr_ctrl(dev, B43_LCN_TX_PWR_CTRL_OFF);
	b43_phy_lcn40_load_tx_pwr_index(dev, index);
	b43_phy_mask(dev, B43_PHY_LCN40_RF_OVR_VAL6, ~0x2000);
}

/*
 * As the LCN-PHY's, with 0x4a5's 9-bit delay. Both captures give the floor:
 * 1600 at 20 MHz, 1688 at 40.
 */
static u16 b43_phy_lcn40_rfseq_tbl_adc_pwrup(struct b43_wldev *dev)
{
	u16 n1, n2, n3, n4, n5, n6, n;

	n1 = b43_phy_read(dev, B43_PHY_LCN_TX_PWR_CTRL_NNUM) & 0x1ff;
	n2 = 1 << (b43_phy_read(dev, B43_PHY_LCN_TX_PWR_CTRL_NNUM) >> 12 & 0x7);
	n3 = b43_phy_read(dev, 0x40d) & 0xff;
	n4 = 1 << ((b43_phy_read(dev, 0x40d) >> 8) & 0x7);
	n5 = b43_phy_read(dev, 0x4a2) & 0xff;
	n6 = 1 << ((b43_phy_read(dev, 0x4a2) >> 8) & 0x7);
	n = 2 * (n1 + n2 + n3 + n4 + 2 * (n5 + n6)) + 80;

	return max_t(u16, n, b43_is_40mhz(dev) ? 1688 : 1600);
}

/*
 * As the LCN-PHY's, the SROM's RSSI parameters without vmid's 2 << 8, 0x40b
 * and 0x40c the HP 2230's
 */
static void b43_phy_lcn40_pwrctrl_rssiparams(struct b43_wldev *dev)
{
	struct ssbn_sprom *sprom = dev->dev->bus_sprom;
	u16 rssi = sprom->rssisav2g << 12 | sprom->rssismc2g << 4 |
		   sprom->rssismf2g;

	b43_phy_mask(dev, 0x4d8, ~0x1);
	b43_phy_mask(dev, 0x4d8, ~0x2);
	b43_phy_mask(dev, 0x4d7, ~0x8);
	b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_RF_CTL2, ~0x73ff, rssi);
	b43_phy_maskset(dev, 0x4dc, ~0x73ff, rssi);
	b43_phy_maskset(dev, 0x40a, ~0x73ff, rssi);
	b43_phy_maskset(dev, 0x40b, ~0x73ff, 2 << 12 | 9 << 4 | 5);
	b43_phy_maskset(dev, 0x40c, ~0x73ff, 1 << 12 | 10 << 4 | 13);
	b43_radio_set(dev, 0x0c8, 0x100);
	b43_radio_mask(dev, 0x047, ~0xf00);
}

/*
 * As the LCN-PHY's where wl's order is the same, with its own values (0x4a5's
 * delay 300 and bits 12-14 2, 0x40d's and 0x4a2's 0 << 8, 0x4d7's 1 << 8,
 * 0x4d0's bits 6-14 cleared) and the 2065's registers in place of the 2064's
 */
static void b43_phy_lcn40_tssi_setup(struct b43_wldev *dev)
{
	bool bw40 = b43_is_40mhz(dev);
	u32 ramp[128];
	int i;

	for (i = 0; i < ARRAY_SIZE(ramp); i++)
		ramp[i] = i;
	b43_lcntab_write_bulk(dev, B43_LCNTAB32(0x7, 0), ARRAY_SIZE(ramp), ramp);
	b43_lcntab_write_bulk(dev, B43_LCNTAB32(0x7, 0x2c0), ARRAY_SIZE(ramp),
			      ramp);

	b43_phy_mask(dev, 0x4d9, ~0x4);
	b43_phy_set(dev, 0x4d9, 0x8);
	b43_radio_mask(dev, 0x01c, ~0x4);
	b43_radio_mask(dev, 0x01c, ~0x10);
	b43_phy_mask(dev, 0x637, (u16)~0xc000);
	b43_phy_mask(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD, ~0x4000);
	b43_phy_set(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD, 0x8000);
	b43_phy_mask(dev, 0x4d0, ~0x20);
	b43_phy_mask(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD, ~0x1ff);
	b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_NNUM, ~0x1ff,
			bw40 ? 500 : 300);
	b43_phy_set(dev, B43_PHY_LCN_TX_PWR_CTRL_NNUM, bw40 ? 0x4000 : 0x2000);
	b43_phy_mask(dev, B43_PHY_LCN_TX_PWR_CTRL_NNUM, ~0x1000);
	b43_phy_maskset(dev, 0x40d, ~0xff, 64);
	b43_phy_maskset(dev, 0x40d, ~0x7000, 0x4000);
	b43_phy_maskset(dev, 0x4a2, ~0xff, 64);
	b43_phy_maskset(dev, 0x4a2, ~0x7000, 0x4000);
	b43_phy_maskset(dev, 0x4a8, ~0xff, 0x1);
	b43_phy_mask(dev, 0x4d0, (u16)~(0x1ff << 6));
	b43_phy_mask(dev, 0x50c, ~0x1f);
	b43_phy_set(dev, B43_PHY_LCN_TX_PWR_CTRL_IDLE_TSSI, 0x8000);
	b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_IDLE_TSSI, ~0x1ff, 0xff);
	b43_phy_maskset(dev, 0x49a, ~0x1ff, 0xff);
	b43_phy_set(dev, 0x4d7, 0x8);
	b43_phy_maskset(dev, 0x4d7, ~0x7000, 2 << 12);
	b43_phy_lcn40_clear_tx_power_offsets(dev);

	b43_lcntab_write(dev, B43_LCNTAB16(0x8, 6),
			 b43_phy_lcn40_rfseq_tbl_adc_pwrup(dev));
	b43_phy_set(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD, 0x1000);
	b43_radio_set(dev, 0x01f, 0x1);
	b43_radio_set(dev, 0x0cd, 0x2);
	b43_radio_mask(dev, 0x020, ~0x1);
	udelay(20);
	b43_radio_mask(dev, 0x0ce, ~0x800);
	b43_radio_set(dev, 0x01c, 0x1);
	b43_radio_set(dev, 0x0c3, 0x2);
	b43_phy_set(dev, 0x4d7, 0x4);
	b43_phy_maskset(dev, 0x4d7, ~0xf00, 1 << 8);
	b43_radio_set(dev, 0x018, 0x1);
	b43_radio_set(dev, 0x024, 0x1);
	b43_radio_set(dev, 0x0c2, 0x8000);
	b43_radio_set(dev, 0x042, 0xc0);
	b43_radio_set(dev, 0x0c8, 0xc0);
	b43_radio_set(dev, 0x010, 0x1);
	b43_radio_set(dev, 0x00f, 0x1);
	b43_phy_lcn40_pwrctrl_rssiparams(dev);
}

/* wl's setup of the registers its TSSI and temperature senses save */
static void b43_phy_lcn40_sense_setup(struct b43_wldev *dev)
{
	b43_phy_set(dev, 0x4de, 0x200);
	b43_phy_mask(dev, 0x4de, ~0xf0);
	b43_phy_set(dev, 0x410, 0x4000);
	b43_phy_set(dev, 0x4de, 0x4000);
	b43_phy_set(dev, 0x4e6, 0x1);
	b43_phy_set(dev, 0x4e5, 0x1);
	udelay(10);
	b43_phy_mask(dev, 0x4e5, ~0x1);
	b43_phy_mask(dev, 0x4de, ~0x4000);
}

/*
 * 0x410's bit 7 as the LCN-PHY's deaf mode, with 0xa00 and 0x440's bit 0 as
 * around the tune; wl pulses the latter on entering
 */
static void b43_phy_lcn40_deaf_mode(struct b43_wldev *dev, bool deaf)
{
	if (deaf) {
		b43_phy_write(dev, 0xa00, 0);
		b43_phy_mask(dev, 0x440, ~0x1);
		b43_phy_set(dev, 0x440, 0x1);
		b43_phy_mask(dev, 0x440, ~0x1);
		b43_phy_set(dev, 0x410, 0x80);
	} else {
		b43_phy_write(dev, 0xa00, 0xff);
		b43_phy_set(dev, 0x440, 0x1);
		b43_phy_mask(dev, 0x410, ~0x80);
	}
}

/*
 * The dummy frame of the idle TSSI estimate. Around b43_dummy_transmission()
 * wl also holds the Bluetooth coexistence (0x6b4-0x6b8 and 0x6f0), which is
 * not done here.
 */
static void b43_phy_lcn40_dummy_tx(struct b43_wldev *dev)
{
	b43_phy_lcn40_sense_setup(dev);
	b43_dummy_transmission(dev, true, false);
}

/* The field of 0x4d0 wl sets to the SROM's CCK power offset less 56 */
static void b43_phy_lcn40_set_cck_pwr_offset(struct b43_wldev *dev)
{
	const struct ssbn_sprom *sprom = dev->dev->bus_sprom;

	b43_phy_maskset(dev, 0x4d0, (u16)~(0x1ff << 6),
			((sprom->cckpwroffset - 56) & 0x1ff) << 6);
}

/*
 * As the LCN-PHY's: the TSSI of a frame sent at index 127 with no baseband
 * gain. The field of 0x4d0 the LCN-PHY's TSSI setup sets to 0x1f8 (-8), wl
 * sets to the SROM's CCK power offset less 56 here.
 */
static void b43_phy_lcn40_idle_tssi_est(struct b43_wldev *dev)
{
	static const u16 save_regs[] = { 0x410, 0x4de, 0x4e6, 0x4e5 };
	u16 save_ctrl = b43_phy_lcn40_get_tx_pwr_ctrl(dev);
	u8 save_idx = b43_phy_lcn40_get_current_tx_pwr_idx(dev);
	u16 save[ARRAY_SIZE(save_regs)];
	struct lcn40_tx_gains old_gains;
	bool old_override;
	u16 r0c6, r0c7, tssi;
	u8 save_bbmult;
	int i;

	b43_cal_begin(dev, B43_CAL_IDLE_TSSI);
	r0c6 = b43_radio_read(dev, 0x0c6);
	r0c7 = b43_radio_read(dev, 0x0c7);
	for (i = 0; i < ARRAY_SIZE(save_regs); i++)
		save[i] = b43_phy_read(dev, save_regs[i]);
	b43_phy_read_log(dev, 0x4ab);

	b43_phy_lcn40_set_tx_pwr_ctrl(dev, B43_LCN_TX_PWR_CTRL_OFF);
	old_override = b43_phy_read(dev, B43_PHY_LCN_AFE_CTL_OVR) & 0x40;
	b43_phy_lcn40_get_tx_gain(dev, &old_gains);
	b43_phy_lcn40_set_tx_gain_override(dev, true);
	b43_phy_lcn40_set_tx_pwr_by_index(dev, 127);
	b43_phy_set(dev, 0x4d7, 0x1);
	b43_phy_set(dev, 0x4d7, 0x40);
	b43_phy_lcn40_tssi_setup(dev);

	save_bbmult = b43_phy_lcn40_get_bbmult(dev);
	b43_phy_lcn40_set_bbmult(dev, 0);
	b43_phy_lcn40_dummy_tx(dev);
	b43_phy_read_log(dev, 0x4ab);

	tssi = b43_phy_read(dev, 0x63e) & 0x1ff;
	b43_cal_report(dev, LCN40_CAL_IDLE_TSSI, sign_extend32(tssi, 8));
	b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_IDLE_TSSI, ~0x1ff, tssi);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR0, ~0x1000);

	b43_phy_lcn40_set_bbmult(dev, save_bbmult);
	b43_phy_lcn40_set_tx_gain_override(dev, old_override);
	b43_phy_lcn40_set_tx_gain(dev, &old_gains);
	b43_phy_lcn40_set_tx_pwr_by_index(dev, save_idx);
	b43_phy_lcn40_set_tx_pwr_ctrl(dev, save_ctrl);

	b43_radio_2065_mod(dev, 0x0c6, 0x1, r0c6);
	b43_radio_2065_mod(dev, 0x0c7, 0x1000, r0c7);
	b43_phy_lcn40_set_cck_pwr_offset(dev);
	for (i = 0; i < ARRAY_SIZE(save_regs); i++)
		b43_phy_write(dev, save_regs[i], save[i]);
}

/* As the LCN-PHY's, without its floor at the power of TSSI 125 */
static void b43_phy_lcn40_load_tssi_pwr(struct b43_wldev *dev)
{
	struct ssbn_sprom *sprom = dev->dev->bus_sprom;
	s32 b0 = (s16)sprom->pa0b0, b1 = (s16)sprom->pa0b1;
	s32 a1 = (s16)sprom->pa0b2;
	u32 pwr[128];
	u16 save;
	int tssi;

	for (tssi = 0; tssi < ARRAY_SIZE(pwr); tssi++)
		pwr[tssi] = b43_lcn_tssi2dbm(tssi, a1, b0, b1);

	save = b43_lcn40tab_txpwr_lock(dev);
	b43_lcntab_write_bulk(dev, B43_LCNTAB32(0x7, 0), ARRAY_SIZE(pwr), pwr);
	b43_lcn40tab_txpwr_unlock(dev, save);
}

/* As the LCN-PHY's, the TX power offsets cleared before the idle TSSI */
static void b43_phy_lcn40_tx_pwr_ctl_init(struct b43_wldev *dev)
{
	b43_phy_lcn40_clear_tx_power_offsets(dev);
	b43_phy_lcn40_idle_tssi_est(dev);
	b43_phy_lcn40_load_tssi_pwr(dev);
	b43_phy_mask(dev, 0x4d0, ~0x1);
	b43_phy_mask(dev, 0x4d3, ~0xff);
	b43_phy_mask(dev, 0x4d3, (u16)~0xff00);
	b43_phy_mask(dev, 0x4d0, ~0x10);
	b43_phy_mask(dev, 0x4d0, ~0x4);
	b43_phy_mask(dev, 0x410, ~0x80);
	b43_phy_write(dev, 0x4a8, 10);
	b43_phy_lcn40_set_cck_pwr_offset(dev);
	b43_phy_mask(dev, 0x50c, ~0x1ff);
	b43_phy_mask(dev, B43_PHY_LCN_TX_PWR_CTRL_TARGET, ~0xff);
	b43_phy_lcn40_set_tx_pwr_ctrl(dev, B43_LCN_TX_PWR_CTRL_HW);
}

/* 0xa57's two RX gains as wl sets them up, before the watchdog's adjustment */
#define B43_LCN40_A57_LO	0x61
#define B43_LCN40_A57_HI	0x63

/* Radio 0x083, whose bit 4 is clear at 40 MHz */
static void b43_radio_2065_write_083(struct b43_wldev *dev)
{
	b43_radio_write(dev, 0x083, b43_is_40mhz(dev) ? 0x740 : 0x750);
}

/*
 * The RF overrides cleared, the TX gains of index 40, then the RX gains. wl
 * reads 0x550, 0xa53 and 0xa52 and uses none of them.
 */
static void b43_phy_lcn40_baseband_init(struct b43_wldev *dev)
{
	static const u16 rf_overrides[] = {
		B43_PHY_LCN_AFE_CTL_OVR, B43_PHY_LCN40_AFE_CTL_OVR1,
		B43_PHY_LCN_RF_OVR0, B43_PHY_LCN_RF_OVR2, B43_PHY_LCN_RF_OVR3,
		B43_PHY_LCN_RF_OVR4, B43_PHY_LCN40_RF_OVR5,
		B43_PHY_LCN40_RF_OVR6, B43_PHY_LCN_RF_OVR1,
	};
	int i;

	b43_phy_write(dev, 0x44a, 0x47);
	b43_phy_mask(dev, 0x440, ~0x1);
	b43_phy_set(dev, 0x44b, 0x8);
	for (i = 0; i < ARRAY_SIZE(rf_overrides); i++)
		b43_phy_write(dev, rf_overrides[i], 0);
	b43_phy_maskset(dev, 0x534, ~0x1e, 0x12);
	b43_phy_set(dev, 0x4e4, 0x600);
	b43_radio_set(dev, 0x0ca, 0x8);
	b43_radio_2065_write_083(dev);
	b43_radio_write(dev, 0x084, 0x1b61);
	b43_radio_write(dev, 0x085, 0x0604);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR_VAL0, 0x400);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR0, 0x100);
	/* A fixed wait, wl's 1 ms */
	usleep_range(1000, 2000);
	b43_phy_write(dev, 0x44a, 0);
	b43_phy_set(dev, 0x440, 0x1);
	b43_phy_mask(dev, 0x44b, ~0x8);

	b43_phy_set(dev, 0x6d1, 0x80);
	b43_phy_set(dev, 0x448, 0x8000);
	b43_phy_maskset(dev, 0x448, ~0x300, 0x100);
	b43_phy_lcn40_set_tx_pwr_by_index(dev, 40);

	b43_phy_maskset(dev, 0x472, 0xff00, 0x46);
	b43_phy_read_log(dev, 0x550);
	b43_phy_read_log(dev, 0xa53);
	b43_phy_read_log(dev, 0xa52);
	b43_phy_maskset(dev, 0x472, 0xff00, 0x46);
	b43_phy_maskset(dev, 0x432, 0xff00, 0xaf);
	b43_phy_maskset(dev, 0xa57, 0xff00, B43_LCN40_A57_LO);
	b43_phy_maskset(dev, 0xa57, 0xff, B43_LCN40_A57_HI << 8);
}

/* The RC calibration's codes, by pass */
struct b43_radio_2065_rccal {
	u16 code[3];
};

/*
 * The RC calibration: three passes of the engine, as the 2057's and the
 * 2069's. After each, wl reads the status once more, then the code, the
 * status or both. After the first it writes 0x40 with the first pass's code
 * less 4, whatever 0x40 was; of what it reads before the first pass and
 * after that write it uses nothing.
 */
static bool b43_radio_2065_rccal(struct b43_wldev *dev,
				 struct b43_radio_2065_rccal *res)
{
	bool ok = true;
	u16 stat;
	int i;

	b43_cal_begin(dev, B43_CAL_RCCAL);
	memset(res, 0, sizeof(*res));

	b43_radio_read_log(dev, 0x040);
	b43_radio_set(dev, R2065_RCCAL_CFG, R2065_RCCAL_CFG_INIT);
	b43_radio_read_log(dev, R2065_RCCAL_CODE);
	b43_radio_mask(dev, R2065_RCCAL_KICK, ~R2065_RCCAL_KICK_GO);
	b43_radio_mask(dev, R2065_RCCAL_CFG, ~R2065_RCCAL_CFG_START);
	b43_radio_set(dev, R2065_RCCAL_CFG, R2065_RCCAL_CFG_START);
	b43_radio_set(dev, 0x00a, 0x40);
	b43_radio_set(dev, 0x0c8, 0x1);
	b43_radio_set(dev, 0x07b, 0x4000);
	b43_radio_maskset(dev, R2065_RCCAL_SEED, 0, 0xc6);

	for (i = 0; i < ARRAY_SIZE(r2065_rccal_passes); i++) {
		const struct r2065_rccal_pass *p = &r2065_rccal_passes[i];

		b43_radio_2065_mod(dev, R2065_RCCAL_CFG,
				   R2065_RCCAL_CFG_MODE | R2065_RCCAL_CFG_START,
				   FIELD_PREP(R2065_RCCAL_CFG_MODE, p->mode) |
				   R2065_RCCAL_CFG_START);
		/* The first pass's seed is the one written above */
		if (i)
			b43_radio_maskset(dev, R2065_RCCAL_SEED, 0, 0xc6);
		b43_radio_2065_mod(dev, R2065_RCCAL_KICK,
				   R2065_RCCAL_KICK_NLOOP | R2065_RCCAL_KICK_GO,
				   FIELD_PREP(R2065_RCCAL_KICK_NLOOP, p->nloop) |
				   R2065_RCCAL_KICK_GO);

		if (!b43_radio_wait_value(dev, R2065_RCCAL_STAT,
					  R2065_RCCAL_STAT_DONE,
					  R2065_RCCAL_STAT_DONE, 10, 5000)) {
			b43err(dev->wl, "radio 2065: RC calibration pass %d timed out\n",
			       i);
			b43_cal_report(dev, LCN40_CAL_RCCAL_TIMEOUT, i);
			ok = false;
		}
		b43_radio_read_log(dev, R2065_RCCAL_STAT);
		if (p->code) {
			res->code[i] = b43_radio_read(dev, R2065_RCCAL_CODE);
			b43_cal_report(dev, LCN40_CAL_RCCAL_CODE, i,
				       res->code[i]);
		}
		if (!i) {
			b43_radio_maskset(dev, 0x040, 0,
					  (((res->code[0] >> 8) & 0x1f) - 4) & 0x1f);
			b43_radio_read_log(dev, R2065_RCCAL_CODE);
		}
		if (p->stat) {
			stat = b43_radio_read(dev, R2065_RCCAL_STAT);
			b43_cal_report(dev, LCN40_CAL_RCCAL_STAT, i, stat);
		}

		b43_radio_mask(dev, R2065_RCCAL_KICK, ~R2065_RCCAL_KICK_GO);
		b43_radio_mask(dev, R2065_RCCAL_CFG, ~R2065_RCCAL_CFG_START);
	}

	b43_radio_mask(dev, 0x07b, ~0x4000);
	return ok;
}

/*
 * The filters' RC codes, three 5-bit fields in 0x933-0x936 and two in 0x937
 * as the LCN-PHY's default (brcmsmac's wlc_lcnphy_rc_cal()), but measured:
 * the first pass's code in bits 8-12 of the code register, the second's in
 * bits 0-4, unscaled as the N-PHY's from the 2057. The LPF's 0x53c and 0x53d
 * are linear in the second code, as wl writes them for codes 8 to 29.
 */
static void b43_phy_lcn40_set_rc_filters(struct b43_wldev *dev,
					 const struct b43_radio_2065_rccal *rccal)
{
	u16 c0 = (rccal->code[0] >> 8) & 0x1f;
	u16 c1 = rccal->code[1] & 0x1f;

	b43_phy_write(dev, 0x933, c0 << 10 | c0 << 5 | c0);
	b43_phy_write(dev, 0x934, c0 << 10 | c0 << 5 | c0);
	b43_phy_write(dev, 0x935, c1 << 10 | c0 << 5 | c0);
	b43_phy_write(dev, 0x936, c1 << 10 | c1 << 5 | c1);
	b43_phy_write(dev, 0x937, c0 << 5 | c0);
	b43_phy_write(dev, 0x53c, (515 * c1 + 7714) >> 2);
	b43_phy_write(dev, 0x53d, (515 * c1 + 11061) >> 1);
}

static void b43_radio_2065_init(struct b43_wldev *dev)
{
	struct b43_radio_2065_rccal rccal;

	r2065_upload_inittabs(dev);

	b43_radio_maskset(dev, 0x03f, ~0x6, 0x4);
	b43_radio_set(dev, 0x00c, 0x1102);
	b43_lcntab_write(dev, B43_LCNTAB16(0x00, 0x55), 0);
	b43_radio_mask(dev, 0x00a, (u16)~0x8000);
	b43_radio_mask(dev, 0x0c9, (u16)~0x8000);
	b43_radio_set(dev, 0x0c3, 0x40);
	b43_radio_set(dev, 0x002, 0x10);

	b43_radio_2065_rccal(dev, &rccal);
	b43_phy_lcn40_set_rc_filters(dev, &rccal);
}

/**************************************************
 * Channel switch.
 **************************************************/

/* wl's pulse of 0x44a around each tune, with 0xa00 and 0x440's bit 0 off */
static void b43_phy_lcn40_tune_pulse(struct b43_wldev *dev)
{
	b43_phy_write(dev, 0xa00, 0);
	b43_phy_mask(dev, 0x440, ~0x1);
	b43_phy_set(dev, 0x44a, 0x47);
	b43_phy_write(dev, 0x44a, 0);
	b43_phy_write(dev, 0xa00, 0xff);
	b43_phy_set(dev, 0x440, 0x1);
}

/*
 * The dividers of the 2065's tune, as functions of the frequency in MHz that
 * give all the 14 channels' values of the capture: the PLL's f * 3 / 320 in
 * Q20, 0x093's (3 * f - 7170) / 4, each first rounded then truncated, and
 * f * 6 / 5 in Q16 (0x085 integer, 0x084 fraction)
 */
static void b43_radio_2065_write_pll(struct b43_wldev *dev, u16 freq,
				     bool round)
{
	u64 pll = ((u64)freq * 3 << 20) + (round ? 160 : 0);
	u32 r093 = 3 * freq - 7170 + (round ? 2 : 0);
	u64 div = (u64)freq * 6 << 16;

	do_div(pll, 320);
	do_div(div, 5);
	if (round)
		b43_radio_2065_mod(dev, 0x093, 0x7ff0, 0x7000 | (r093 / 4) << 4);
	else
		b43_radio_2065_mod(dev, 0x093, 0x3f0, (r093 / 4) << 4);
	if (round) {
		b43_radio_write(dev, R2065_PLL_HI, pll >> 16);
		b43_radio_write(dev, R2065_PLL_LO, pll & 0xffff);
	} else {
		b43_radio_write(dev, R2065_PLL_LO, pll & 0xffff);
		b43_radio_write(dev, R2065_PLL_HI, pll >> 16);
	}
	b43_radio_2065_mod(dev, 0x090, 0xe0, round ? 0x60 : 0x80);
	b43_radio_write(dev, 0x084, div & 0xffff);
	b43_radio_write(dev, 0x085, div >> 16);
}

/* The 2065's tune: the dividers rounded, the VCO calibration, then truncated */
static void b43_radio_2065_tune(struct b43_wldev *dev, u16 freq,
				const struct r2065_chantab_e *ci)
{
	b43_radio_mask(dev, 0x07e, ~0x1);
	b43_radio_2065_mod(dev, 0x095, 0xff, 0x5);
	b43_radio_2065_mod(dev, 0x096, 0x1f00, 0x700);
	b43_radio_2065_mod(dev, 0x096, 0xff, 0x09);
	b43_radio_2065_write_pll(dev, freq, true);
	b43_radio_2065_mod(dev, 0x08c, 0x3f, 0xe);
	b43_radio_2065_mod(dev, 0x08c, 0xb00, 0x100);
	b43_radio_2065_mod(dev, 0x08b, 0x3f, 0x5);
	b43_radio_set(dev, 0x08a, 0x1f);
	b43_radio_set(dev, 0x08a, 0xa00);
	b43_radio_set(dev, 0x089, 0x1f);
	b43_radio_set(dev, 0x089, 0xa00);
	b43_radio_2065_mod(dev, 0x088, 0x1f, ci->r088[0]);
	b43_radio_2065_mod(dev, 0x088, 0x20, ci->r088[0]);
	b43_radio_2065_mod(dev, 0x087, 0x1f0, 0x30);
	b43_radio_mask(dev, 0x087, ~0x200);
	b43_radio_mask(dev, 0x090, ~0x10);
	b43_radio_set(dev, 0x093, 0x1);
	b43_radio_set(dev, 0x0cb, 0x8210);
	b43_radio_mask(dev, 0x082, ~0x40);
	b43_radio_mask(dev, 0x090, ~0x3);
	udelay(20);
	b43_radio_set(dev, 0x082, 0x40);
	udelay(20);
	b43_radio_set(dev, 0x090, 0x1);
	udelay(20);
	b43_radio_set(dev, 0x090, 0x2);
	udelay(100);
	b43_radio_set(dev, 0x0c4, 0x400);
	b43_radio_set(dev, 0x09d, 0x100);
	b43_radio_2065_mod(dev, 0x028, 0xf7f, ci->r028);
	b43_radio_2065_mod(dev, 0x05a, 0x700, ci->r05a << 8);
	b43_radio_2065_mod(dev, 0x061, 0x7, ci->r061);
	b43_radio_2065_mod(dev, 0x06b, 0x7, ci->r06b[0]);
	b43_radio_2065_mod(dev, 0x08c, 0x813, 0x811);
	b43_radio_set(dev, 0x08b, 0x8);
	b43_radio_2065_mod(dev, 0x08a, 0x7ffe, 0x1f1e);
	b43_radio_2065_mod(dev, 0x089, 0x7ffe, 0x1f1e);
	b43_radio_2065_mod(dev, 0x088, 0x3f, ci->r088[1]);
	b43_radio_2065_mod(dev, 0x087, 0x1f0, ci->r087 << 4);
	b43_radio_2065_mod(dev, 0x06b, 0x7, ci->r06b[1]);
	b43_radio_2065_mod(dev, 0x09d, 0x7fe, 0x1c6);
	b43_radio_2065_mod(dev, 0x095, 0xe, 0x4);
	b43_radio_2065_mod(dev, 0x096, 0xffff, 0x0709);
	b43_radio_2065_write_pll(dev, freq, false);
	b43_radio_set(dev, 0x077, 0x202);
	b43_radio_set(dev, 0x061, b43_is_40mhz(dev) ? 0x7 : 0x5);
}

/*
 * What wl sets after the tune, before the TX filters. At 40 MHz radio 0x077
 * and 0x05a take a field each, 0x60a and words 5 and 7 of table 0x8 are not
 * written.
 */
static void b43_phy_lcn40_chan_setup(struct b43_wldev *dev,
				     const struct r2065_chantab_e *ci)
{
	bool bw40 = b43_is_40mhz(dev);

	b43_radio_2065_write_083(dev);
	b43_phy_write(dev, 0x960, ci->p960);
	b43_phy_write(dev, 0x962, 0);
	b43_phy_write(dev, 0x963, ci->p963);
	b43_phy_set(dev, 0x470, 0x8);
	b43_phy_maskset(dev, 0x62a, ~0xff, 0x96);
	b43_phy_maskset(dev, 0x800, ~0x4d, 0x44);
	b43_radio_set(dev, 0x061, 0xff0);
	b43_radio_mask(dev, 0x063, ~0x70);
	b43_radio_set(dev, 0x06a, 0x7ff);
	b43_radio_mask(dev, 0x06c, ~0x7070);
	b43_radio_mask(dev, 0x063, ~0x5);
	b43_radio_set(dev, 0x06c, 0xa0a);
	b43_radio_maskset(dev, 0x077, ~0x303, bw40 ? 0x101 : 0);
	b43_radio_2065_mod(dev, 0x05a, 0x4000, bw40 ? 0x4000 : 0);
	b43_phy_maskset(dev, 0x62a, ~0xff, 0x45);
	b43_phy_maskset(dev, 0x800, ~0x4d, 0x9);
	b43_lcntab_write(dev, B43_LCNTAB16(0x8, 1), 0xbc);
	if (bw40) {
		b43_radio_set(dev, 0x0a7, 0x1000);
		b43_phy_maskset(dev, 0x4eb, ~0x3f, 0x24);
		b43_phy_maskset(dev, 0x4f2, ~0x700, 0x400);
		return;
	}
	b43_phy_maskset(dev, 0x4eb, ~0x3f, 0x1b);
	b43_phy_maskset(dev, 0x4f2, ~0x700, 0x300);
	b43_phy_maskset(dev, 0x60a, ~0x1e, 0x8);
	b43_lcntab_write(dev, B43_LCNTAB16(0x8, 5), 0x4);
	b43_lcntab_write(dev, B43_LCNTAB16(0x8, 7), 0x10);
	b43_radio_2065_mod(dev, 0x0a7, 0x1000, 0);
}

/* The registers of the LCN-PHY's CCK filter, of the OFDM one, and a third */
static const u16 b43_lcn40_tx_filter_regs[3][16] = {
	{ 0x910, 0x91e, 0x91f, 0x924, 0x925, 0x926, 0x920, 0x921,
	  0x927, 0x928, 0x929, 0x922, 0x923, 0x930, 0x931, 0x932 },
	{ 0x90f, 0x900, 0x901, 0x906, 0x907, 0x908, 0x902, 0x903,
	  0x909, 0x90a, 0x90b, 0x904, 0x905, 0x90c, 0x90d, 0x90e },
	{ 0x811, 0x807, 0x789, 0x794, 0x795, 0x796, 0x790, 0x791,
	  0x797, 0x798, 0x799, 0x792, 0x793, 0x808, 0x809, 0x810 },
};

static void b43_phy_lcn40_load_tx_filter(struct b43_wldev *dev,
					 const u16 *regs, const u16 *coeffs)
{
	int i;

	for (i = 0; i < 16; i++)
		b43_phy_write(dev, regs[i], coeffs[i]);
	b43_lcn_latch_tx_iir_filter(dev);
}

/* The coefficients of filter @i of b43_lcn40_tx_filter_regs on channel @ch */
static const u16 *b43_phy_lcn40_tx_filter(struct b43_wldev *dev, int i,
					  int ch)
{
	if (b43_is_40mhz(dev))
		return b43_lcn40tab_tx_filter_40mhz[i];
	if (!i)
		return b43_lcn40tab_tx_filter_cck[ch == 14];
	return b43_lcn40tab_tx_filter_ofdm[i - 1];
}

/* The LCN-PHY's channel tweaks' place: 0x448 is 2 << 8 on every channel */
static void b43_phy_lcn40_set_channel_tweaks(struct b43_wldev *dev, u16 freq,
					     const struct r2065_chantab_e *ci)
{
	b43_phy_maskset(dev, 0x448, ~0x300, 0x200);
	b43_radio_mask(dev, 0x0ce, ~0x4);
	b43_radio_mask(dev, 0x0c9, ~0x1);
	b43_radio_2065_mod(dev, 0x058, 0x3700, 0x2300);
	b43_radio_set(dev, 0x002, 0x2);
	b43_phy_maskset(dev, 0x6f2, ~0x7ff, ci->p6f2);
	b43_phy_maskset(dev, 0x6f1, ~0x7ff,
			DIV_ROUND_CLOSEST((freq - 2400) * 256, 15));
	b43_phy_mask(dev, 0x5ed, ~0x300);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR4, 0x20);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR_VAL4, ~0x20);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR4, 0x10);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR_VAL4, 0x10);
	b43_phy_set(dev, 0xa22, 0xff00);
	b43_phy_set(dev, 0x436, 0x4000);
	b43_phy_maskset(dev, 0x5e4, ~0x7, 0x3);
	b43_phy_set(dev, 0x50a, 0x1);
	b43_phy_maskset(dev, 0x444, ~0xc00, 0x400);
	b43_phy_set(dev, 0x50e, 0x1);
	b43_phy_set(dev, 0x436, 0x1400);
	b43_phy_set(dev, 0xa8d, 0x2);
	b43_phy_maskset(dev, 0xa8d, ~0x60, 0x40);
	b43_phy_maskset(dev, 0xa8d, ~0xe00, 0x800);
	b43_phy_maskset(dev, 0xa21, ~0x300, 0x200);
	b43_phy_set(dev, 0xa32, 0x1);
	b43_phy_set(dev, B43_PHY_LCN40_RF_OVR5, 0x8);
	b43_phy_maskset(dev, B43_PHY_LCN40_RF_OVR_VAL5, ~0xa0, 0x20);
	b43_phy_maskset(dev, 0x4eb, ~0x80, b43_is_40mhz(dev) ? 0x80 : 0);
	b43_phy_maskset(dev, 0x570, ~0x3000, b43_is_40mhz(dev) ? 0 : 0x2000);
	b43_phy_set(dev, 0x571, 0x8);
	b43_radio_set(dev, 0x0ab, 0x2000);
}

/*
 * wl's sequence on the RF overrides 0x576 and 0x577 and the radio's 0x7b,
 * 0xab, 0xac and 0xc3 after each tune, with its waits: what it sets up is not
 * known
 */
static void b43_phy_lcn40_chan_rf_setup(struct b43_wldev *dev)
{
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, 0xc00);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0xc0);
	udelay(100);
	b43_phy_mask(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, ~0xc00);
	if (b43_is_40mhz(dev)) {
		b43_radio_set(dev, 0x0ac, 0x400);
		b43_radio_write(dev, 0x0ad, 0);
	} else {
		b43_radio_2065_mod(dev, 0x0ac, 0x400, 0);
		b43_radio_write(dev, 0x0ad, 0x2);
	}
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, 0x1f);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0x37);
	b43_radio_set(dev, 0x07b, 0x4000);
	b43_radio_set(dev, 0x0ab, 0x1000);
	b43_radio_set(dev, 0x0ac, 0x5f);
	b43_radio_set(dev, 0x0c3, 0x2400);
	udelay(300);
	b43_radio_mask(dev, 0x0ac, ~0x5f);
	b43_radio_mask(dev, 0x0c3, ~0x2400);
	b43_radio_mask(dev, 0x07b, ~0x4000);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0x80);
	udelay(100);
	b43_phy_mask(dev, B43_PHY_LCN40_AFE_CTL_OVR1, ~0x80);
	b43_phy_mask(dev, B43_PHY_LCN40_AFE_CTL_OVR1, ~0x41);
	b43_phy_set(dev, 0x440, 0x1);
	b43_radio_set(dev, 0x0c8, 0x10);
	b43_radio_mask(dev, 0x042, ~0x200);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0x100);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, 0x1000);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR2, ~0x800);
}

/*
 * As the LCN-PHY's vbat and temperature sense, with no frame: the four
 * values the PHY senses with 0x4d0's bit 5 set, which wl reads 10 us after.
 * wl restores 0x4a4's bit 12 and 0x50c's bits 0-8 from its reads at the
 * start, and of 0x4de bits 4-7 from its second read and bit 9 from its
 * first.
 */
static void b43_phy_lcn40_temp_sense(struct b43_wldev *dev)
{
	static const u16 save_rf[] = { 0x018, 0x024, 0x042, 0x0c2, 0x0c8 };
	static const u16 save_phy[] = { 0x410, 0x4de, 0x4e6, 0x4e5 };
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	u16 rf[ARRAY_SIZE(save_rf)], phy[ARRAY_SIZE(save_phy)];
	u16 r577, rd8, r0f, r576, r6da, r10, r440, r4a4, r50c, r4de[2];
	int i;

	b43_cal_begin(dev, B43_CAL_TEMP);
	for (i = 0; i < ARRAY_SIZE(save_rf); i++)
		rf[i] = b43_radio_read(dev, save_rf[i]);
	r577 = b43_phy_read(dev, B43_PHY_LCN40_AFE_CTL_OVR1);
	rd8 = b43_radio_read(dev, 0x0d8);
	r0f = b43_radio_read(dev, 0x00f);
	r576 = b43_phy_read(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1);
	r6da = b43_phy_read(dev, B43_PHY_LCN_CALIB_CLK_EN);
	r4a4 = b43_phy_read(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD);
	r50c = b43_phy_read(dev, 0x50c);
	for (i = 0; i < ARRAY_SIZE(save_phy); i++)
		phy[i] = b43_phy_read(dev, save_phy[i]);
	r10 = b43_radio_read(dev, 0x010);
	r4de[0] = b43_phy_read(dev, 0x4de);
	r4de[1] = b43_phy_read(dev, 0x4de);
	r440 = b43_phy_read(dev, 0x440);

	b43_phy_maskset(dev, 0x40d, ~0x3ff, 0x040);
	b43_phy_maskset(dev, 0x40d, ~0x7000, 0x4000);
	b43_phy_maskset(dev, 0x4a2, ~0x3ff, 0x040);
	b43_phy_maskset(dev, 0x4a2, ~0x7000, 0x4000);
	b43_phy_mask(dev, 0x50c, ~0x1ff);
	b43_phy_set(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD, 0x1000);
	b43_phy_maskset(dev, 0x40b, ~0x1fe, 0x094);
	b43_phy_maskset(dev, 0x40b, ~0x7000, 0x2000);
	b43_phy_maskset(dev, 0x40c, ~0x3fe, 0x0ac);
	b43_phy_maskset(dev, 0x40c, ~0x7000, 0x1000);
	b43_phy_set(dev, B43_PHY_LCN_CALIB_CLK_EN, 0x40);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, 0x2000);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0x200);
	b43_radio_2065_mod(dev, 0x018, 0x30, 0x10);
	b43_radio_set(dev, 0x0d8, 0x4);
	b43_radio_set(dev, 0x00f, 0x1);
	b43_radio_set(dev, 0x0d8, 0x2);
	b43_radio_set(dev, 0x010, 0x1);
	b43_radio_set(dev, 0x0d8, 0x1);
	b43_radio_set(dev, 0x018, 0x1);
	b43_radio_set(dev, 0x024, 0x1);
	b43_radio_set(dev, 0x0c2, 0x8000);
	b43_radio_set(dev, 0x042, 0xc0);
	b43_radio_set(dev, 0x0c8, 0x40);
	b43_radio_set(dev, 0x042, 0x2000);
	b43_radio_set(dev, 0x0c8, 0x8);
	b43_radio_2065_mod(dev, 0x042, 0xc000, 0x4000);
	b43_radio_set(dev, 0x0c8, 0x20);
	b43_radio_set(dev, 0x042, 0xc00);
	b43_radio_set(dev, 0x0c8, 0x4);
	b43_phy_lcn40_sense_setup(dev);
	udelay(10);
	b43_phy_set(dev, 0x4d0, 0x20);
	udelay(10);

	for (i = 0; i < ARRAY_SIZE(lcn40->sense); i++)
		lcn40->sense[i] = b43_phy_read(dev, B43_LCN40_SENSE(i));
	b43_cal_report(dev, LCN40_CAL_TEMP_SENSE, lcn40->sense[0],
		       lcn40->sense[1], lcn40->sense[2], lcn40->sense[3]);

	for (i = 0; i < ARRAY_SIZE(save_rf); i++)
		b43_radio_write(dev, save_rf[i], rf[i]);
	b43_phy_write(dev, B43_PHY_LCN40_AFE_CTL_OVR1, r577);
	b43_radio_write(dev, 0x0d8, rd8);
	b43_radio_write(dev, 0x00f, r0f);
	b43_radio_write(dev, 0x010, r10);
	b43_phy_write(dev, 0x440, r440);
	b43_phy_maskset(dev, 0x4de, ~0xf0, r4de[1] & 0xf0);
	b43_phy_maskset(dev, 0x4de, ~0x200, r4de[0] & 0x200);
	b43_phy_write(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, r576);
	b43_phy_write(dev, B43_PHY_LCN_CALIB_CLK_EN, r6da);
	b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD, ~0x1000,
			r4a4 & 0x1000);
	b43_phy_maskset(dev, 0x50c, ~0x1ff, r50c & 0x1ff);
	for (i = 0; i < ARRAY_SIZE(save_phy); i++)
		b43_phy_write(dev, save_phy[i], phy[i]);

	/* wl reads the frame count again after every sense */
	lcn40->tssi_tx_cnt = b43_shm_read16(dev, B43_SHM_SHARED,
					    B43_SHM_SH_TXALLFRM);
}

/* The radio tunes to the center of the channel, at 40 MHz too */
static int b43_phy_lcn40_set_channel(struct b43_wldev *dev)
{
	const struct r2065_chantab_e *ci;
	u16 freq = dev->phy.chandef->center_freq1;
	int ch, i;

	ci = r2065_get_chantab_e(dev, freq);
	if (!ci)
		return -EINVAL;
	ch = ci->channel;

	b43_phy_maskset(dev, 0x657, ~0x7ff, b43_lcntab_sfo_cfg[ch - 1][0]);
	b43_phy_maskset(dev, 0x658, ~0x7ff, b43_lcntab_sfo_cfg[ch - 1][1]);
	b43_phy_lcn40_tune_pulse(dev);
	b43_radio_2065_tune(dev, freq, ci);
	b43_phy_lcn40_tune_pulse(dev);
	b43_phy_lcn40_chan_setup(dev, ci);

	for (i = 0; i < ARRAY_SIZE(b43_lcn40_tx_filter_regs); i++)
		b43_phy_lcn40_load_tx_filter(dev, b43_lcn40_tx_filter_regs[i],
					     b43_phy_lcn40_tx_filter(dev, i, ch));

	b43_phy_lcn40_set_channel_tweaks(dev, freq, ci);
	b43_phy_lcn40_chan_rf_setup(dev);
	b43_phy_lcn40_temp_sense(dev);
	return 0;
}

/**************************************************
 * Calibrations.
 **************************************************/

/*
 * The LCN-PHY's tone of the I/Q calibration, with wl's setup of the sense
 * registers and 0x49c's bit 0 around it. At 40 MHz the samples are at
 * 80 MHz: wl loads table 0x15 with every fifth of them and, with 0x63f's
 * bit 5 and their count in 0x642's high byte, table 0x1b with them all.
 */
static void b43_phy_lcn40_start_tx_tone(struct b43_wldev *dev, s32 freq,
					u16 max)
{
	bool bw40 = b43_is_40mhz(dev);
	u32 samples[64], play[64];
	u16 n;
	int i;

	b43_phy_lcn40_sense_setup(dev);
	b43_phy_set(dev, 0x49c, 0x1);
	b43_phy_lcn40_deaf_mode(dev, true);
	n = b43_lcn_tone_samples(freq, max, bw40 ? 80 : 40, samples);
	for (i = 0; i < n; i++)
		play[i] = samples[bw40 ? 5 * i % n : i];
	b43_phy_mask(dev, 0x6d6, ~0x3);
	b43_phy_set(dev, B43_PHY_LCN_CALIB_CLK_EN, 0x8);
	b43_lcntab_write_bulk(dev, B43_LCNTAB32(0x15, 0), n, play);

	b43_phy_set(dev, B43_PHY_LCN_CALIB_CLK_EN, 0x8080);
	b43_phy_maskset(dev, 0x642, ~0x7f, n - 1);
	b43_phy_maskset(dev, 0x640, 0, 0xffff);
	b43_phy_maskset(dev, 0x641, 0, 0);
	b43_phy_set(dev, B43_PHY_LCN_IQLO_CAL_G_CTL, 0x8000);
	/* The play's status, which wl reads at once */
	for (i = 0; i < 100 && !(b43_phy_read(dev, 0x644) & 0x2); i++)
		udelay(10);

	if (bw40) {
		b43_phy_set(dev, 0x63f, 0x20);
		b43_phy_maskset(dev, 0x642, ~0x7f00, (n - 1) << 8);
		b43_lcntab_write_bulk(dev, B43_LCNTAB32(0x1b, 0), n, samples);
	}
}

/* As the LCN-PHY's; the play outside the I/Q calibration is not in the capture */
static void b43_phy_lcn40_stop_tx_tone(struct b43_wldev *dev)
{
	int i;

	B43_WARN_ON(b43_phy_read(dev, 0x644) & 0x1);
	if (b43_phy_read(dev, 0x644) & 0x2)
		b43_phy_mask(dev, B43_PHY_LCN_IQLO_CAL_G_CTL, (u16)~0x8000);
	for (i = 0; i < 100 && (b43_phy_read(dev, 0x644) & 0x2); i++)
		udelay(10);
	b43_phy_write(dev, 0x6d6, 0x1);
	b43_phy_mask(dev, B43_PHY_LCN_CALIB_CLK_EN, ~0x8);
	b43_phy_mask(dev, B43_PHY_LCN_CALIB_CLK_EN, ~0x80);
	b43_phy_lcn40_deaf_mode(dev, false);
	b43_phy_mask(dev, 0x49c, ~0x1);
	if (b43_is_40mhz(dev))
		b43_phy_mask(dev, 0x63f, ~0x20);
}

/* The radio registers the TX I/Q-LO calibration's loopback saves */
static const u16 b43_lcn40_iqlo_loopback_regs[] = {
	0x0cd, 0x01f, 0x01c, 0x018, 0x0c2, 0x024, 0x042, 0x0c8, 0x072, 0x0c9,
	0x0ce, 0x025, 0x047, 0x01e, 0x020, 0x0d8, 0x0a7, 0x10f, 0x0c4, 0x078,
	0x026, 0x104, 0x0c5, 0x02d, 0x10e,
};

/*
 * The LCN-PHY's loopback, on the 2065 and the RF overrides 0x576 and 0x577,
 * the radio's fields as wl's 2 GHz one without txalpfbyp; wl reads 0x4fb in
 * it, @save_4fb, for the gain it restores after
 */
static u16 b43_phy_lcn40_tx_iqlo_loopback(struct b43_wldev *dev, u16 *save,
					  u16 *save_4fb)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(b43_lcn40_iqlo_loopback_regs); i++)
		save[i] = b43_radio_read(dev, b43_lcn40_iqlo_loopback_regs[i]);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR_VAL0, 0x4000);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR0, 0x1000);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR_VAL0, ~0x2000);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR0, 0x800);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, 0x4000);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0x400);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, 0x1f);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0x1);
	*save_4fb = b43_phy_read(dev, B43_PHY_LCN_TX_GAIN_OVR_VAL1);
	b43_phy_set(dev, 0x44b, 0x4);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, 0x2000);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0x200);
	b43_phy_set(dev, B43_PHY_LCN_CALIB_CLK_EN, 0x8000);
	b43_phy_set(dev, B43_PHY_LCN_CALIB_CLK_EN, 0x80);

	b43_radio_set(dev, 0x0c2, 0x8000);
	b43_radio_set(dev, 0x01f, 0x4);
	b43_radio_set(dev, 0x01c, 0x2);
	b43_radio_set(dev, 0x018, 0x1);
	b43_radio_set(dev, 0x0d8, 0x1);
	b43_radio_set(dev, 0x024, 0x1);
	b43_radio_mask(dev, 0x072, ~0x1);
	b43_radio_set(dev, 0x0c9, 0x400);
	b43_radio_mask(dev, 0x018, ~0x70);
	b43_radio_set(dev, 0x0cd, 0x8000);
	b43_radio_2065_mod(dev, 0x042, 0xfec0, 0x6cc0);
	b43_radio_set(dev, 0x0c8, 0xfc);
	b43_radio_2065_mod(dev, 0x01c, 0xf4, 0x84);
	b43_radio_2065_mod(dev, 0x01f, 0x7, 0x5);
	b43_radio_set(dev, 0x0ce, 0x8000);
	b43_radio_set(dev, 0x0cd, 0x1);
	b43_radio_set(dev, 0x0c2, 0x6000);
	b43_radio_2065_mod(dev, 0x025, 0x3ff, 0xa3);
	b43_radio_2065_mod(dev, 0x024, 0x700, 0x200);
	b43_radio_set(dev, 0x0c8, 0x100);
	b43_radio_2065_mod(dev, 0x047, 0xf00, 0x500);
	b43_radio_2065_mod(dev, 0x01e, 0x3fff, 0x1558);

	return b43_phy_read(dev, 0x4d7);
}

static void b43_phy_lcn40_tx_iqlo_loopback_cleanup(struct b43_wldev *dev,
						   const u16 *save)
{
	int i;

	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR0, ~0x1000);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR0, ~0x800);
	b43_phy_mask(dev, B43_PHY_LCN40_AFE_CTL_OVR1, ~0x400);
	b43_phy_mask(dev, B43_PHY_LCN40_AFE_CTL_OVR1, ~0x1);
	b43_phy_mask(dev, B43_PHY_LCN40_AFE_CTL_OVR1, ~0x200);
	for (i = 0; i < ARRAY_SIZE(b43_lcn40_iqlo_loopback_regs); i++)
		b43_radio_write(dev, b43_lcn40_iqlo_loopback_regs[i], save[i]);
}

static void b43_phy_lcn40_clear_radio_loft(struct b43_wldev *dev)
{
	int i;

	for (i = 0; i < 4; i++)
		b43_radio_write(dev, 0x05c + i, 0x88);
}

/*
 * As the LCN-PHY's, with brcmsmac's six commands and wl's saves: 0x44b,
 * the sense registers and 0x6f0, and 0x4a4 written back whole. What it sets
 * 0x59a-0x59d to is not known to come from anything.
 */
static void b43_phy_lcn40_tx_iqlo_cal(struct b43_wldev *dev)
{
	static const u16 cmds[] = {
		0x8434, 0x8334, 0x8084, 0x8267, 0x8056, 0x8234,
	};
	static const u16 cmd_nums[] = {
		0x7a97, 0x7a97, 0x7a97, 0x7a87, 0x7a87, 0x7b97,
	};
	static const u16 save_regs[] = { 0x410, 0x4de, 0x4e6, 0x4e5 };
	u16 save_rf[ARRAY_SIZE(b43_lcn40_iqlo_loopback_regs)];
	u16 save[ARRAY_SIZE(save_regs)], coeffs[11] = { 0 };
	u16 save_rxfe, save_calib, save_44b, save_6f0, save_4a4, save_4db;
	u16 save_4d7, save_4fb, old_ctrl;
	struct lcn40_tx_gains old_gains, cur_gains;
	bool old_override;
	int i;

	save_rxfe = b43_phy_read(dev, B43_PHY_LCN_RXFE_CLK_EN);
	save_calib = b43_phy_read(dev, B43_PHY_LCN_CALIB_CLK_EN);
	save_44b = b43_phy_read(dev, 0x44b);
	for (i = 0; i < ARRAY_SIZE(save_regs); i++)
		save[i] = b43_phy_read(dev, save_regs[i]);
	save_6f0 = b43_phy_read(dev, 0x6f0);
	b43_phy_set(dev, B43_PHY_LCN_CALIB_CLK_EN, 0x40);

	b43_phy_lcn40_clear_radio_loft(dev);
	/* wl's 0x0a0a at 69, whose origin is not known */
	coeffs[5] = 0x0a0a;
	b43_lcntab_write_bulk(dev, B43_LCNTAB16(0x0, 64), 11, coeffs);
	coeffs[5] = 0;
	b43_phy_write(dev, B43_PHY_LCN_CALIB_CLK_EN, 0xffff);
	b43_phy_set(dev, 0x503, 0x8);
	old_ctrl = b43_phy_lcn40_get_tx_pwr_ctrl(dev);
	save_4a4 = b43_phy_read(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD);
	b43_phy_set(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD, 0x1000);
	b43_phy_lcn40_set_tx_pwr_ctrl(dev, B43_LCN_TX_PWR_CTRL_OFF);
	save_4db = b43_phy_read(dev, B43_PHY_LCN_TX_PWR_CTRL_RF_CTL2);
	b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_RF_CTL2, ~0x3ff, 0x2a6);
	b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_RF_CTL2, ~0x7000, 2 << 12);
	b43_phy_maskset(dev, 0x59a, ~0xf1, 0xd1);
	b43_phy_maskset(dev, 0x59b, ~0xd5, 0x54);
	b43_phy_maskset(dev, 0x59c, ~0xd7, 0x55);
	b43_phy_maskset(dev, 0x59c, ~0x3400, 0x1400);
	b43_phy_maskset(dev, 0x59d, ~0x1400, 0x1000);
	b43_phy_maskset(dev, 0x59d, ~0xd3, 0x53);
	b43_phy_write(dev, 0x6f0, 0x7);
	save_4d7 = b43_phy_lcn40_tx_iqlo_loopback(dev, save_rf, &save_4fb);

	old_override = b43_phy_read(dev, B43_PHY_LCN_AFE_CTL_OVR) & 0x40;
	if (old_override)
		b43_phy_lcn40_get_tx_gain(dev, &old_gains);
	b43_phy_lcn40_get_tx_gain(dev, &cur_gains);
	b43_phy_lcn40_set_tx_gain(dev, &cur_gains);
	b43_phy_write(dev, B43_PHY_LCN_IQLO_CAL_G_CTL, 0xaa9);
	b43_phy_write(dev, 0x93d, 0xc0);
	b43_lcntab_write_bulk(dev, B43_LCNTAB16(0x0, 0),
			      ARRAY_SIZE(b43_lcntab_iqcal_loft_ladder),
			      b43_lcntab_iqcal_loft_ladder);
	b43_lcntab_write_bulk(dev, B43_LCNTAB16(0x0, 32),
			      ARRAY_SIZE(b43_lcntab_iqcal_ir_ladder),
			      b43_lcntab_iqcal_ir_ladder);
	b43_phy_lcn40_start_tx_tone(dev, 2500, 88);
	b43_phy_write(dev, B43_PHY_LCN_CALIB_CLK_EN, 0xffff);

	for (i = 0; i < ARRAY_SIZE(cmds); i++) {
		b43_phy_set(dev, 0x6d6, 0x4);
		b43_phy_write(dev, B43_PHY_LCN_IQLO_CAL_NUM, cmd_nums[i]);
		b43_phy_write(dev, B43_PHY_LCN_IQLO_CAL_CMD, cmds[i]);
		if (!b43_lcn_iqcal_wait(dev)) {
			b43err(dev->wl, "TX I/Q-LO calibration timed out\n");
			goto cleanup;
		}
		b43_lcntab_read_bulk(dev, B43_LCNTAB16(0x0, 96), 11, coeffs);
		b43_lcntab_write_bulk(dev, B43_LCNTAB16(0x0, 64), 11, coeffs);
		b43_lcntab_read_log(dev, B43_LCNTAB16(0x0, 96), 11);
	}
	b43_lcntab_read_bulk(dev, B43_LCNTAB16(0x0, 96), 11, coeffs);
	b43_lcntab_write_bulk(dev, B43_LCNTAB16(0x0, 80), 4, coeffs);
	b43_lcntab_write_bulk(dev, B43_LCNTAB16(0x0, 85), 2, &coeffs[5]);

cleanup:
	b43_phy_lcn40_stop_tx_tone(dev);
	b43_phy_lcn40_tx_iqlo_loopback_cleanup(dev, save_rf);
	b43_phy_maskset(dev, B43_PHY_LCN_TX_GAIN_OVR_VAL1, 0xff,
			save_4fb & 0xff00);
	b43_phy_write(dev, 0x4d7, save_4d7);
	b43_phy_write(dev, B43_PHY_LCN_TX_PWR_CTRL_RF_CTL2, save_4db);
	b43_phy_write(dev, B43_PHY_LCN_IQLO_CAL_G_CTL, 0);
	if (old_override)
		b43_phy_lcn40_set_tx_gain(dev, &old_gains);
	b43_phy_write(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD, save_4a4);
	b43_phy_lcn40_set_tx_pwr_ctrl(dev, old_ctrl);
	b43_phy_write(dev, B43_PHY_LCN_CALIB_CLK_EN, save_calib);
	b43_phy_write(dev, B43_PHY_LCN_RXFE_CLK_EN, save_rxfe);
	b43_phy_write(dev, 0x44b, save_44b);
	for (i = 0; i < ARRAY_SIZE(save_regs); i++)
		b43_phy_write(dev, save_regs[i], save[i]);
	b43_phy_write(dev, 0x6f0, save_6f0);
}

/* As the LCN-PHY's; whether wl calibrates again on a large LO is not seen */
static void b43_phy_lcn40_get_radio_loft(struct b43_wldev *dev, u16 *raw)
{
	int i;

	for (i = 0; i < 4; i++) {
		b43_radio_read_log(dev, 0x05c + i);
		raw[i] = b43_radio_read(dev, 0x05c + i);
	}
}

/* The coefficients into the TX power table, each write inside wl's 0x44b */
static void b43_phy_lcn40_load_tx_iqlo(struct b43_wldev *dev, u16 a, u16 b,
				       u16 didq)
{
	u32 val, loft = didq;
	u16 save;
	int i;

	for (i = 0; i < 128; i++) {
		val = b43_lcntab_read(dev, B43_LCNTAB32(0x7, 0x140 + i));
		val = (val & 0xfff00000) | ((u32)(a & 0x3ff) << 10) |
		      (b & 0x3ff);
		save = b43_lcn40tab_txpwr_lock(dev);
		b43_lcntab_write(dev, B43_LCNTAB32(0x7, 0x140 + i), val);
		b43_lcn40tab_txpwr_unlock(dev, save);
		save = b43_lcn40tab_txpwr_lock(dev);
		b43_lcntab_write(dev, B43_LCNTAB32(0x7, 0x1c0 + i), loft);
		b43_lcn40tab_txpwr_unlock(dev, save);
	}
}

/*
 * As the LCN-PHY's, at index 60, once, with the I/Q calibration's OFDM
 * filter and 0x682's bits 0-8 set around it
 */
static void b43_phy_lcn40_txpwrtbl_iqlo_cal(struct b43_wldev *dev)
{
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	u16 save_ctrl = b43_phy_lcn40_get_tx_pwr_ctrl(dev);
	u8 save_idx = lcn40->tx_pwr_curr_idx;
	struct lcn40_tx_gains old_gains;
	u16 save_682, iqcc[2], didq;
	u8 save_pa_gain, save_bbmult;

	b43_cal_begin(dev, B43_CAL_TXIQLO);
	b43_phy_lcn40_get_tx_gain(dev, &old_gains);
	save_pa_gain = b43_phy_lcn40_get_pa_gain(dev);
	save_bbmult = b43_phy_lcn40_get_bbmult(dev);
	b43_phy_lcn40_set_tx_pwr_by_index(dev, 60);
	save_682 = b43_phy_read(dev, 0x682);
	b43_phy_write(dev, 0x682, save_682 | 0x1ff);
	b43_phy_lcn40_load_tx_filter(dev, b43_lcn40_tx_filter_regs[1],
				     b43_lcn40tab_tx_filter_iqcal);

	b43_phy_lcn40_tx_iqlo_cal(dev);
	b43_phy_lcn40_get_radio_loft(dev, lcn40->loft);
	didq = b43_lcntab_read(dev, B43_LCNTAB16(0x0, 85));
	b43_lcntab_read_bulk(dev, B43_LCNTAB16(0x0, 80), 2, iqcc);
	b43_phy_lcn40_load_tx_iqlo(dev, iqcc[0], iqcc[1], didq);
	lcn40->txiqcc[0] = sign_extend32(iqcc[0], 9);
	lcn40->txiqcc[1] = sign_extend32(iqcc[1], 9);
	lcn40->txdidq = didq;
	lcn40->tx_iqlo_done = true;
	b43_cal_report(dev, LCN40_CAL_TXIQLO, lcn40->txiqcc[0],
		       lcn40->txiqcc[1], lcn40->txdidq, lcn40->loft[0],
		       lcn40->loft[1], lcn40->loft[2], lcn40->loft[3]);

	b43_phy_lcn40_set_bbmult(dev, save_bbmult);
	b43_phy_lcn40_set_pa_gain(dev, save_pa_gain);
	b43_phy_lcn40_set_tx_gain(dev, &old_gains);
	if (save_ctrl != B43_LCN_TX_PWR_CTRL_OFF)
		b43_phy_lcn40_set_tx_pwr_ctrl(dev, save_ctrl);
	else
		b43_phy_lcn40_set_tx_pwr_by_index(dev, save_idx);
	b43_phy_write(dev, 0x682, save_682);
	b43_phy_lcn40_load_tx_filter(dev, b43_lcn40_tx_filter_regs[1],
				     b43_phy_lcn40_tx_filter(dev, 1, 0));
}

/* Off, wl clears 0x86d's bit 0, as read into @r86d; back on, restores it */
static void b43_phy_lcn40_papd_comp(struct b43_wldev *dev, bool enable,
				    u16 *r86d)
{
	int i;

	if (!enable) {
		*r86d = b43_phy_read(dev, 0x86d);
		b43_phy_mask(dev, 0x86d, ~0x1);
	}
	b43_phy_maskset(dev, 0x676, ~0x80, enable ? 0x80 : 0);
	b43_phy_maskset(dev, B43_PHY_LCN_CALIB_CLK_EN, ~0x1, enable);
	for (i = 0; i < 3; i++)
		b43_phy_maskset(dev, 0x86c, ~(0x4 << (4 * i)),
				enable ? 0x4 << (4 * i) : 0);
	if (enable)
		b43_phy_maskset(dev, 0x86d, ~0x1, *r86d & 0x1);
}

/* The overrides wl sets three times in a PAPD round, 0x4de's bit 9 pulsed */
static void b43_phy_lcn40_papd_ovr(struct b43_wldev *dev, bool enable)
{
	b43_phy_maskset(dev, B43_PHY_LCN_RF_OVR0, ~0x1, enable);
	b43_phy_maskset(dev, B43_PHY_LCN_RF_OVR2, ~0x1400, enable ? 0x1400 : 0);
	b43_phy_maskset(dev, B43_PHY_LCN_RF_OVR3, ~0x80, enable ? 0x80 : 0);
	b43_phy_maskset(dev, 0x53f, ~0xb, enable ? 0xb : 0);
	b43_phy_maskset(dev, 0x571, ~0x3, enable ? 0x3 : 0);
	b43_phy_maskset(dev, 0x4de, ~0x200, enable ? 0x200 : 0);
}

/* The RX gain the PAPD engine sees, the search's k in 0x53e's bits 9-12 */
static void b43_phy_lcn40_papd_rx_gain(struct b43_wldev *dev, bool trsw,
				       u16 r4b1, u16 r53e, u16 r570)
{
	b43_phy_maskset(dev, B43_PHY_LCN_RF_OVR_VAL0, ~0x1, trsw);
	b43_phy_maskset(dev, B43_PHY_LCN_RF_OVR_VAL2, (u16)~0x9000, r4b1);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR_VAL3, ~0xf00);
	b43_phy_maskset(dev, 0x53e, ~0x1e7f, r53e & 0x1e7f);
	b43_phy_maskset(dev, 0x570, ~0x30, r570);
	b43_phy_mask(dev, 0x4de, ~0xf0);
}

/*
 * One run of the LCN-PHY's PAPD engine, with the LCN40-PHY's setup: the long
 * one for the gain search (@measure) and the final run of the last round,
 * the short one for the final runs of the others
 */
static bool b43_phy_lcn40_papd_run(struct b43_wldev *dev, bool measure,
				   bool full)
{
	int i;

	b43_phy_set(dev, 0x6a3, 0x1);
	b43_phy_mask(dev, 0x6a3, ~0x1);
	b43_phy_mask(dev, 0x6a3, ~0x2);
	for (i = 0; i < 64; i++)
		b43_lcntab_write(dev, B43_LCNTAB32(0x18, i), 0x80000);

	b43_phy_write(dev, 0x67a, 0x3);
	b43_phy_write(dev, 0x673, 0x18ce);
	b43_phy_write(dev, 0x679, 0);
	b43_phy_write(dev, 0x674, 0x500);
	b43_phy_write(dev, 0x675, 0x3f);
	b43_phy_write(dev, 0x670, 0x681);
	b43_phy_write(dev, 0x68c, 0x49);
	b43_phy_write(dev, 0x6c9, 0x1000);
	b43_phy_write(dev, 0x6c8, 0);
	b43_phy_write(dev, 0x689, 0x23);
	b43_phy_write(dev, 0x67f, 0x27);
	b43_phy_write(dev, 0x680, 0xff);
	b43_phy_write(dev, 0x681, 0x13f);
	b43_phy_write(dev, 0x6ce, 0);
	b43_phy_write(dev, 0x6cb, 0);
	b43_phy_write(dev, 0x6cc, measure);
	b43_phy_write(dev, 0x6cd, 0);
	b43_phy_write(dev, 0x69d, 0x7ff);
	b43_phy_write(dev, 0x6a4, 0);
	b43_phy_write(dev, 0x6a5, 0);
	b43_phy_write(dev, 0x6a1, 0x200);
	b43_phy_write(dev, 0x6a2, 0);
	b43_phy_write(dev, 0x67e, full ? 0xdb : 0x19);
	b43_phy_write(dev, 0x687, 0x60);
	b43_phy_write(dev, 0x640, full ? 0x112f : 0x207);
	b43_phy_write(dev, 0x677, 0);
	if (b43_is_40mhz(dev)) {
		b43_lcntab_write_bulk(dev, B43_LCNTAB32(21, 0),
				      ARRAY_SIZE(b43_lcn40tab_papd_samples_40mhz),
				      b43_lcn40tab_papd_samples_40mhz);
		b43_phy_write(dev, 0x642,
			      ARRAY_SIZE(b43_lcn40tab_papd_samples_40mhz) - 1);
		b43_phy_write(dev, 0x67b, 1400);
	} else {
		b43_lcntab_write_bulk(dev, B43_LCNTAB32(21, 0),
				      ARRAY_SIZE(b43_lcntab_papd_samples),
				      b43_lcntab_papd_samples);
		b43_phy_write(dev, 0x642, ARRAY_SIZE(b43_lcntab_papd_samples) - 1);
		b43_phy_write(dev, 0x67b, 1000);
	}
	b43_phy_write(dev, 0x67c, full ? 0x40cd : 0x47cf);
	b43_phy_write(dev, 0x67d, 0);
	b43_phy_lcn40_set_bbmult(dev, 0);
	b43_phy_set(dev, 0x6d3, 0x8000);
	b43_phy_mask(dev, 0x6d3, (u16)~0x8000);
	b43_phy_write(dev, 0x68b, 0);

	b43_phy_write(dev, 0x676, 0xb8a1);
	for (i = 0; i < 1000; i++) {
		if (!(b43_phy_read(dev, 0x676) & 0x1))
			return true;
		udelay(10);
	}
	b43err(dev->wl, "PAPD calibration timed out\n");
	return false;
}

/* The window of the response's power the gain search keeps, end excluded */
#define B43_LCN40_PAPD_PWR_MIN		0x20000
#define B43_LCN40_PAPD_PWR_END		0x40000
#define B43_LCN40_PAPD_GAIN_MAX		9

/*
 * wl's search of the RX gain on the power of the engine's response (0x6ba,
 * 0x6bb): k from 5 toward the window by steps of 3, 2 and 1 within
 * [0, B43_LCN40_PAPD_GAIN_MAX], one long run each, the run after the last
 * step measured but not used
 */
static u8 b43_phy_lcn40_papd_gain_search(struct b43_wldev *dev)
{
	int step, k = 5;
	s32 i, q, pwr;

	for (step = 3; step >= 0; step--) {
		b43_phy_lcn40_papd_rx_gain(dev, false, 0, k << 9, 0);
		if (!b43_phy_lcn40_papd_run(dev, true, true))
			break;
		i = sign_extend32(b43_phy_read(dev, 0x6ba), 11);
		q = sign_extend32(b43_phy_read(dev, 0x6bb), 11);
		b43_cal_report(dev, LCN40_CAL_PAPD_GAIN, k, i, q);
		pwr = i * i + q * q;
		if (pwr < B43_LCN40_PAPD_PWR_MIN)
			k -= step;
		else if (pwr >= B43_LCN40_PAPD_PWR_END)
			k += step;
		else
			break;
		k = clamp(k, 0, B43_LCN40_PAPD_GAIN_MAX);
	}
	return k;
}

/* What a PAPD round saves of the PHY and of the radio, in wl's order */
static const u16 b43_lcn40_papd_phy_regs[] = {
	0x685, 0x4eb, 0x410, 0x4de, 0x4e6, 0x4e5, 0x49c, 0x631, 0x6d6, 0x6da,
	0x577, 0x576, 0x44c, 0x44d, 0x938, 0x939, 0x4b0, 0x4b1, 0x573, 0x572,
	0x575, 0x574,
};

/* 0x072 twice, as wl */
static const u16 b43_lcn40_papd_radio_regs[] = {
	0x0c2, 0x0c4, 0x0c5, 0x0c6, 0x0c7, 0x0c8, 0x0cc, 0x0cd, 0x024, 0x047,
	0x026, 0x042, 0x03e, 0x0b8, 0x03b, 0x072, 0x078, 0x10f, 0x10c, 0x0a0,
	0x09f, 0x038, 0x027, 0x034, 0x021, 0x072,
};

/* The calibration's registers wl reads at a round's end and writes back */
static const u16 b43_lcn40_papd_cal_regs[] = {
	0x671, 0x673, 0x674, 0x675, 0x679, 0x676, 0x6da,
};

/* The 2065's loopback for the PAPD engine */
static void b43_radio_2065_papd_loopback(struct b43_wldev *dev)
{
	b43_radio_set(dev, 0x0cd, 0x10);
	b43_radio_set(dev, 0x021, 0x2);
	b43_radio_set(dev, 0x0cc, 0x8000);
	b43_radio_set(dev, 0x021, 0x1);
	b43_radio_set(dev, 0x021, 0xc0);
	b43_radio_set(dev, 0x021, 0x10);
	b43_radio_write(dev, 0x03b, 0x1);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR2, 0x800);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR_VAL2, ~0x4000);
	b43_radio_set(dev, 0x0c7, 0x1000);
	b43_radio_mask(dev, 0x047, ~0x70);
	b43_radio_set(dev, 0x0c6, 0x1);
	b43_radio_mask(dev, 0x047, ~0x7);
	b43_radio_set(dev, 0x0b8, 0x1);
	b43_radio_set(dev, 0x03e, 0x1);
	b43_radio_set(dev, 0x0cd, 0x200);
	b43_radio_set(dev, 0x03e, 0x4);
	b43_radio_set(dev, 0x0cd, 0x100);
	b43_radio_set(dev, 0x03e, 0x2);
	b43_radio_set(dev, 0x0cd, 0x2000);
	b43_radio_set(dev, 0x034, 0x1);
	b43_radio_set(dev, 0x0cc, 0x800);
	b43_radio_mask(dev, 0x026, ~0x1);
	b43_radio_set(dev, 0x0c4, 0x80);
	b43_radio_set(dev, 0x0c4, 0x2);
	b43_radio_mask(dev, 0x026, ~0x8);
	b43_radio_mask(dev, 0x027, ~0x1);
	b43_radio_set(dev, 0x0c4, 0x8);
	b43_radio_mask(dev, 0x072, ~0x20);
	b43_radio_set(dev, 0x0cd, 0x40);
	b43_radio_set(dev, 0x0c5, 0x8);
	b43_radio_set(dev, 0x09f, 0x1);
	b43_radio_set(dev, 0x0c5, 0x4);
	b43_radio_set(dev, 0x09f, 0x2);
	b43_radio_set(dev, 0x0cc, 0x40);
	b43_radio_set(dev, 0x038, 0x1);
}

/* The 2065's RX side of the loopback, after the RX gain is set */
static void b43_radio_2065_papd_rx(struct b43_wldev *dev)
{
	b43_radio_mask(dev, 0x024, ~0x3000);
	b43_radio_set(dev, 0x024, 0x10);
	b43_radio_set(dev, 0x0c2, 0x8000);
	b43_radio_mask(dev, 0x024, ~0x1);
	b43_radio_set(dev, 0x0c7, 0x10);
	b43_radio_set(dev, 0x042, 0xc);
	b43_radio_set(dev, 0x0c7, 0x8);
	b43_radio_set(dev, 0x042, 0x3);
	b43_radio_set(dev, 0x0c8, 0x80);
	b43_radio_set(dev, 0x042, 0x80);
	b43_radio_set(dev, 0x0c8, 0x40);
	b43_radio_set(dev, 0x042, 0x40);
	b43_radio_set(dev, 0x042, 0xc00);
	b43_radio_set(dev, 0x0c8, 0x4);
	b43_radio_set(dev, 0x0c8, 0x10);
	b43_radio_mask(dev, 0x042, ~0x200);
	b43_radio_2065_mod(dev, 0x042, 0xc000, 0x4000);
	b43_radio_set(dev, 0x0c8, 0x20);
	b43_radio_set(dev, 0x042, 0x1000);
	b43_radio_set(dev, 0x0c8, 0x8);
}

/*
 * One PAPD calibration at @index, as the LCN-PHY's but for wl's gain search
 * before the final run (@full on the last round only, see
 * b43_phy_lcn40_papd_run()) and the table's fill below and above the
 * entries the engine marks valid (0x6b4-0x6b7). Around it wl also holds the
 * Bluetooth coexistence, which is not done here; and it reads the TX gains,
 * which it does not set back.
 */
static void b43_phy_lcn40_papd_round(struct b43_wldev *dev, u8 index,
				     bool full)
{
	u16 save_phy[ARRAY_SIZE(b43_lcn40_papd_phy_regs)];
	u16 save_rf[ARRAY_SIZE(b43_lcn40_papd_radio_regs)];
	u16 save_filter[16], save_911, save_4d7, r4d7, r4eb, r86d, valid[4];
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	bool bw40 = b43_is_40mhz(dev);
	struct lcn40_tx_gains gains;
	u32 v;
	u64 bits;
	u8 save_bbmult, k;
	int i, lo;

	save_bbmult = b43_phy_lcn40_get_bbmult(dev);
	b43_phy_lcn40_papd_comp(dev, false, &r86d);
	save_4d7 = b43_phy_read(dev, 0x4d7);
	r4d7 = b43_phy_read(dev, 0x4d7);
	b43_phy_set(dev, 0x4d7, 0x8);
	b43_phy_maskset(dev, 0x4d7, ~0x7000, 0x2000);
	for (i = 0; i < 16; i++)
		save_filter[i] = b43_phy_read(dev,
					      b43_lcn40_tx_filter_regs[1][i]);
	save_911 = b43_phy_read(dev, 0x911);
	b43_phy_lcn40_load_tx_filter(dev, b43_lcn40_tx_filter_regs[1],
				     b43_lcn40tab_tx_filter_papd);
	for (i = 0; i < ARRAY_SIZE(b43_lcn40_papd_phy_regs); i++)
		save_phy[i] = b43_phy_read(dev, b43_lcn40_papd_phy_regs[i]);
	for (i = 0; i < ARRAY_SIZE(b43_lcn40_papd_radio_regs); i++)
		save_rf[i] = b43_radio_read(dev, b43_lcn40_papd_radio_regs[i]);

	b43_phy_lcn40_papd_ovr(dev, true);
	b43_phy_set(dev, 0x685, 0x2000);
	b43_phy_mask(dev, 0x685, ~0x20);
	r4eb = b43_phy_read(dev, 0x4eb);
	b43_phy_maskset(dev, 0x4eb, ~0x38, (r4eb & 0x7) << 3);
	b43_phy_set(dev, 0x49c, 0x1);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, 0x4000);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0x400);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR_VAL0, ~0x4);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR0, 0x1004);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR_VAL0, 0x2);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR0, 0x2);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR_VAL0, 0x8);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR0, 0x28);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR_VAL4, 0x800);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR4, 0x800);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR_VAL4, 0x800);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR4, 0x800);
	b43_phy_mask(dev, 0x49c, ~0x1);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0x1);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, 0x1f);
	b43_lcn40tab_write_0x4e2(dev);
	b43_lcn40tab_load_sw_ctl(dev);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR_VAL0, 0x2000);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR0, 0x800);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR_VAL2, ~0x4000);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR2, ~0x800);
	b43_phy_lcn40_papd_rx_gain(dev, true, 0x8000, 0x404, 0x30);
	b43_phy_lcn40_papd_ovr(dev, true);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR_VAL0, 0x2000);
	b43_phy_set(dev, B43_PHY_LCN_RF_OVR0, 0x800);

	b43_phy_lcn40_get_tx_gain(dev, &gains);
	b43_phy_lcn40_set_tx_pwr_by_index(dev, index);
	b43_phy_set(dev, B43_PHY_LCN_CORE1_TX_CTL, 0x1);
	b43_phy_mask(dev, 0x6d6, ~0x1);
	b43_phy_set(dev, B43_PHY_LCN_CALIB_CLK_EN, 0x8f);
	b43_phy_write(dev, 0x671,
		8 * b43_lcntab_read(dev, B43_LCNTAB32(0x7, 0x240 + index)));
	b43_phy_set(dev, B43_PHY_LCN40_RF_OVR5, 0x8);
	b43_phy_mask(dev, B43_PHY_LCN40_RF_OVR_VAL5, ~0x40);
	b43_radio_2065_papd_loopback(dev);
	b43_phy_lcn40_papd_ovr(dev, true);
	b43_phy_lcn40_papd_rx_gain(dev, false, 0x1000, 0, 0);
	b43_radio_2065_papd_rx(dev);
	b43_phy_mask(dev, 0x4de, ~0xf0);
	b43_phy_set(dev, 0x4de, 0x200);
	b43_phy_mask(dev, 0x440, ~0x1);
	b43_phy_set(dev, 0x440, 0x1);
	b43_phy_mask(dev, 0x440, ~0x1);
	b43_phy_set(dev, B43_PHY_LCN_CALIB_CLK_EN, 0x8000);
	if (!bw40) {
		b43_phy_set(dev, 0x49c, 0x1);
		udelay(10);
	}

	k = b43_phy_lcn40_papd_gain_search(dev);
	b43_phy_lcn40_papd_rx_gain(dev, false, 0, k << 9, 0);
	/* wl's 1 ms before the final run only, none before the search's */
	usleep_range(1000, 2000);
	b43_phy_lcn40_papd_run(dev, false, full);

	for (i = 0; i < 4; i++)
		valid[i] = b43_phy_read(dev, 0x6b7 - i);
	b43_cal_report(dev, LCN40_CAL_PAPD_VALID, index, valid[0], valid[1],
		       valid[2], valid[3]);
	bits = (u64)valid[0] << 48 | (u64)valid[1] << 32 |
	       (u64)valid[2] << 16 | valid[3];
	if (bits) {
		lo = __ffs64(bits);
		v = b43_lcntab_read(dev, B43_LCNTAB32(0x18, lo));
		b43_lcntab_read_log(dev, B43_LCNTAB32(0x18, fls64(bits) - 1),
				    1);
		for (i = 0; i < lo; i++)
			b43_lcntab_write(dev, B43_LCNTAB32(0x18, i), v);
	}
	v = b43_lcntab_read(dev, B43_LCNTAB32(0x18, 1));
	b43_lcntab_write(dev, B43_LCNTAB32(0x18, 0), v);
	v = b43_lcntab_read(dev, B43_LCNTAB32(0x18, 0x3e));
	b43_lcntab_write(dev, B43_LCNTAB32(0x18, 0x3f), v);
	b43_lcntab_read_bulk(dev, B43_LCNTAB32(0x18, 0),
			     ARRAY_SIZE(lcn40->papd_table), lcn40->papd_table);
	for (i = 0; i < ARRAY_SIZE(b43_lcn40_papd_cal_regs); i++)
		lcn40->papd_regs[i] = b43_phy_read(dev,
						   b43_lcn40_papd_cal_regs[i]);
	lcn40->papd_done = true;
	b43_lcntab_read_log(dev, B43_LCNTAB32(0x18, 0x3f), 1);

	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR0, ~0x3);
	b43_phy_lcn40_papd_ovr(dev, false);
	for (i = 0; i < ARRAY_SIZE(b43_lcn40_papd_radio_regs); i++)
		b43_radio_write(dev, b43_lcn40_papd_radio_regs[i], save_rf[i]);
	for (i = 0; i < ARRAY_SIZE(b43_lcn40_papd_phy_regs); i++)
		b43_phy_write(dev, b43_lcn40_papd_phy_regs[i], save_phy[i]);
	b43_lcn40tab_write_0x4e2(dev);
	b43_lcn40tab_load_sw_ctl(dev);
	for (i = 0; i < 16; i++)
		b43_phy_write(dev, b43_lcn40_tx_filter_regs[1][i],
			      save_filter[i]);
	b43_phy_write(dev, 0x911, save_911);
	b43_phy_maskset(dev, 0x4d7, ~0x8, save_4d7 & 0x8);
	b43_phy_maskset(dev, 0x4d7, ~0x7000, r4d7 & 0x7000);
	b43_phy_lcn40_papd_comp(dev, true, &r86d);
	b43_phy_lcn40_set_bbmult(dev, save_bbmult);
}

/*
 * The power of the PAPD table's last entry wl aims the index at; at 20 MHz
 * fitted: the capture's entries and wl's answers to changed ones put it in
 * (31939, 32309]
 */
#define B43_LCN40_PAPD_LAST_PWR		(179 * 179)
#define B43_LCN40_PAPD_LAST_PWR_40	(243 * 243)

static s32 b43_phy_lcn40_papd_aim(struct b43_wldev *dev)
{
	return b43_is_40mhz(dev) ? B43_LCN40_PAPD_LAST_PWR_40 :
				    B43_LCN40_PAPD_LAST_PWR;
}

/* A whole calibration at index, the power of its table's last entry */
static s32 b43_phy_lcn40_papd_try(struct b43_wldev *dev, u8 index, bool full)
{
	s32 i, q;
	u32 last;

	b43_phy_lcn40_papd_round(dev, index, full);
	last = b43_lcntab_read(dev, B43_LCNTAB32(0x18, 0x3f));
	i = sign_extend32(last >> 12, 11);
	q = sign_extend32(last, 11);
	b43_cal_report(dev, LCN40_CAL_PAPD_LAST, index, i, q,
		       i * i + q * q >= b43_phy_lcn40_papd_aim(dev));
	return i * i + q * q;
}

/* wl's first index of the PAPD's search at 20 MHz on the BCM43142 */
#define B43_LCN40_PAPD_START_IDX	45

/*
 * wl's search of the TX index for the PAPD, each step a whole calibration,
 * the last one the full one: by 3 away from the side of its aim the last
 * entry's power starts on, up from at or above it, down from below, until
 * the power crosses it or the index would leave [0, 128), then the nearer
 * to the aim of the last two; at 20 MHz by 1 the same way from there; then
 * the control back on. At 40 MHz it starts from half the index the hardware
 * control was at, as the captures do.
 */
static void b43_phy_lcn40_papd_cal(struct b43_wldev *dev)
{
	static const u8 steps[] = { 3, 1 };
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	bool bw40 = b43_is_40mhz(dev);
	int nsteps = bw40 ? 1 : ARRAY_SIZE(steps);
	s32 pwr, prev, aim = b43_phy_lcn40_papd_aim(dev);
	int i, f, step, start, index;
	bool above;
	u8 save_idx;

	b43_cal_begin(dev, B43_CAL_PAPD);
	b43_radio_mask(dev, 0x021, ~0x3);
	b43_radio_mask(dev, 0x022, ~0x3);
	save_idx = b43_phy_lcn40_get_current_tx_pwr_idx(dev);
	b43_phy_set(dev, 0x682, 0x1);
	b43_phy_maskset(dev, 0x682, ~0x1fe, 0x080);

	start = bw40 ? save_idx / 2 : B43_LCN40_PAPD_START_IDX;
	index = start;
	pwr = b43_phy_lcn40_papd_try(dev, index, false);
	for (i = 0; i < nsteps; i++) {
		above = pwr >= aim;
		step = above ? steps[i] : -steps[i];
		prev = pwr;
		while ((pwr >= aim) == above &&
		       index + step >= 0 && index + step < 128) {
			prev = pwr;
			index += step;
			pwr = b43_phy_lcn40_papd_try(dev, index, false);
		}
		if ((pwr >= aim) != above && abs(prev - aim) < abs(pwr - aim))
			index -= step;
		pwr = b43_phy_lcn40_papd_try(dev, index, i == nsteps - 1);
	}
	b43_cal_report(dev, LCN40_CAL_PAPD_IDX, start, index);
	b43_cal_report_values(dev, LCN40_CAL_PAPD, lcn40->papd_table,
			      ARRAY_SIZE(lcn40->papd_table));
	b43_cal_report(dev, LCN40_CAL_PAPD_REGS, lcn40->papd_regs[0],
		       lcn40->papd_regs[1], lcn40->papd_regs[2],
		       lcn40->papd_regs[3], lcn40->papd_regs[4],
		       lcn40->papd_regs[5], lcn40->papd_regs[6]);

	/*
	 * 0x682's bits 1-8 as read, one lower, two from 194; one lower again
	 * at 40 MHz, as 986.137 writes 0x7b there and 0x7d at 20 MHz
	 */
	f = (b43_phy_read(dev, 0x682) >> 1) & 0xff;
	f = max(f - 1 - (f >= 194) - b43_is_40mhz(dev), 0);
	b43_phy_maskset(dev, 0x682, ~0x1fe, f << 1);
	b43_phy_lcn40_set_tx_pwr_by_index(dev, save_idx);
	b43_phy_lcn40_load_tssi_pwr(dev);
	b43_phy_maskset(dev, 0x4a8, ~0xff, 0x10);
	b43_phy_lcn40_set_tx_pwr_ctrl(dev, B43_LCN_TX_PWR_CTRL_HW);
	b43_phy_lcn40_deaf_mode(dev, false);
}

/*
 * What wl writes back after a channel switch: the TX I/Q-LO calibration's
 * coefficients, into the TX power table in one pass, the radio's LO, and the
 * PAPD calibration's table and registers. What it rewrites of 0x645-0x64a
 * and 0x676 after them, and 0x6d1's bit 2 it clears, are not known.
 */
static void b43_phy_lcn40_restore_cal(struct b43_wldev *dev)
{
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	u16 a = lcn40->txiqcc[0], b = lcn40->txiqcc[1], save;
	u32 iq[128];
	int i;

	BUILD_BUG_ON(ARRAY_SIZE(b43_lcn40_papd_cal_regs) !=
		     ARRAY_SIZE(lcn40->papd_regs));

	if (!lcn40->tx_iqlo_done)
		return;

	b43_phy_lcn40_set_tx_iqcc(dev, a, b);
	b43_phy_lcn40_set_tx_locc(dev, lcn40->txdidq);
	b43_lcntab_read_bulk(dev, B43_LCNTAB32(0x7, 0x140), ARRAY_SIZE(iq), iq);
	for (i = 0; i < ARRAY_SIZE(iq); i++)
		iq[i] = (iq[i] & 0xfff00000) | ((u32)(a & 0x3ff) << 10) |
			(b & 0x3ff);
	save = b43_lcn40tab_txpwr_lock(dev);
	b43_lcntab_write_bulk(dev, B43_LCNTAB32(0x7, 0x140), ARRAY_SIZE(iq), iq);
	b43_lcn40tab_txpwr_unlock(dev, save);
	save = b43_lcn40tab_txpwr_lock(dev);
	b43_lcntab_fill(dev, B43_LCNTAB32(0x7, 0x1c0), ARRAY_SIZE(iq),
			lcn40->txdidq);
	b43_lcn40tab_txpwr_unlock(dev, save);
	for (i = 0; i < ARRAY_SIZE(lcn40->loft); i++)
		b43_radio_write(dev, 0x05c + i, lcn40->loft[i]);

	if (!lcn40->papd_done)
		return;
	b43_lcntab_write_bulk(dev, B43_LCNTAB32(0x18, 0),
			      ARRAY_SIZE(lcn40->papd_table), lcn40->papd_table);
	for (i = 0; i < ARRAY_SIZE(b43_lcn40_papd_cal_regs); i++)
		b43_phy_write(dev, b43_lcn40_papd_cal_regs[i], lcn40->papd_regs[i]);
	for (i = 0x645; i <= 0x64a; i++)
		b43_phy_lcn40_rewrite(dev, i);
	b43_phy_mask(dev, 0x6d1, ~0x4);
	b43_phy_lcn40_rewrite(dev, 0x676);
}

/*
 * wl's calibrations after the init's channel switch: as the LCN-PHY's
 * periodic calibration, deaf, the PLL's update requested with bits 2-23 of
 * its control 0 written whatever they were, a temperature sense, then the TX
 * I/Q-LO calibration
 */
static void b43_phy_lcn40_periodic_cal(struct b43_wldev *dev)
{
	struct bcmn_drv_cc *cc = &dev->dev->bdev->bus->drv_cc;

	b43_phy_read_log(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD);
	b43_phy_lcn40_deaf_mode(dev, true);
	bcmn_chipco_pll_maskset(cc, 0, ~0x00fffffc, 0x000c1ff8);
	bcmn_cc_set32(cc, BCMN_CC_PMU_CTL, 0x400);
	b43_phy_lcn40_temp_sense(dev);
	b43_phy_lcn40_txpwrtbl_iqlo_cal(dev);
	b43_phy_lcn40_idle_tssi_est(dev);
	b43_phy_lcn40_papd_cal(dev);
}

/* The fields of 0x5e0-0x5e8 the RX gains' setup sets, at 20 and at 40 MHz */
static const struct {
	u16 reg;
	u16 mask[2];
	u16 set[2];
} b43_lcn40_rx_gains[] = {
	{ 0x5e0, { 0x61d, 0x61d }, { 0x610, 0x610 } },
	{ 0x5e1, { 0x3b00, 0x3b00 }, { 0x2000, 0x2000 } },
	{ 0x5e2, { 0xe05, 0xe05 }, { 0xa05, 0xa04 } },
	{ 0x5e3, { 0x1e, 0x31f }, { 0x10, 0x212 } },
	{ 0x5e4, { 0x7, 0x7 }, { 0x4, 0x4 } },
	{ 0x5e5, { 0x1a, 0x1a }, { 0xa, 0x2 } },
	{ 0x5e6, { 0xa, 0xf0a }, { 0xa, 0xa0a } },
	{ 0x5e7, { 0xfff, 0xfff }, { 0x50a, 0x40f } },
	{ 0x5e8, { 0xf1e, 0xf9e }, { 0xa14, 0x78a } },
};

/*
 * What wl sets after its calibrations, mostly the RX path's gains, from this
 * board on channels 1 and 3 at 20 MHz and 3 and 9 at 40: what of it depends
 * on the channel, the board or the temperature is not known. 0xa57's high
 * byte takes the watchdog's adjustment, its low byte waits for the
 * watchdog's next write.
 */
static void b43_phy_lcn40_rx_gain_setup(struct b43_wldev *dev)
{
	bool bw40 = b43_is_40mhz(dev);
	int i;

	b43_phy_maskset(dev, 0x420, ~0x1b, 0x0b);
	b43_radio_2065_mod(dev, 0x050, 0x602, 0x202);
	b43_radio_write(dev, 0x051, 0x36e2);
	b43_radio_2065_mod(dev, 0x04f, 0x6000, 0x2000);
	b43_phy_set(dev, 0x54e, 0x10);
	b43_phy_set(dev, 0xa32, 0x2);
	b43_phy_mask(dev, 0x50a, ~0x1);
	b43_phy_set(dev, 0x463, 0x4600);
	if (!bw40)
		b43_phy_mask(dev, 0xa58, ~0x140);
	b43_phy_set(dev, 0x42f, 0x8);
	b43_phy_set(dev, 0x5fa, 0x2);
	b43_phy_write(dev, 0x41f, bw40 ? 0x2d : 0x3f);
	b43_phy_mask(dev, 0x5ed, ~0x2000);
	b43_radio_write(dev, 0x02b, 0x51f1);
	b43_phy_mask(dev, 0x5e9, ~0xa);
	b43_phy_mask(dev, 0x5ea, (u16)~0xff00);
	for (i = 0; i < ARRAY_SIZE(b43_lcn40_rx_gains); i++)
		b43_phy_maskset(dev, b43_lcn40_rx_gains[i].reg,
				~b43_lcn40_rx_gains[i].mask[bw40],
				b43_lcn40_rx_gains[i].set[bw40]);
	b43_phy_set(dev, 0x5e9, 0xa);
	b43_phy_set(dev, B43_PHY_LCN40_RF_OVR5, 0x8);
	b43_phy_maskset(dev, B43_PHY_LCN40_RF_OVR_VAL5, ~0xe0, 0x60);
	b43_phy_write(dev, 0xa57, 0x6161);
	b43_phy_maskset(dev, 0xa56, ~0x7f8, 0x308);
	b43_phy_maskset(dev, 0xa57, 0xff,
			(B43_LCN40_A57_HI + dev->phy.lcn40->rxgain_adj) << 8);
	b43_lcntab_write(dev, B43_LCNTAB16(0x8, 0x3c), 0x14);
	b43_phy_maskset(dev, 0xa6d, ~0x7, 0x3);
	b43_phy_maskset(dev, B43_PHY_LCN40_RF_OVR_VAL5, ~0xa0, 0x80);
}

/* wl's pulses of 0x440's bit 0, twice */
static void b43_phy_lcn40_pulse_440(struct b43_wldev *dev)
{
	int i;

	for (i = 0; i < 2; i++) {
		b43_phy_mask(dev, 0x440, ~0x1);
		b43_phy_set(dev, 0x440, 0x1);
	}
}

/*
 * The ECI of the BCM43142's ChipCommon, what the chip tells its Bluetooth
 * side, by the names of brcm80211's chipcommon.h. wl clears bit 30 of
 * eci_output around each write of eci_control, whose bits 12-15 follow the
 * channel it is on (1 at its init, 11 and 6 later in the capture) and are 0
 * with the radio off. What bit 9 is, set from the first switch on, is not
 * known.
 */
#define B43_LCN40_CC_ECI_OUTPUT		0x140
#define B43_LCN40_CC_ECI_CONTROL	0x144
#define  B43_LCN40_ECI_CHANNEL		0x0000f000

static void b43_phy_lcn40_eci_control(struct b43_wldev *dev, u32 mask, u32 set)
{
	struct bcmn_drv_cc *cc = &dev->dev->bdev->bus->drv_cc;

	bcmn_cc_mask32(cc, B43_LCN40_CC_ECI_OUTPUT, ~0x40000000);
	bcmn_cc_read32(cc, B43_LCN40_CC_ECI_OUTPUT);
	bcmn_cc_maskset32(cc, B43_LCN40_CC_ECI_CONTROL, mask, set);
	bcmn_cc_read32(cc, B43_LCN40_CC_ECI_CONTROL);
	bcmn_cc_set32(cc, B43_LCN40_CC_ECI_OUTPUT, 0x40000000);
	bcmn_cc_read32(cc, B43_LCN40_CC_ECI_OUTPUT);
}

/* wl's two writes at the radio's switch on and after its calibrations */
static void b43_phy_lcn40_eci_channel(struct b43_wldev *dev)
{
	u32 channel = FIELD_PREP(B43_LCN40_ECI_CHANNEL, dev->phy.channel);

	b43_phy_lcn40_eci_control(dev, ~B43_LCN40_ECI_CHANNEL, channel);
	b43_phy_lcn40_eci_control(dev, ~0, 0x200);
}

/*
 * The microcode's block for the PHY, at the word B43_SHM_SH_LCNPHYREGS_PTR
 * holds, by Broadcom's names in d11.h (M_SSLPNPHY_*). The words wl writes of
 * the TX power block past its first have no name there.
 */
#define B43_LCN40_SHM_TXPWR_BLK		40

static void b43_phy_lcn40_shm_blk_write(struct b43_wldev *dev, u16 base,
					u16 word, u16 value)
{
	b43_shm_write16(dev, B43_SHM_SHARED, (base + word) * 2, value);
}

static u16 b43_phy_lcn40_shm_blk(struct b43_wldev *dev)
{
	return b43_shm_read16(dev, B43_SHM_SHARED, B43_SHM_SH_LCNPHYREGS_PTR);
}

/*
 * The sum of the first and third sense values above which wl writes 0xa53
 * and 0xa52 their hot values, fitted: the capture's sums put it in
 * [241, 251). wl writes neither for a sum far out of them (418 or -94).
 */
#define B43_LCN40_SENSE_HOT	246

/*
 * What wl sets after its calibrations and after every channel switch: the
 * RX gains, a tune pulse and a sense, 0xa53 and 0xa52 by it, then 0x440's
 * pulses with 0x4e6's bit 0, and word 18 of the microcode's TX power block
 */
static void b43_phy_lcn40_rx_setup(struct b43_wldev *dev)
{
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	bool hot;

	b43_phy_lcn40_rx_gain_setup(dev);
	b43_phy_lcn40_tune_pulse(dev);
	b43_phy_lcn40_temp_sense(dev);
	hot = (lcn40->sense[0] & 0x1ff) + (lcn40->sense[2] & 0x1ff) >
	      B43_LCN40_SENSE_HOT;
	b43_phy_maskset(dev, 0xa53, 0xff00, hot ? 0xfb : 0xfd);
	b43_phy_maskset(dev, 0xa52, ~0x1fe0, hot ? 0x1f60 : 0x1fa0);
	b43_phy_set(dev, 0x4e6, 0x1);
	b43_phy_lcn40_pulse_440(dev);
	b43_phy_mask(dev, 0x4e6, ~0x1);
	b43_phy_set(dev, 0x4e5, 0x1);
	b43_phy_lcn40_shm_blk_write(dev, b43_phy_lcn40_shm_blk(dev),
				    B43_LCN40_SHM_TXPWR_BLK + 18, 1);
}

/*
 * The init's end: then the channel to the Bluetooth side, 0x440's pulses after
 * 0x44a's 5, words of the microcode's TX power block, its antenna diversity
 * help and 0x44c's bit 2. Between the two pulses wl holds the Bluetooth
 * coexistence, which is not done here.
 */
static void b43_phy_lcn40_init_end(struct b43_wldev *dev)
{
	u16 blk;

	b43_phy_lcn40_rx_setup(dev);
	b43_phy_lcn40_eci_channel(dev);
	b43_phy_write(dev, 0x44a, 0x5);
	b43_phy_write(dev, 0x44a, 0);
	b43_phy_lcn40_pulse_440(dev);

	blk = b43_phy_lcn40_shm_blk(dev);
	b43_phy_lcn40_shm_blk_write(dev, blk, B43_LCN40_SHM_TXPWR_BLK + 7, 0);
	b43_phy_lcn40_shm_blk_write(dev, blk, B43_LCN40_SHM_TXPWR_BLK + 17, 0x40);
	b43_phy_lcn40_shm_blk_write(dev, blk, B43_LCN40_SHM_TXPWR_BLK + 16, 6);
	b43_phy_lcn40_shm_blk_write(dev, blk, B43_LCN40_SHM_TXPWR_BLK + 18, 1);
	b43_phy_lcn40_shm_blk_write(dev, blk, B43_LCN40_SHM_TXPWR_BLK + 20, 0);
	b43_hf_write(dev, b43_hf_read(dev) | B43_HF_ANTDIVHELP);

	b43_phy_set(dev, B43_PHY_LCN_RF_OVR0, 0x4);
}

/**************************************************
 * Watchdog.
 **************************************************/

/*
 * The microcode's count on which wl's watchdog moves the RX gain: down by a
 * step when it grows by more than B43_LCN40_RXGAIN_CNT_HIGH in a turn, back
 * up by one after B43_LCN40_RXGAIN_QUIET turns without. What it counts is
 * not known; the threshold is fitted: in the capture a growth of 20 does not
 * move the gain, one of 34 does.
 */
#define B43_LCN40_SHM_RXGAIN_CNT	0x010c
#define B43_LCN40_RXGAIN_CNT_HIGH	26
#define B43_LCN40_RXGAIN_QUIET		20
#define B43_LCN40_RXGAIN_STEP		3
#define B43_LCN40_RXGAIN_MIN		(-18)

/*
 * The RX gain moved by @step, 0 when it is already at its minimum: 0x472's
 * low byte by the step and 0x432's against it, each from its value, which
 * the channel switch leaves; 0xa57's two gains from their setup's. 0x472
 * stops at 0x36 and 0x432 at 0xb8, as in the capture; back up, they stop at
 * the HP 2230's values before any step, which the capture does not reach.
 */
static void b43_phy_lcn40_rxgain_write(struct b43_wldev *dev, int step)
{
	s8 adj = dev->phy.lcn40->rxgain_adj;
	u16 v;

	v = b43_phy_read(dev, 0x472);
	b43_phy_write(dev, 0x472,
		      (v & 0xff00) | clamp_t(int, (v & 0xff) + step, 0x36, 0x46));
	v = b43_phy_read(dev, 0x432);
	b43_phy_write(dev, 0x432,
		      (v & 0xff00) | clamp_t(int, (v & 0xff) - step, 0xaf, 0xb8));
	b43_phy_maskset(dev, 0xa57, 0xff00, B43_LCN40_A57_LO + adj);
	b43_phy_maskset(dev, 0xa57, 0xff, (B43_LCN40_A57_HI + adj) << 8);
	b43_phy_lcn40_tune_pulse(dev);
}

/*
 * The RX gain's part of a watchdog turn, with the MAC suspended: the first
 * turn only takes the count. A high count writes the gain even at its
 * minimum.
 */
static void b43_phy_lcn40_rxgain_adjust(struct b43_wldev *dev)
{
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	bool first = !lcn40->rxgain_cnt_valid;
	u16 cnt, grown;
	int step;

	cnt = b43_shm_read16(dev, B43_SHM_SHARED, B43_LCN40_SHM_RXGAIN_CNT);
	grown = cnt - lcn40->rxgain_cnt;
	lcn40->rxgain_cnt = cnt;
	lcn40->rxgain_cnt_valid = true;
	if (first)
		return;

	if (grown > B43_LCN40_RXGAIN_CNT_HIGH) {
		step = lcn40->rxgain_adj > B43_LCN40_RXGAIN_MIN ?
		       -B43_LCN40_RXGAIN_STEP : 0;
	} else {
		if (lcn40->rxgain_quiet < B43_LCN40_RXGAIN_QUIET)
			lcn40->rxgain_quiet++;
		if (lcn40->rxgain_quiet < B43_LCN40_RXGAIN_QUIET ||
		    !lcn40->rxgain_adj)
			return;
		step = B43_LCN40_RXGAIN_STEP;
	}
	lcn40->rxgain_adj += step;
	lcn40->rxgain_quiet = 0;
	b43_phy_lcn40_rxgain_write(dev, step);
}

/*
 * The LCN-PHY's move of the hardware control's start index to the index it
 * reached, with no npt: once it has sent more than a frame since its
 * turn-on, the last sense or the last move
 */
static void b43_phy_lcn40_tx_pwr_update_idx(struct b43_wldev *dev)
{
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	u16 tx_total;

	tx_total = b43_shm_read16(dev, B43_SHM_SHARED, B43_SHM_SH_TXALLFRM);
	if ((u16)(tx_total - lcn40->tssi_tx_cnt) <= 1)
		return;
	lcn40->tssi_tx_cnt = tx_total;
	lcn40->tssi_idx = b43_phy_lcn40_get_current_tx_pwr_idx(dev) * 2;
	b43_phy_maskset(dev, B43_PHY_LCN_TX_PWR_CTRL_CMD, ~0x1ff,
			lcn40->tssi_idx);
}

/*
 * The PHY's part of wl's 1 s watchdog, which it skips while scanning: the RX
 * gain, the hardware control's start index and the sense values
 */
static void b43_phy_lcn40_op_pwork_1sec(struct b43_wldev *dev)
{
	struct b43_phy_lcn40 *lcn40 = dev->phy.lcn40;
	int i;

	if (dev->wl->ps_scanning)
		return;

	b43_mac_suspend(dev);
	b43_phy_lcn40_rxgain_adjust(dev);
	b43_mac_enable(dev);

	if (b43_phy_lcn40_get_tx_pwr_ctrl(dev) == B43_LCN_TX_PWR_CTRL_HW)
		b43_phy_lcn40_tx_pwr_update_idx(dev);
	for (i = 0; i < ARRAY_SIZE(lcn40->sense); i++)
		lcn40->sense[i] = b43_phy_read(dev, B43_LCN40_SENSE(i));
}

static int b43_phy_lcn40_op_init(struct b43_wldev *dev)
{
	int err;

	/* Its own channel switch is not one of the running core's */
	dev->phy.lcn40->init_done = false;

	b43_phy_set(dev, 0x44a, 0x100);
	b43_phy_mask(dev, 0x44a, ~0x100);

	b43_phy_lcn40_tables_init(dev);
	b43_phy_lcn40_baseband_init(dev);
	b43_radio_2065_init(dev);
	b43_phy_lcn40_tx_pwr_ctl_init(dev);

	err = b43_switch_channel(dev, dev->phy.channel);
	if (err)
		return err;
	b43_phy_lcn40_periodic_cal(dev);
	b43_phy_lcn40_init_end(dev);
	dev->phy.lcn40->init_done = true;
	return 0;
}

static u16 b43_phy_lcn40_op_read(struct b43_wldev *dev, u16 reg)
{
	b43_write16f(dev, B43_MMIO_PHY_CONTROL, reg);
	return b43_read16(dev, B43_MMIO_PHY_DATA);
}

/* Address and data in one access, as the stock driver writes them */
static void b43_phy_lcn40_op_write(struct b43_wldev *dev, u16 reg, u16 value)
{
	b43_write32(dev, B43_MMIO_PHY_CONTROL, (u32)value << 16 | reg);
}

static void b43_phy_lcn40_op_maskset(struct b43_wldev *dev, u16 reg, u16 mask,
				     u16 set)
{
	b43_write16f(dev, B43_MMIO_PHY_CONTROL, reg);
	b43_write16(dev, B43_MMIO_PHY_DATA,
		    (b43_read16(dev, B43_MMIO_PHY_DATA) & mask) | set);
}

static u16 b43_phy_lcn40_op_radio_read(struct b43_wldev *dev, u16 reg)
{
	b43_write16f(dev, B43_MMIO_RADIO24_CONTROL, reg | 0x200);
	return b43_read16(dev, B43_MMIO_RADIO24_DATA);
}

static void b43_phy_lcn40_op_radio_write(struct b43_wldev *dev, u16 reg,
					 u16 value)
{
	b43_write16f(dev, B43_MMIO_RADIO24_CONTROL, reg);
	b43_write16(dev, B43_MMIO_RADIO24_DATA, value);
}

/*
 * Off as wl at its down: no channel to the Bluetooth side, then the RF
 * overrides as the PHY powers up with them. What wl means to change of
 * 0x574, 0x4b1 and 0x4fa, and of 0x44c the second time, is not known.
 */
static void b43_phy_lcn40_op_software_rfkill(struct b43_wldev *dev,
					     bool blocked)
{
	if (blocked) {
		b43_phy_lcn40_eci_control(dev, ~B43_LCN40_ECI_CHANNEL, 0);

		b43_phy_set(dev, 0x44a, 0x47);
		b43_phy_mask(dev, B43_PHY_LCN_RF_OVR_VAL0, ~0x4400);
		b43_phy_set(dev, B43_PHY_LCN_RF_OVR0, 0x1978);
		b43_phy_lcn40_rewrite(dev, B43_PHY_LCN40_RF_OVR_VAL6);
		b43_phy_set(dev, B43_PHY_LCN40_RF_OVR6, 0x38);
		b43_phy_lcn40_rewrite(dev, B43_PHY_LCN_RF_OVR0);
		b43_phy_lcn40_rewrite(dev, B43_PHY_LCN_RF_OVR_VAL2);
		b43_phy_set(dev, B43_PHY_LCN_RF_OVR2, 0x800);
		b43_phy_lcn40_rewrite(dev, B43_PHY_LCN_RF_OVR_VAL3);
		b43_phy_set(dev, B43_PHY_LCN_RF_OVR3, 0x8);
		return;
	}

	b43_phy_set(dev, 0x44a, 0x47);
	b43_phy_mask(dev, B43_PHY_LCN40_AFE_CTL_OVR1, ~0x401);
	b43_phy_bw_reset(dev);

	if (b43_read32(dev, B43_MMIO_MACCTL) & B43_MACCTL_ENABLED)
		b43err(dev->wl, "MAC not suspended\n");

	b43_phy_lcn40_eci_channel(dev);

	b43_phy_set(dev, 0x44a, 0x47);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR0, ~0x1978);
	b43_phy_mask(dev, B43_PHY_LCN40_RF_OVR6, ~0x38);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR2, ~0x800);
	b43_phy_mask(dev, B43_PHY_LCN_RF_OVR3, ~0x8);
}

/*
 * wl switches the analog on with the radio, which is in
 * b43_phy_lcn40_op_software_rfkill(), and touches no PHY register around its
 * core resets. Off, after the radio and before it disables the core, it
 * takes back the overrides the switch on released.
 */
static void b43_phy_lcn40_op_switch_analog(struct b43_wldev *dev, bool on)
{
	if (on)
		return;

	b43_phy_set(dev, 0x44a, 0x47);
	b43_phy_mask(dev, B43_PHY_LCN40_AFE_CTL_OVR_VAL1, ~0x401f);
	b43_phy_set(dev, B43_PHY_LCN40_AFE_CTL_OVR1, 0x401);
}

static int b43_phy_lcn40_op_switch_channel(struct b43_wldev *dev,
					   unsigned int new_channel)
{
	struct ieee80211_channel *channel = dev->wl->hw->conf.chandef.chan;
	u16 cookie = new_channel;

	if (b43_current_band(dev->wl) != NL80211_BAND_2GHZ ||
	    channel->hw_value != new_channel)
		return -EINVAL;

	if (b43_is_40mhz(dev))
		cookie = b43_phy_center_channel(dev) | B43_SHM_SH_CHAN_40MHZ;

	/* As the AC-PHY's: the enable is the caller's */
	if (!dev->mac_suspended)
		b43_mac_suspend(dev);
	/* channel_calibrate releases the clock */
	if (dev->phy.lcn40->init_done)
		bcmn_core_set_clockmode(dev->dev->bdev, BCMN_CLKMODE_FAST);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_SHM_SH_CHAN, cookie);
	return b43_phy_lcn40_set_channel(dev);
}

static unsigned int b43_phy_lcn40_op_get_default_chan(struct b43_wldev *dev)
{
	return 1;
}

/* The OFDM and MCS rates' backoff, as the LCN-PHY's */
#define B43_LCN40_TX_PWR_BACKOFF	4
/*
 * The CCK rates' offset over their power, the HP 2230's: no SROM word wl
 * reads moves it, its CCK power offset included
 */
#define B43_LCN40_CCK_OFFSET		22
/* The target wl writes on every channel of the capture */
#define B43_LCN40_TX_PWR_TARGET		36

/*
 * wl's target within what the PA's curve reaches: from the power of TSSI 125
 * rounded up to that of TSSI 7 rounded down, in their half units, when the
 * curve falls between them
 */
static u8 b43_phy_lcn40_reachable_target(struct b43_wldev *dev, int target)
{
	const struct ssbn_sprom *sprom = dev->dev->bus_sprom;
	s32 b0 = (s16)sprom->pa0b0, b1 = (s16)sprom->pa0b1;
	s32 a1 = (s16)sprom->pa0b2;
	s32 lo = (b43_lcn_tssi2dbm(125, a1, b0, b1) + 1) / 2;
	s32 hi = b43_lcn_tssi2dbm(7, a1, b0, b1) / 2;

	if (lo <= hi)
		target = clamp_t(s32, target, lo, hi);
	return target;
}

/*
 * The LCN-PHY's offsets from the SROM's rev 9 rates of the channel's width,
 * at wl's fixed target, the CCK rates without the backoff; then the target
 * within the PA's reach
 */
static enum b43_txpwr_result
b43_phy_lcn40_op_recalc_txpower(struct b43_wldev *dev, bool ignore_tssi)
{
	struct b43_phy *phy = &dev->phy;
	struct b43_phy_lcn40 *lcn40 = phy->lcn40;
	const struct ssbn_sprom *sprom = dev->dev->bus_sprom;
	struct ieee80211_channel *chan = phy->chandef->chan;
	bool bw40 = b43_is_40mhz(dev);
	enum b43_ppr_bw bw = bw40 ? B43_PPR_BW_40 : B43_PPR_BW_20;
	u8 target = B43_LCN40_TX_PWR_TARGET, maxp;
	s8 offset[B43_LCN_TX_PWR_RATES];
	struct b43_ppr ppr;
	unsigned int i;

	maxp = b43_ppr_load_sprom_r9(&ppr, sprom, B43_BAND_2G, 0x1);
	if (bw40)
		b43_ppr_load_sprom_r9_40(&ppr, sprom, B43_BAND_2G, maxp);
	if (chan->max_power)
		b43_ppr_apply_max(&ppr, max_t(int, INT_TO_Q52(chan->max_power) -
					     sprom->antenna_gain.a0, 0));
	if (phy->desired_txpower)
		b43_ppr_apply_max(&ppr, INT_TO_Q52(phy->desired_txpower));

	for (i = 0; i < B43_PPR_CCK_RATES; i++)
		offset[i] = target - b43_ppr_get_cck(&ppr, i) +
			    B43_LCN40_CCK_OFFSET;

	b43_ppr_add(&ppr, -B43_LCN40_TX_PWR_BACKOFF);
	for (i = 0; i < B43_PPR_OFDM_RATES; i++)
		offset[B43_PPR_CCK_RATES + i] = target -
			b43_ppr_get_ofdm(&ppr, bw, B43_PPR_SISO, i);
	for (i = 0; i < 8; i++)
		offset[B43_PPR_CCK_RATES + B43_PPR_OFDM_RATES + i] = target -
			b43_ppr_get_mcs(&ppr, bw, B43_PPR_SISO, i);

	target = b43_phy_lcn40_reachable_target(dev, target);

	b43_cal_begin(dev, B43_CAL_TXPWR);
	if (b43_cal_on(dev)) {
		u32 v[1 + B43_LCN_TX_PWR_RATES];

		v[0] = target;
		for (i = 0; i < B43_LCN_TX_PWR_RATES; i++)
			v[1 + i] = offset[i];
		b43_cal_report_values(dev, LCN40_CAL_TXPWR, v, ARRAY_SIZE(v));
	}

	if (target == lcn40->tx_pwr_target &&
	    !memcmp(offset, lcn40->tx_pwr_offset, sizeof(offset)))
		return B43_TXPWR_RES_DONE;
	lcn40->tx_pwr_target = target;
	memcpy(lcn40->tx_pwr_offset, offset, sizeof(offset));
	return B43_TXPWR_RES_NEED_ADJUST;
}

/* As the LCN-PHY's: the control off, the target, the control back */
static void b43_phy_lcn40_op_adjust_txpower(struct b43_wldev *dev)
{
	u16 mode;

	if (!dev->phy.lcn40->tx_pwr_target)
		return;

	b43_mac_suspend(dev);
	mode = b43_phy_lcn40_get_tx_pwr_ctrl(dev);
	b43_phy_lcn40_set_tx_pwr_ctrl(dev, B43_LCN_TX_PWR_CTRL_OFF);
	b43_phy_lcn40_write_tx_pwr_target(dev);
	b43_phy_lcn40_set_tx_pwr_ctrl(dev, mode);
	b43_mac_enable(dev);
}

/*
 * After every channel switch wl writes back the calibration, sets the RX
 * path up again and writes the TX power, changed or not, then releases the
 * HT clock the switch forced
 */
static void b43_phy_lcn40_op_channel_calibrate(struct b43_wldev *dev,
					       bool cac_done)
{
	b43_phy_lcn40_restore_cal(dev);
	b43_phy_lcn40_rx_setup(dev);
	b43_phy_lcn40_op_recalc_txpower(dev, true);
	b43_phy_lcn40_op_adjust_txpower(dev);
	bcmn_core_set_clockmode(dev->dev->bdev, BCMN_CLKMODE_DYNAMIC);
	b43_mac_enable(dev);
}

B43_CAL_TABLE(b43_phy_lcn40_cal_entries) = {
	B43_CAL_ENTRY(LCN40_CAL_RCCAL_TIMEOUT, RCCAL, "timeout", EVALUATED, 3,
		      B43_CAL_U(pass)),
	B43_CAL_ENTRY(LCN40_CAL_RCCAL_CODE, RCCAL, "code", COMPUTED, 3,
		      B43_CAL_U(pass), B43_CAL_X(code, 4)),
	B43_CAL_ENTRY(LCN40_CAL_RCCAL_STAT, RCCAL, "stat", SAMPLED, 3,
		      B43_CAL_U(pass), B43_CAL_X(stat, 4)),
	B43_CAL_ENTRY(LCN40_CAL_TEMP_SENSE, TEMP, "sense", SAMPLED, 4,
		      B43_CAL_XV(sense, 4, 4)),
	B43_CAL_ENTRY(LCN40_CAL_IDLE_TSSI, IDLE_TSSI, "idle", COMPUTED, 3,
		      B43_CAL_S(tssi)),
	B43_CAL_ENTRY(LCN40_CAL_TXIQLO, TXIQLO, "coef", COMPUTED, 3,
		      B43_CAL_SV(iqcc, 2), B43_CAL_X(didq, 4),
		      B43_CAL_XV(loft, 2, 4)),
	B43_CAL_ENTRY(LCN40_CAL_PAPD_GAIN, PAPD, "gain", SAMPLED, 48,
		      B43_CAL_U(k), B43_CAL_S(i), B43_CAL_S(q)),
	B43_CAL_ENTRY(LCN40_CAL_PAPD_VALID, PAPD, "valid", SAMPLED, 24,
		      B43_CAL_U(index), B43_CAL_XV(valid, 4, 4)),
	B43_CAL_ENTRY(LCN40_CAL_PAPD_LAST, PAPD, "last", EVALUATED, 24,
		      B43_CAL_U(index), B43_CAL_S(i), B43_CAL_S(q), B43_CAL_U(good)),
	B43_CAL_ENTRY(LCN40_CAL_PAPD_IDX, PAPD, "index", COMPUTED, 3,
		      B43_CAL_U(start), B43_CAL_U(index)),
	B43_CAL_ENTRY(LCN40_CAL_PAPD, PAPD, "table", COMPUTED, 1,
		      B43_CAL_XV(entry, 8, B43_LCN40_PAPD_ENTRIES)),
	B43_CAL_ENTRY(LCN40_CAL_PAPD_REGS, PAPD, "regs", COMPUTED, 1,
		      B43_CAL_X(r671, 4), B43_CAL_X(r673, 4), B43_CAL_X(r674, 4),
		      B43_CAL_X(r675, 4), B43_CAL_X(r679, 4), B43_CAL_X(r676, 4),
		      B43_CAL_X(r6da, 4)),
	B43_CAL_ENTRY(LCN40_CAL_TXPWR, TXPWR, "target", COMPUTED, 3,
		      B43_CAL_U(target),
		      B43_CAL_SV(offset, B43_LCN_TX_PWR_RATES)),
};

const struct b43_phy_operations b43_phyops_lcn40 = {
	.allocate		= b43_phy_lcn40_op_allocate,
	.prepare_structs	= b43_phy_lcn40_op_prepare_structs,
	.init			= b43_phy_lcn40_op_init,
	.phy_read		= b43_phy_lcn40_op_read,
	.phy_write		= b43_phy_lcn40_op_write,
	.phy_maskset		= b43_phy_lcn40_op_maskset,
	.radio_read		= b43_phy_lcn40_op_radio_read,
	.radio_write		= b43_phy_lcn40_op_radio_write,
	.software_rfkill	= b43_phy_lcn40_op_software_rfkill,
	.switch_analog		= b43_phy_lcn40_op_switch_analog,
	.switch_channel		= b43_phy_lcn40_op_switch_channel,
	.get_default_chan	= b43_phy_lcn40_op_get_default_chan,
	.recalc_txpower		= b43_phy_lcn40_op_recalc_txpower,
	.adjust_txpower		= b43_phy_lcn40_op_adjust_txpower,
	.pwork_1sec		= b43_phy_lcn40_op_pwork_1sec,
	.channel_calibrate	= b43_phy_lcn40_op_channel_calibrate,
	B43_CAL_OPS(b43_phy_lcn40_cal_entries)
};
