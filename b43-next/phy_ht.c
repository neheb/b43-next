// SPDX-License-Identifier: GPL-2.0-or-later
/*

  Broadcom B43 wireless driver
  IEEE 802.11n HT-PHY support

  Copyright (c) 2011 Rafał Miłecki <zajec5@gmail.com>


*/

#include <linux/bitfield.h>
#include <linux/iopoll.h>
#include <linux/string_choices.h>
#include <linux/slab.h>

#include "b43.h"
#include "phy_ht.h"
#include "tables_phy_ht.h"
#include "radio_2059.h"
#include "main.h"
#include "calstat.h"
#include "calibrate.h"

/* The entries of the calibration statistics, see b43_phy_ht_cal_entries[] */
enum {
	HT_CAL_RCAL_TIMEOUT,
	HT_CAL_RCAL_STATUS,
	HT_CAL_RCCAL_TIMEOUT,
	HT_CAL_RCCAL_DONE,
	HT_CAL_IDLE_TSSI_RSSI,
	HT_CAL_IDLE_TSSI,
	HT_CAL_TXPWR,
};

/* Force values to keep compatibility with wl */
enum ht_rssi_type {
	HT_RSSI_W1 = 0,
	HT_RSSI_W2 = 1,
	HT_RSSI_NB = 2,
	HT_RSSI_IQ = 3,
	HT_RSSI_TSSI_2G = 4,
	HT_RSSI_TSSI_5G = 5,
	HT_RSSI_TBD = 6,
};

/**************************************************
 * Radio 2059.
 **************************************************/

static void b43_radio_2059_channel_setup(struct b43_wldev *dev,
			const struct b43_phy_ht_channeltab_e_radio2059 *e)
{
	static const u16 routing[] = { R2059_C1, R2059_C2, R2059_C3, };
	u16 r;
	int core;

	b43_radio_write(dev, 0x16, e->radio_syn16);
	b43_radio_write(dev, 0x17, e->radio_syn17);
	b43_radio_write(dev, 0x22, e->radio_syn22);
	b43_radio_write(dev, 0x25, e->radio_syn25);
	b43_radio_write(dev, 0x27, e->radio_syn27);
	b43_radio_write(dev, 0x28, e->radio_syn28);
	b43_radio_write(dev, 0x29, e->radio_syn29);
	b43_radio_write(dev, 0x2c, e->radio_syn2c);
	b43_radio_write(dev, 0x2d, e->radio_syn2d);
	b43_radio_write(dev, 0x37, e->radio_syn37);
	b43_radio_write(dev, 0x41, e->radio_syn41);
	b43_radio_write(dev, 0x43, e->radio_syn43);
	b43_radio_write(dev, 0x47, e->radio_syn47);

	for (core = 0; core < 3; core++) {
		r = routing[core];
		b43_radio_write(dev, r | 0x4a, e->radio_rxtx4a);
		b43_radio_write(dev, r | 0x58, e->radio_rxtx58);
		b43_radio_write(dev, r | 0x5a, e->radio_rxtx5a);
		b43_radio_write(dev, r | 0x6a, e->radio_rxtx6a);
		b43_radio_write(dev, r | 0x6d, e->radio_rxtx6d);
		b43_radio_write(dev, r | 0x6e, e->radio_rxtx6e);
		b43_radio_write(dev, r | 0x92, e->radio_rxtx92);
		b43_radio_write(dev, r | 0x98, e->radio_rxtx98);
	}

	udelay(50);

	/* Calibration */
	b43_radio_mask(dev, R2059_RFPLL_MISC_EN, ~0x1);
	b43_radio_mask(dev, R2059_RFPLL_MISC_CAL_RESETN, ~0x4);
	b43_radio_set(dev, R2059_RFPLL_MISC_CAL_RESETN, 0x4);
	b43_radio_set(dev, R2059_RFPLL_MISC_EN, 0x1);

	udelay(300);
}

/* Calibrate resistors in LPF of PLL? */
static void b43_radio_2059_rcal(struct b43_wldev *dev)
{
	b43_cal_begin(dev, B43_CAL_RCAL);
	/* Enable */
	b43_radio_set(dev, R2059_C3 | R2059_RCAL_CONFIG, 0x1);
	fsleep(10);

	b43_radio_set(dev, R2059_C3 | 0x0BF, 0x1);
	b43_radio_maskset(dev, R2059_C3 | 0x19B, 0x3, 0x2);

	/* Start */
	b43_radio_set(dev, R2059_C3 | R2059_RCAL_CONFIG, 0x2);
	fsleep(100);

	/* Stop */
	b43_radio_mask(dev, R2059_C3 | R2059_RCAL_CONFIG, ~0x2);

	if (!b43_radio_wait_value(dev, R2059_C3 | R2059_RCAL_STATUS, 1, 1, 100,
				  1000000)) {
		b43err(dev->wl, "Radio 0x2059 rcal timeout\n");
		b43_cal_report(dev, HT_CAL_RCAL_TIMEOUT, 0x2059);
	}

    /* wl reads the code, as brcmsmac's 2057 rcal (status & 0x3e) */
	u16 rccal = b43_radio_read(dev, R2059_C3 | R2059_RCAL_STATUS);

	if (b43_cal_on(dev)) {
		B43_CAL_PEEK(dev, 1);
		b43_cal_report(dev, HT_CAL_RCAL_STATUS, rccal);
		B43_CAL_PEEK(dev, 0);
	}

	/* Disable */
	b43_radio_mask(dev, R2059_C3 | R2059_RCAL_CONFIG, ~0x1);

	b43_radio_set(dev, 0xa, 0x60);
}

/* Calibrate the internal RC oscillator? */
static void b43_radio_2057_rccal(struct b43_wldev *dev)
{
	static const u16 radio_values[3][2] = {
		{ 0x61, 0xE9 }, { 0x69, 0xD5 }, { 0x73, 0x99 },
	};
	int i;

	b43_cal_begin(dev, B43_CAL_RCCAL);
	for (i = 0; i < 3; i++) {
		b43_radio_write(dev, R2059_RCCAL_MASTER, radio_values[i][0]);
		b43_radio_write(dev, R2059_RCCAL_X1, 0x6E);
		b43_radio_write(dev, R2059_RCCAL_TRC0, radio_values[i][1]);

		/* Start */
		b43_radio_write(dev, R2059_RCCAL_START_R1_Q1_P1, 0x55);

		/* Wait */
		if (!b43_radio_wait_value(dev, R2059_RCCAL_DONE_OSCCAP, 2, 2,
					  500, 5000000)) {
			b43err(dev->wl, "Radio 0x2059 rccal timeout\n");
			b43_cal_report(dev, HT_CAL_RCCAL_TIMEOUT, i);
		}

		/* Stop */
		b43_radio_write(dev, R2059_RCCAL_START_R1_Q1_P1, 0x15);
	}

	b43_radio_mask(dev, R2059_RCCAL_MASTER, ~0x1);
	if (b43_cal_on(dev)) {
		B43_CAL_PEEK(dev, 1);
		b43_cal_report(dev, HT_CAL_RCCAL_DONE,
			       b43_radio_read(dev, R2059_RCCAL_DONE_OSCCAP));
		B43_CAL_PEEK(dev, 0);
	}
}

static void b43_radio_2059_init_pre(struct b43_wldev *dev)
{
	b43_phy_mask(dev, B43_PHY_HT_RF_CTL_CMD, ~B43_PHY_HT_RF_CTL_CMD_CHIP0_PU);
	b43_phy_set(dev, B43_PHY_HT_RF_CTL_CMD, B43_PHY_HT_RF_CTL_CMD_FORCE);
	b43_phy_mask(dev, B43_PHY_HT_RF_CTL_CMD, ~B43_PHY_HT_RF_CTL_CMD_FORCE);
	b43_phy_set(dev, B43_PHY_HT_RF_CTL_CMD, B43_PHY_HT_RF_CTL_CMD_CHIP0_PU);
}

/*
 * What wl does after the RC calibration: the results in 0x14c-0x14e go to
 * 0x0c2, 0x0c3 and 0x0a1 of every core, with constants in between. A later
 * init writes the same results without calibrating again.
 */
static void b43_radio_2059_rccal_apply(struct b43_wldev *dev)
{
	u16 *res = dev->phy.ht->rccal;

	b43_radio_write(dev, 0x00a, 0x66);
	b43_radio_write(dev, 0x183, 0x40);
	b43_radio_write(dev, R2059_ALL | 0x0a1, res[2]);
	b43_radio_write(dev, R2059_ALL | 0x18d, 0x40);
	b43_radio_write(dev, R2059_ALL | 0x14f, 0x3);
	b43_radio_write(dev, R2059_ALL | 0x0c2, res[0]);
	b43_radio_write(dev, R2059_ALL | 0x0c3, res[1]);
}

static void b43_radio_2059_init(struct b43_wldev *dev)
{
	static const u16 routing[] = { R2059_C1, R2059_C2, R2059_C3 };
	int i;

	/* Prepare (reset?) radio */
	b43_radio_2059_init_pre(dev);

	/*
	 * Between two of these wl writes 8 to 0x39 of each core through the
	 * other radio interface, the core in bits 12-13. Which register that
	 * is, is not known.
	 */
	for (i = 0; i < ARRAY_SIZE(routing); i++) {
		b43_write16(dev, B43_MMIO_RADIO_CONTROL, i << 12 | 0x39);
		b43_read16(dev, B43_MMIO_RADIO_CONTROL);
		b43_write16(dev, B43_MMIO_RADIO_DATA_LOW, 0x8);
	}
	b43_radio_2059_init_pre(dev);

	r2059_upload_inittabs(dev);

	for (i = 0; i < ARRAY_SIZE(routing); i++)
		b43_radio_set(dev, routing[i] | 0x146, 0x3);

	/* Post init starts below */

	b43_radio_set(dev, R2059_RFPLL_MISC_CAL_RESETN, 0x0078);
	b43_radio_set(dev, R2059_XTAL_CONFIG2, 0x0080);
	fsleep(2000);
	b43_radio_mask(dev, R2059_RFPLL_MISC_CAL_RESETN, ~0x0078);
	b43_radio_mask(dev, R2059_XTAL_CONFIG2, ~0x0080);

	if (dev->phy.do_full_init) {
		b43_radio_2059_rcal(dev);
		b43_radio_2057_rccal(dev);
		for (i = 0; i < 3; i++)
			dev->phy.ht->rccal[i] = b43_radio_read(dev, 0x14c + i);
	}
	b43_radio_2059_rccal_apply(dev);

	b43_radio_mask(dev, R2059_RFPLL_MASTER, ~0x0008);
}

/**************************************************
 * RF
 **************************************************/

static void b43_phy_ht_force_rf_sequence(struct b43_wldev *dev, u16 rf_seq)
{
	u16 st;

	u16 save_seq_mode = b43_phy_read(dev, B43_PHY_HT_RF_SEQ_MODE);
	b43_phy_set(dev, B43_PHY_HT_RF_SEQ_MODE, 0x3);

	b43_phy_set(dev, B43_PHY_HT_RF_SEQ_TRIG, rf_seq);
	if (read_poll_timeout(b43_phy_read, st, !(st & rf_seq),
			      1000, 200 * USEC_PER_MSEC, false,
			      dev, B43_PHY_HT_RF_SEQ_STATUS))
		b43err(dev->wl, "Forcing RF sequence timeout\n");

	b43_phy_write(dev, B43_PHY_HT_RF_SEQ_MODE, save_seq_mode);
}

/**************************************************
 * Various PHY ops
 **************************************************/

static u16 b43_phy_ht_classifier(struct b43_wldev *dev, u16 mask, u16 val)
{
	u16 tmp;
	u16 allowed = B43_PHY_HT_CLASS_CTL_CCK_EN |
		      B43_PHY_HT_CLASS_CTL_OFDM_EN |
		      B43_PHY_HT_CLASS_CTL_WAITED_EN;

	tmp = b43_phy_read(dev, B43_PHY_HT_CLASS_CTL);
	tmp &= allowed;
	tmp &= ~mask;
	tmp |= (val & mask);
	b43_phy_maskset(dev, B43_PHY_HT_CLASS_CTL, ~allowed, tmp);

	return tmp;
}

/* Turn CCK (802.11b) reception on or off, also for later PHY inits */
void b43_phy_ht_set_cck_rx(struct b43_wldev *dev, bool on)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;

	if (phy_ht->cck_rx_off == !on)
		return;
	phy_ht->cck_rx_off = !on;
	if (b43_current_band(dev->wl) == NL80211_BAND_2GHZ)
		b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN,
				      on ? B43_PHY_HT_CLASS_CTL_CCK_EN : 0);
	b43dbg(dev->wl, "HT-PHY: CCK reception %s\n", str_on_off(on));
}

static void b43_phy_ht_reset_cca(struct b43_wldev *dev)
{
	u16 bbcfg;

	b43_phy_force_clock(dev, true);
	bbcfg = b43_phy_read(dev, B43_PHY_HT_BBCFG);
	b43_phy_write(dev, B43_PHY_HT_BBCFG, bbcfg | B43_PHY_HT_BBCFG_RSTCCA);
	udelay(1);
	b43_phy_write(dev, B43_PHY_HT_BBCFG, bbcfg & ~B43_PHY_HT_BBCFG_RSTCCA);
	b43_phy_force_clock(dev, false);

	b43_phy_ht_force_rf_sequence(dev, B43_PHY_HT_RF_SEQ_TRIG_RST2RX);
}

/* Rows 2, 1 and 3 of the N-PHY's tbl_tx_filter_coef_rev4 */
static void b43_phy_ht_tx_dig_filters(struct b43_wldev *dev)
{
	static const u16 offset[] = { 0x2ca, 0x195, 0x186 };
	static const s16 filter[3][15] = {
		{ -360, 164, -376, 164, -1533, 576, 308, -314, 308,
		  121, -73, 121, 91, 124, 91 },
		{ -77, 20, -98, 49, -93, 60, 56, 111, 56,
		  26, -5, 26, 34, -32, 34 },
		{ -295, 200, -363, 142, -1391, 826, 151, 301, 151,
		  151, 301, 151, 602, -752, 602 },
	};
	int i, j;

	for (i = 0; i < ARRAY_SIZE(offset); i++)
		for (j = 0; j < 15; j++)
			b43_phy_write(dev, offset[i] + j, filter[i][j]);
}

static void b43_phy_ht_zero_extg(struct b43_wldev *dev)
{
	u8 i, j;
	static const u16 base[] = { 0x40, 0x60, 0x80 };

	for (i = 0; i < ARRAY_SIZE(base); i++) {
		for (j = 0; j < 4; j++)
			b43_phy_write(dev, B43_PHY_EXTG(base[i] + j), 0);
	}

	for (i = 0; i < ARRAY_SIZE(base); i++)
		b43_phy_write(dev, B43_PHY_EXTG(base[i] + 0xc), 0);
}

/* Some unknown AFE (Analog Frondned) op */
static void b43_phy_ht_afe_unk1(struct b43_wldev *dev)
{
	u8 i;

	static const u16 ctl_regs[3][2] = {
		{ B43_PHY_HT_AFE_C1_OVER, B43_PHY_HT_AFE_C1 },
		{ B43_PHY_HT_AFE_C2_OVER, B43_PHY_HT_AFE_C2 },
		{ B43_PHY_HT_AFE_C3_OVER, B43_PHY_HT_AFE_C3},
	};

	for (i = 0; i < 3; i++) {
		b43_phy_set(dev, ctl_regs[i][1], 0x4);
		b43_phy_set(dev, ctl_regs[i][0], 0x4);
		if (b43_is_40mhz(dev))
			b43_phy_mask(dev, ctl_regs[i][1], ~0x1);
		else
			b43_phy_set(dev, ctl_regs[i][1], 0x1);
		b43_phy_set(dev, ctl_regs[i][0], 0x1);
		b43_httab_write(dev, B43_HTTAB16(8, 4 + (i * 0x10)),
				b43_is_40mhz(dev) ? 0xfc60 : 0xa840);
		b43_httab_write(dev, B43_HTTAB16(8, 5 + (i * 0x10)),
				b43_is_40mhz(dev) ? 0xc : 0x8);
		b43_phy_mask(dev, ctl_regs[i][0], ~0x4);
	}
}

static void b43_phy_ht_read_clip_detection(struct b43_wldev *dev, u16 *clip_st)
{
	clip_st[0] = b43_phy_read(dev, B43_PHY_HT_C1_CLIP1THRES);
	clip_st[1] = b43_phy_read(dev, B43_PHY_HT_C2_CLIP1THRES);
	clip_st[2] = b43_phy_read(dev, B43_PHY_HT_C3_CLIP1THRES);
}

static void b43_phy_ht_write_clip_detection(struct b43_wldev *dev,
					    const u16 *clip_st)
{
	b43_phy_write(dev, B43_PHY_HT_C1_CLIP1THRES, clip_st[0]);
	b43_phy_write(dev, B43_PHY_HT_C2_CLIP1THRES, clip_st[1]);
	b43_phy_write(dev, B43_PHY_HT_C3_CLIP1THRES, clip_st[2]);
}

static void b43_phy_ht_bphy_init(struct b43_wldev *dev)
{
	unsigned int i;
	u16 val;

	val = 0x1E1F;
	for (i = 0; i < 16; i++) {
		b43_phy_write(dev, B43_PHY_N_BMODE(0x88 + i), val);
		val -= 0x202;
	}
	val = 0x3E3F;
	for (i = 0; i < 16; i++) {
		b43_phy_write(dev, B43_PHY_N_BMODE(0x98 + i), val);
		val -= 0x202;
	}
	b43_phy_write(dev, B43_PHY_N_BMODE(0x38), 0x668);
}

static void b43_phy_ht_bphy_reset(struct b43_wldev *dev, bool reset)
{
	u16 tmp;

	tmp = b43_read16(dev, B43_MMIO_PSM_PHY_HDR);
	b43_write16(dev, B43_MMIO_PSM_PHY_HDR,
		    tmp | B43_PSM_HDR_MAC_PHY_FORCE_CLK);

	/* Put BPHY in or take it out of the reset */
	if (reset)
		b43_phy_set(dev, B43_PHY_B_BBCFG,
			    B43_PHY_B_BBCFG_RSTCCA | B43_PHY_B_BBCFG_RSTRX);
	else
		b43_phy_mask(dev, B43_PHY_B_BBCFG,
			     0xffff & ~(B43_PHY_B_BBCFG_RSTCCA |
					B43_PHY_B_BBCFG_RSTRX));

	b43_write16(dev, B43_MMIO_PSM_PHY_HDR, tmp);
}

/**************************************************
 * Samples
 **************************************************/

/*
 * The RX cores as wl sets them when rxchain leaves a core out: in RX_CORES
 * and the RF sequence's cores, then a reset to RX with the PHY kept in
 * carrier search (classifier and clip detection off) while a sample plays.
 * The RF sequence's TX cores and bits 2:0 get back their values, the
 * sample registers theirs.
 */
static void b43_phy_ht_set_rx_cores(struct b43_wldev *dev, u8 rx, u8 tx)
{
	static const u16 clip_off[3] = { 0xffff, 0xffff, 0xffff };
	u16 core, seq_mode, dep, loop, wait, cmd, cls, clip[3];
	int i;

	core = b43_phy_read(dev, B43_PHY_HT_RF_SEQ_CORE);
	seq_mode = b43_phy_read(dev, B43_PHY_HT_RF_SEQ_MODE);
	dep = b43_phy_read(dev, B43_PHY_HT_SAMP_DEP_CNT);
	loop = b43_phy_read(dev, B43_PHY_HT_SAMP_LOOP_CNT);
	wait = b43_phy_read(dev, B43_PHY_HT_SAMP_WAIT_CNT);
	cmd = b43_phy_read(dev, B43_PHY_HT_SAMP_CMD);

	b43_phy_maskset(dev, B43_PHY_HT_RX_CORES, ~0x0007, rx);
	b43_phy_maskset(dev, B43_PHY_HT_RF_SEQ_CORE, ~0x0070, rx << 4);
	b43_phy_maskset(dev, B43_PHY_HT_RF_SEQ_CORE, ~0x7000, tx << 12);
	b43_phy_mask(dev, B43_PHY_HT_RF_SEQ_CORE, ~0x0007);
	b43_phy_set(dev, B43_PHY_HT_RF_SEQ_MODE,
		    B43_PHY_HT_RF_SEQ_MODE_CA_OVER);

	cls = b43_phy_ht_classifier(dev, 0, 0);
	b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN |
			      B43_PHY_HT_CLASS_CTL_OFDM_EN, 0);
	b43_phy_ht_read_clip_detection(dev, clip);
	b43_phy_ht_write_clip_detection(dev, clip_off);
	b43_phy_ht_reset_cca(dev);

	b43_phy_write(dev, B43_PHY_HT_SAMP_DEP_CNT, 0);
	b43_phy_write(dev, B43_PHY_HT_SAMP_LOOP_CNT, 0xffff);
	b43_phy_write(dev, B43_PHY_HT_SAMP_WAIT_CNT, 0);
	b43_phy_mask(dev, B43_PHY_HT_SAMP_CMD, ~0x0008);
	b43_phy_set(dev, B43_PHY_HT_SAMP_CMD, 0x0001);
	for (i = 0; i < 100; i++) {
		if (!(b43_phy_read(dev, B43_PHY_HT_RF_SEQ_STATUS) & 1))
			break;
		udelay(10);
	}

	b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN |
			      B43_PHY_HT_CLASS_CTL_OFDM_EN, cls);
	b43_phy_ht_write_clip_detection(dev, clip);
	b43_phy_set(dev, B43_PHY_HT_SAMP_CMD, B43_PHY_HT_SAMP_CMD_STOP);

	b43_phy_maskset(dev, B43_PHY_HT_RF_SEQ_CORE, ~0x7000, core & 0x7000);
	b43_phy_maskset(dev, B43_PHY_HT_RF_SEQ_CORE, ~0x0007, core & 0x0007);
	b43_phy_write(dev, B43_PHY_HT_RF_SEQ_MODE, seq_mode);
	b43_phy_write(dev, B43_PHY_HT_SAMP_DEP_CNT, dep);
	b43_phy_write(dev, B43_PHY_HT_SAMP_LOOP_CNT, loop);
	b43_phy_write(dev, B43_PHY_HT_SAMP_WAIT_CNT, wait);
	b43_phy_write(dev, B43_PHY_HT_SAMP_CMD, cmd);
}

static void b43_phy_ht_stop_playback(struct b43_wldev *dev)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	u16 tmp;
	int i;

	tmp = b43_phy_read(dev, B43_PHY_HT_SAMP_STAT);
	if (tmp & 0x1)
		b43_phy_set(dev, B43_PHY_HT_SAMP_CMD, B43_PHY_HT_SAMP_CMD_STOP);
	else if (tmp & 0x2)
		b43_phy_mask(dev, B43_PHY_HT_IQLOCAL_CMDGCTL, 0x7FFF);

	b43_phy_mask(dev, B43_PHY_HT_SAMP_CMD, ~0x0004);

	for (i = 0; i < 3; i++) {
		if (phy_ht->bb_mult_save[i] >= 0) {
			b43_httab_write(dev, B43_HTTAB16(13, 0x63 + i * 4),
					phy_ht->bb_mult_save[i]);
			b43_httab_write(dev, B43_HTTAB16(13, 0x73 + i * 4),
					phy_ht->bb_mult_save[i]);
			phy_ht->bb_mult_save[i] = -1;
		}
	}
}

static void b43_phy_ht_save_bb_mult(struct b43_wldev *dev)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	int i;

	for (i = 0; i < 3; i++)
		if (phy_ht->bb_mult_save[i] < 0)
			phy_ht->bb_mult_save[i] =
				b43_httab_read(dev, B43_HTTAB16(13, 0x63 + i * 4));
}

static void b43_phy_ht_run_samples(struct b43_wldev *dev, u16 samps, u16 loops,
				   u16 wait, bool iqmode)
{
	u16 save_seq_mode;
	u16 st;

	b43_phy_ht_save_bb_mult(dev);
	b43_phy_ht_reset_cca(dev);

	b43_phy_write(dev, B43_PHY_HT_SAMP_DEP_CNT, samps - 1);
	if (loops != 0xFFFF)
		loops--;
	b43_phy_write(dev, B43_PHY_HT_SAMP_LOOP_CNT, loops);
	b43_phy_write(dev, B43_PHY_HT_SAMP_WAIT_CNT, wait);

	save_seq_mode = b43_phy_read(dev, B43_PHY_HT_RF_SEQ_MODE);
	b43_phy_set(dev, B43_PHY_HT_RF_SEQ_MODE,
		    B43_PHY_HT_RF_SEQ_MODE_CA_OVER);

	b43_phy_mask(dev, B43_PHY_HT_SAMP_CMD, ~0x0004);
	b43_phy_mask(dev, B43_PHY_HT_SAMP_CMD, ~0x0001);
	b43_phy_mask(dev, B43_PHY_HT_IQLOCAL_CMDGCTL, 0x3fff);
	if (iqmode)
		b43_phy_set(dev, B43_PHY_HT_IQLOCAL_CMDGCTL, 0x8000);
	else
		b43_phy_set(dev, B43_PHY_HT_SAMP_CMD, 0x1);

	if (read_poll_timeout_atomic(b43_phy_read, st, !(st & 1), 10, 1000,
				     false, dev, B43_PHY_HT_RF_SEQ_STATUS))
		b43err(dev->wl, "run samples timeout\n");

	b43_phy_write(dev, B43_PHY_HT_RF_SEQ_MODE, save_seq_mode);
}

/**************************************************
 * RSSI
 **************************************************/

static void b43_phy_ht_rssi_select(struct b43_wldev *dev, u8 core_sel,
				   enum ht_rssi_type rssi_type)
{
	static const u16 ctl_regs[3][2] = {
		{ B43_PHY_HT_AFE_C1, B43_PHY_HT_AFE_C1_OVER, },
		{ B43_PHY_HT_AFE_C2, B43_PHY_HT_AFE_C2_OVER, },
		{ B43_PHY_HT_AFE_C3, B43_PHY_HT_AFE_C3_OVER, },
	};
	static const u16 radio_r[] = { R2059_C1, R2059_C2, R2059_C3, };
	int core;

	if (core_sel == 0) {
		b43err(dev->wl, "RSSI selection for core off not implemented yet\n");
	} else {
		for (core = 0; core < 3; core++) {
			/* Check if caller requested a one specific core */
			if ((core_sel == 1 && core != 0) ||
			    (core_sel == 2 && core != 1) ||
			    (core_sel == 3 && core != 2))
				continue;

			switch (rssi_type) {
			case HT_RSSI_TSSI_2G:
				b43_phy_set(dev, ctl_regs[core][0], 0x3 << 8);
				b43_phy_set(dev, ctl_regs[core][0], 0x3 << 10);
				b43_phy_set(dev, ctl_regs[core][1], BIT(9));
				b43_phy_set(dev, ctl_regs[core][1], BIT(10));

				b43_radio_set(dev, R2059_C3 | 0xbf, 0x1);
				b43_radio_write(dev, radio_r[core] | 0x159,
						0x11);
				break;
			default:
				b43err(dev->wl, "RSSI selection for type %d not implemented yet\n",
				       rssi_type);
			}
		}
	}
}

static void b43_phy_ht_poll_rssi(struct b43_wldev *dev, enum ht_rssi_type type,
				 s32 *buf, u8 nsamp)
{
	u16 phy_regs_values[12];
	static const u16 phy_regs_to_save[] = {
		B43_PHY_HT_AFE_C1, B43_PHY_HT_AFE_C1_OVER,
		0x848, 0x841,
		B43_PHY_HT_AFE_C2, B43_PHY_HT_AFE_C2_OVER,
		0x868, 0x861,
		B43_PHY_HT_AFE_C3, B43_PHY_HT_AFE_C3_OVER,
		0x888, 0x881,
	};
	u16 tmp[3];
	int i;

	for (i = 0; i < 12; i++)
		phy_regs_values[i] = b43_phy_read(dev, phy_regs_to_save[i]);

	b43_phy_ht_rssi_select(dev, 5, type);

	for (i = 0; i < 6; i++)
		buf[i] = 0;

	for (i = 0; i < nsamp; i++) {
		tmp[0] = b43_phy_read(dev, B43_PHY_HT_RSSI_C1);
		tmp[1] = b43_phy_read(dev, B43_PHY_HT_RSSI_C2);
		tmp[2] = b43_phy_read(dev, B43_PHY_HT_RSSI_C3);

		buf[0] += ((s8)((tmp[0] & 0x3F) << 2)) >> 2;
		buf[1] += ((s8)(((tmp[0] >> 8) & 0x3F) << 2)) >> 2;
		buf[2] += ((s8)((tmp[1] & 0x3F) << 2)) >> 2;
		buf[3] += ((s8)(((tmp[1] >> 8) & 0x3F) << 2)) >> 2;
		buf[4] += ((s8)((tmp[2] & 0x3F) << 2)) >> 2;
		buf[5] += ((s8)(((tmp[2] >> 8) & 0x3F) << 2)) >> 2;
	}

	for (i = 0; i < 12; i++)
		b43_phy_write(dev, phy_regs_to_save[i], phy_regs_values[i]);
}

/**************************************************
 * Tx/Rx
 **************************************************/

static void b43_phy_ht_tx_gain_fix(struct b43_wldev *dev, u8 idx)
{
	int i;

	/*
	 * wl keeps the last index it fixed and takes it again at the next
	 * fix: 40 until the RX calibration fixes its own, then that one.
	 */
	dev->phy.ht->tx_gain_idx = idx;
	for (i = 0; i < 3; i++) {
		u32 tmp = b43_httab_read(dev, B43_HTTAB32(26, 0xc0 + idx));

		b43_phy_mask(dev, B43_PHY_EXTG(0x108), ~(0x7 << (i * 4)));

		b43_httab_write(dev, B43_HTTAB16(7, 0x110 + i), tmp >> 16);
		b43_httab_write(dev, B43_HTTAB8(13, 0x63 + (i * 4)),
				tmp & 0xFF);
		b43_httab_write(dev, B43_HTTAB8(13, 0x73 + (i * 4)),
				tmp & 0xFF);
	}
}

static void b43_phy_ht_tx_power_fix(struct b43_wldev *dev)
{
	b43_phy_ht_tx_gain_fix(dev, dev->phy.ht->tx_gain_idx);
}

static void b43_phy_ht_tx_power_ctl(struct b43_wldev *dev, bool enable)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	u16 en_bits = B43_PHY_HT_TXPCTL_CMD_C1_COEFF |
		      B43_PHY_HT_TXPCTL_CMD_C1_HWPCTLEN |
		      B43_PHY_HT_TXPCTL_CMD_C1_PCTLEN;
	static const u16 cmd_regs[3] = { B43_PHY_HT_TXPCTL_CMD_C1,
					 B43_PHY_HT_TXPCTL_CMD_C2,
					 B43_PHY_HT_TXPCTL_CMD_C3 };
	static const u16 status_regs[3] = { B43_PHY_HT_TX_PCTL_STATUS_C1,
					    B43_PHY_HT_TX_PCTL_STATUS_C2,
					    B43_PHY_HT_TX_PCTL_STATUS_C3 };
	int i;

	if (!enable) {
		if (b43_phy_read(dev, B43_PHY_HT_TXPCTL_CMD_C1) & en_bits) {
			/* We disable enabled TX pwr ctl, save it's state */
			for (i = 0; i < 3; i++)
				phy_ht->tx_pwr_idx[i] =
					(b43_phy_read(dev, status_regs[i]) >> 8) &
					B43_PHY_HT_TXPCTL_CMD_C1_INIT;
		}
		b43_phy_mask(dev, B43_PHY_HT_TXPCTL_CMD_C1, 0xffff & ~en_bits);
	} else {
		b43_phy_set(dev, B43_PHY_HT_TXPCTL_CMD_C1, en_bits);

		/* Once: a later enable leaves the index to the hardware */
		for (i = 0; i < 3; i++) {
			if (phy_ht->tx_pwr_idx[i] <=
			    B43_PHY_HT_TXPCTL_CMD_C1_INIT)
				b43_phy_maskset(dev, cmd_regs[i],
						~B43_PHY_HT_TXPCTL_CMD_C1_INIT,
						phy_ht->tx_pwr_idx[i]);
			phy_ht->tx_pwr_idx[i] = B43_PHY_HT_TXPCTL_CMD_C1_INIT + 1;
		}
	}

	phy_ht->tx_pwr_ctl = enable;
}

#define HT_TSSI_DELAY	0x96

static bool b43_phy_ht_tssipos(struct b43_wldev *dev)
{
	const struct ssbn_sprom *sprom = dev->dev->bus_sprom;

	if (b43_current_band(dev->wl) == NL80211_BAND_5GHZ)
		return sprom->fem.ghz5.tssipos;
	return sprom->fem.ghz2.tssipos;
}

/*
 * wl's vmid search: after the first measurement a core reading -32 goes
 * 0x20 down and all are measured again, then up to four times every core
 * not reading -30 moves k * (idle + 30), its step wrapping at 8 bits as
 * wl's, and all are measured again; the search ends early once every core
 * reads -30. k, in 1/256, differs on core 2, whose starting vmid and gain
 * do (wl on the QEMU board, the TSSI poll's reads set).
 */
static void b43_phy_ht_tssi_vmid_search(struct b43_wldev *dev, u16 *vmid,
					s32 *buf, u8 nsamp)
{
	static const u16 k[3] = { 1169, 1081, 1169 };
	bool moved = false;
	int core, i, idle;

	for (core = 0; core < 3; core++) {
		if (buf[2 * core] / nsamp != -32)
			continue;
		vmid[core] -= 0x20;
		b43_httab_write(dev, B43_HTTAB16(8, 0x0b + core * 0x10),
				vmid[core]);
		moved = true;
	}
	if (moved) {
		udelay(20);
		b43_phy_ht_poll_rssi(dev, HT_RSSI_TSSI_2G, buf, nsamp);
	}
	for (i = 0; i < 4; i++) {
		moved = false;
		for (core = 0; core < 3; core++) {
			idle = buf[2 * core] / nsamp;
			if (idle == -30)
				continue;
			vmid[core] += (s8)DIV_ROUND_CLOSEST((idle + 30) * k[core],
							    256);
			b43_httab_write(dev, B43_HTTAB16(8, 0x0b + core * 0x10),
					vmid[core]);
			moved = true;
		}
		if (!moved)
			break;
		udelay(20);
		b43_phy_ht_poll_rssi(dev, HT_RSSI_TSSI_2G, buf, nsamp);
	}
}

/*
 * The idle TSSI, the TSSI of a silent tone; with @vmid_search moving each
 * core's TSSI vmid in table 8 until it reads -30 on the way, as wl at 5 GHz
 * with power detector range 9 (b43_phy_ht_tssi_vmid_search()).
 */
static void b43_phy_ht_tx_power_ctl_idle_tssi(struct b43_wldev *dev,
					      bool vmid_search)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	static const u16 base[] = { 0x840, 0x860, 0x880 };
	u16 save_regs[3][3];
	u16 clip_state[3];
	static const u16 clip_off[3] = { 0xffff, 0xffff, 0xffff };
	u16 class;
	s32 rssi_buf[6];
	const u8 nsamp = 8;
	int core;

	b43_cal_begin(dev, B43_CAL_IDLE_TSSI);
	for (core = 0; core < 3; core++) {
		save_regs[core][1] = b43_phy_read(dev, base[core] + 6);
		save_regs[core][2] = b43_phy_read(dev, base[core] + 7);
		save_regs[core][0] = b43_phy_read(dev, base[core] + 0);

		b43_phy_write(dev, base[core] + 6, 0);
		b43_phy_mask(dev, base[core] + 7, ~0xF); /* 0xF? Or just 0x6? */
		b43_phy_set(dev, base[core] + 0, 0x0400);
		b43_phy_set(dev, base[core] + 0, 0x1000);
	}
	/* wl reads the vmids and gains back first */
	if (vmid_search) {
		for (core = 0; core < 3; core++) {
			b43_httab_read(dev, B43_HTTAB16(8, 0x0b + core * 0x10));
			b43_httab_read(dev, B43_HTTAB16(8, 0x0f + core * 0x10));
		}
	}

	/* A silent tone: the baseband multipliers at 0 */
	b43_phy_ht_save_bb_mult(dev);
	for (core = 0; core < 3; core++) {
		b43_httab_write(dev, B43_HTTAB16(13, 0x63 + core * 4), 0);
		b43_httab_write(dev, B43_HTTAB16(13, 0x73 + core * 4), 0);
	}
	class = b43_phy_ht_classifier(dev, 0, 0);
	b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN |
				   B43_PHY_HT_CLASS_CTL_OFDM_EN, 0);
	b43_phy_ht_read_clip_detection(dev, clip_state);
	b43_phy_ht_write_clip_detection(dev, clip_off);

	b43_phy_ht_run_samples(dev, 1, 0xFFFF, 0, false);

	b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN |
				   B43_PHY_HT_CLASS_CTL_OFDM_EN, class);
	b43_phy_ht_write_clip_detection(dev, clip_state);

	udelay(20);
	b43_phy_ht_poll_rssi(dev, HT_RSSI_TSSI_2G, rssi_buf, nsamp);
	if (vmid_search)
		b43_phy_ht_tssi_vmid_search(dev, phy_ht->tssi_vmid, rssi_buf,
					    nsamp);
	b43_phy_ht_stop_playback(dev);
	b43_phy_ht_reset_cca(dev);
	/* wl reads core 1's vmid here; the TSSI delay does not follow it */
	if (!vmid_search)
		b43_httab_read(dev, B43_HTTAB16(8, 0x1b));

	for (core = 0; core < 3; core++) {
		phy_ht->idle_tssi[core] = (rssi_buf[2 * core] / nsamp) & 0x3f;
		b43_cal_report(dev, HT_CAL_IDLE_TSSI_RSSI, core,
			       rssi_buf[2 * core], rssi_buf[2 * core + 1]);
		b43_cal_report(dev, HT_CAL_IDLE_TSSI, core,
			       phy_ht->idle_tssi[core]);
	}

	for (core = 0; core < 3; core++) {
		b43_phy_write(dev, base[core] + 0, save_regs[core][0]);
		b43_phy_write(dev, base[core] + 6, save_regs[core][1]);
		b43_phy_write(dev, base[core] + 7, save_regs[core][2]);
	}
}

/*
 * Table 8's TSSI vmid and gain per core by the band's power detector range,
 * as wl writes them, the first row any other range's; the 5 GHz rows from
 * channel 36. From range 9's at 5 GHz wl searches the vmid
 * (b43_phy_ht_tx_power_ctl_idle_tssi()) and sets the idle TSSI it measured.
 */
struct b43_phy_ht_tssi_aux {
	u8 pdet_range;
	u16 vmid[3];
	u16 gain[3];
};

static const struct b43_phy_ht_tssi_aux b43_phy_ht_tssi_aux_2g[] = {
	{ 0,  { 0x96, 0x96, 0x96 }, { 0, 0, 0 } },
	{ 5,  { 0x96, 0x5a, 0x96 }, { 0, 2, 0 } },
	{ 9,  { 0x68, 0x70, 0x68 }, { 3, 2, 3 } },
	{ 10, { 0x68, 0x68, 0x68 }, { 3, 3, 3 } },
	{ 13, { 0x32, 0x32, 0x32 }, { 0, 0, 0 } },
};

static const struct b43_phy_ht_tssi_aux b43_phy_ht_tssi_aux_5g[] = {
	{ 0,  { 0x91, 0x91, 0x91 }, { 0, 0, 0 } },
	{ 5,  { 0x91, 0x15c, 0x91 }, { 0, 5, 0 } },
	{ 6,  { 0x15, 0x15, 0x15 }, { 6, 6, 6 } },
	{ 7,  { 0x80, 0x80, 0x80 }, { 0, 0, 0 } },
	{ 8,  { 0x72, 0x72, 0x72 }, { 0, 0, 0 } },
	{ 9,  { 0x60, 0x68, 0x60 }, { 4, 5, 4 } },
	{ 10, { 0x60, 0x60, 0x60 }, { 4, 4, 4 } },
	{ 11, { 0x60, 0x60, 0x60 }, { 4, 4, 4 } },
	{ 12, { 0x46, 0x46, 0x46 }, { 2, 2, 2 } },
};

/*
 * Whether wl searches the vmids: at 5 GHz with power detector range 9,
 * after setting the range's (b43_phy_ht_tssi_aux_write()) and instead of
 * the idle TSSI measurement of the PHY init and of each calibration pass,
 * which go on from where the search left them.
 */
static bool b43_phy_ht_tssi_searched(struct b43_wldev *dev)
{
	return b43_current_band(dev->wl) == NL80211_BAND_5GHZ &&
	       dev->dev->bus_sprom->fem.ghz5.pdet_range == 9;
}

static void b43_phy_ht_tssi_aux_write(struct b43_wldev *dev)
{
	const struct ssbn_sprom *sprom = dev->dev->bus_sprom;
	bool ghz5 = b43_current_band(dev->wl) == NL80211_BAND_5GHZ;
	const struct b43_phy_ht_tssi_aux *t = ghz5 ? b43_phy_ht_tssi_aux_5g :
						     b43_phy_ht_tssi_aux_2g;
	unsigned int n = ghz5 ? ARRAY_SIZE(b43_phy_ht_tssi_aux_5g) :
				ARRAY_SIZE(b43_phy_ht_tssi_aux_2g);
	u8 range = ghz5 ? sprom->fem.ghz5.pdet_range :
			  sprom->fem.ghz2.pdet_range;
	const u16 *vmid = t[0].vmid, *gain = t[0].gain;
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	const u8 *idle = phy_ht->idle_tssi;
	int i, c;

	for (i = 1; i < n; i++) {
		if (t[i].pdet_range == range) {
			vmid = t[i].vmid;
			gain = t[i].gain;
		}
	}
	for (c = 0; c < 3; c++) {
		b43_httab_write(dev, B43_HTTAB16(8, 0x0b + c * 0x10), vmid[c]);
		b43_httab_write(dev, B43_HTTAB16(8, 0x0f + c * 0x10), gain[c]);
		phy_ht->tssi_vmid[c] = vmid[c];
	}
	if (!b43_phy_ht_tssi_searched(dev))
		return;
	b43_phy_ht_tx_power_ctl_idle_tssi(dev, true);
	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_IDLE_TSSI,
			~B43_PHY_HT_TXPCTL_IDLE_TSSI_C1,
			idle[0] << B43_PHY_HT_TXPCTL_IDLE_TSSI_C1_SHIFT);
	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_IDLE_TSSI,
			~B43_PHY_HT_TXPCTL_IDLE_TSSI_C2,
			idle[1] << B43_PHY_HT_TXPCTL_IDLE_TSSI_C2_SHIFT);
	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_IDLE_TSSI2,
			~B43_PHY_HT_TXPCTL_IDLE_TSSI2_C3,
			idle[2] << B43_PHY_HT_TXPCTL_IDLE_TSSI2_C3_SHIFT);
}

static void b43_phy_ht_tssi_setup(struct b43_wldev *dev)
{
	static const u16 routing[] = { R2059_C1, R2059_C2, R2059_C3, };
	int core;

	/* 0x159 is probably TX_SSI_MUX or TSSIG (by comparing to N-PHY) */
	for (core = 0; core < 3; core++) {
		b43_radio_set(dev, 0x8bf, 0x1);
		b43_radio_write(dev, routing[core] | 0x0159, 0x0011);
	}
}

static void b43_phy_ht_tx_power_ctl_setup(struct b43_wldev *dev)
{
	static const u16 cmd_regs[3] = { B43_PHY_HT_TXPCTL_CMD_C1,
					 B43_PHY_HT_TXPCTL_CMD_C2,
					 B43_PHY_HT_TXPCTL_CMD_C3 };
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	struct ssbn_sprom *sprom = dev->dev->bus_sprom;

	u8 *idle = phy_ht->idle_tssi;
	u8 target[3];
	s16 a1[3], b0[3], b1[3];
	enum b43_band band;
	int i, c;

	if (b43_ppr_band(dev->phy.chandef->chan, &band)) {
		for (c = 0; c < 3; c++) {
			const u16 *pa = b43_ppr_sprom_r8_pa(sprom, c, band);

			a1[c] = pa[0];
			b0[c] = pa[1];
			b1[c] = pa[2];
		}
	} else {
		a1[0] = a1[1] = a1[2] = -424;
		b0[0] = b0[1] = b0[2] = 5612;
		b1[0] = b1[1] = b1[2] = -1393;
	}
	/* Until the first recalculation, the chain's floor, as wl */
	for (c = 0; c < 3; c++)
		target[c] = phy_ht->tx_pwr_target[c] ?: INT_TO_Q52(8);

	b43_cal_begin(dev, B43_CAL_TXPWR);
	for (c = 0; c < 3; c++)
		b43_cal_report(dev, HT_CAL_TXPWR, c, target[c], a1[c], b0[c],
			       b1[c]);

	b43_phy_set(dev, B43_PHY_HT_TSSIMODE, B43_PHY_HT_TSSIMODE_EN);
	b43_phy_mask(dev, B43_PHY_HT_TXPCTL_CMD_C1,
		     ~B43_PHY_HT_TXPCTL_CMD_C1_PCTLEN & 0xFFFF);

	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_IDLE_TSSI, ~0x4000,
			b43_phy_ht_tssipos(dev) ? 0x4000 : 0);

	/*
	 * The initial index, at 5 GHz then 0x20, as wl 7.14 on the QEMU board
	 * and 6.30 on the Apple card
	 */
	for (c = 0; c < 3; c++) {
		b43_phy_maskset(dev, cmd_regs[c],
				~B43_PHY_HT_TXPCTL_CMD_C1_INIT, 0x19);
		if (b43_current_band(dev->wl) == NL80211_BAND_5GHZ)
			b43_phy_maskset(dev, cmd_regs[c],
					~B43_PHY_HT_TXPCTL_CMD_C1_INIT, 0x20);
	}

	b43_phy_set(dev, B43_PHY_HT_TXPCTL_IDLE_TSSI,
		    B43_PHY_HT_TXPCTL_IDLE_TSSI_BINF);

	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_IDLE_TSSI,
			~B43_PHY_HT_TXPCTL_IDLE_TSSI_C1,
			idle[0] << B43_PHY_HT_TXPCTL_IDLE_TSSI_C1_SHIFT);
	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_IDLE_TSSI,
			~B43_PHY_HT_TXPCTL_IDLE_TSSI_C2,
			idle[1] << B43_PHY_HT_TXPCTL_IDLE_TSSI_C2_SHIFT);
	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_IDLE_TSSI2,
			~B43_PHY_HT_TXPCTL_IDLE_TSSI2_C3,
			idle[2] << B43_PHY_HT_TXPCTL_IDLE_TSSI2_C3_SHIFT);

	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_N, ~B43_PHY_HT_TXPCTL_N_TSSID,
			HT_TSSI_DELAY);
	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_N, ~B43_PHY_HT_TXPCTL_N_NPTIL2,
			FIELD_PREP(B43_PHY_HT_TXPCTL_N_NPTIL2, 0x3));
	b43_phy_mask(dev, B43_PHY_HT_TXPCTL_CMD_C1, ~0x0800);
	b43_phy_mask(dev, B43_PHY_HT_TXPCTL_CMD_C1, ~0x0400);

	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_TARG_PWR,
			~B43_PHY_HT_TXPCTL_TARG_PWR_C1,
			FIELD_PREP(B43_PHY_HT_TXPCTL_TARG_PWR_C1, target[0]));
	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_TARG_PWR,
			~B43_PHY_HT_TXPCTL_TARG_PWR_C2 & 0xFFFF,
			FIELD_PREP(B43_PHY_HT_TXPCTL_TARG_PWR_C2, target[1]));
	b43_phy_maskset(dev, B43_PHY_HT_TXPCTL_TARG_PWR2,
			~B43_PHY_HT_TXPCTL_TARG_PWR2_C3,
			FIELD_PREP(B43_PHY_HT_TXPCTL_TARG_PWR2_C3, target[2]));

	for (c = 0; c < 3; c++) {
		u8 regval[64];

		for (i = 0; i < 64; i++)
			regval[i] = b43_ppr_est_pwr(a1[c], b0[c], b1[c], i);
		b43_httab_write_bulk(dev, B43_HTTAB8(26 + c, 0), 64, regval);
	}
}

/**************************************************
 * Channel switching ops.
 **************************************************/

static void b43_phy_ht_spur_avoid(struct b43_wldev *dev,
				  struct ieee80211_channel *new_channel)
{
	struct bcmn_device *core = dev->dev->bdev;
	int spuravoid = 0;

	/* Check for 13 and 14 is just a guess, we don't have enough logs. */
	if (new_channel->hw_value == 13 || new_channel->hw_value == 14)
		spuravoid = 1;
	bcmn_core_pll_ctl(core, B43_BCMA_CLKCTLST_PHY_PLL_REQ, 0, false);
	bcmn_pmu_spuravoid_pllupdate(&core->bus->drv_cc, spuravoid);
	bcmn_core_pll_ctl(core,
			  B43_BCMA_CLKCTLST_80211_PLL_REQ |
			  B43_BCMA_CLKCTLST_PHY_PLL_REQ,
			  B43_BCMA_CLKCTLST_80211_PLL_ST |
			  B43_BCMA_CLKCTLST_PHY_PLL_ST, false);

	b43_mac_switch_freq(dev, spuravoid);

	b43_wireless_core_phy_pll_reset(dev);

	if (spuravoid)
		b43_phy_set(dev, B43_PHY_HT_BBCFG, B43_PHY_HT_BBCFG_RSTRX);
	else
		b43_phy_mask(dev, B43_PHY_HT_BBCFG,
				~B43_PHY_HT_BBCFG_RSTRX & 0xFFFF);

	b43_phy_ht_reset_cca(dev);
}

/*
 * The gain state wl reads after its gain control setup and writes back,
 * twice, after the PHY init. Of the reads only these values come back;
 * the others are wl's, with no use in b43 yet.
 */
static void b43_phy_ht_gain_state_read(struct b43_wldev *dev,
				       struct b43_phy_ht_gain_state *st)
{
	static const u16 base[3] = { 0x400, 0x440, 0x480 };
	static const u16 routing[3] = { R2059_C1, R2059_C2, R2059_C3 };
	static const u8 regs1[3] = { 0x12, 0x13, 0x0d };
	static const u8 regs2[3] = { 0x16, 0x17, 0x24 };
	static const u16 radio[4] = { 0x0ab, 0x0b0, 0x0b0, 0x0aa };
	u16 buf[4];
	int c, i;

	for (c = 0; c < 3; c++)
		st->r10[c] = b43_phy_read(dev, base[c] + 0x10);
	for (c = 0; c < 3; c++)
		st->r11[c] = b43_phy_read(dev, base[c] + 0x11);
	st->r280 = b43_phy_read(dev, 0x280);
	st->r283 = b43_phy_read(dev, 0x283);
	st->r547 = b43_phy_read(dev, 0x547);
	st->rc33 = b43_phy_read(dev, 0xc33);
	b43_httab_read_bulk(dev, B43_HTTAB16(7, 0x106), 3, st->t7_106);
	for (i = 0; i < 3; i++)
		for (c = 0; c < 3; c++)
			b43_phy_read(dev, base[c] + regs1[i]);
	b43_httab_read_bulk(dev, B43_HTTAB16(4, 0x10), 4, buf);
	b43_httab_read_bulk(dev, B43_HTTAB16(4, 0x50), 4, buf);
	for (i = 0; i < 3; i++)
		for (c = 0; c < 3; c++)
			b43_phy_read(dev, base[c] + regs2[i]);
	for (i = 0; i < 4; i++)
		for (c = 0; c < 3; c++)
			b43_radio_read(dev, routing[c] | radio[i]);
	for (i = 0; i < 8; i++)
		b43_phy_read(dev, 0x228 + i);
}

static void b43_phy_ht_gain_state_write(struct b43_wldev *dev,
					const struct b43_phy_ht_gain_state *st)
{
	static const u16 base[3] = { 0x400, 0x440, 0x480 };
	int c;

	for (c = 0; c < 3; c++)
		b43_phy_write(dev, base[c] + 0x10, st->r10[c]);
	for (c = 0; c < 3; c++)
		b43_phy_write(dev, base[c] + 0x11, st->r11[c]);
	b43_httab_write_bulk(dev, B43_HTTAB16(7, 0x106), 3, st->t7_106);
	b43_phy_maskset(dev, 0x280, 0xff00, st->r280 & 0xff);
	b43_phy_maskset(dev, 0x283, 0xff00, st->r283 & 0xff);
	/* Not at 5 GHz (wl 7.14) */
	if (b43_current_band(dev->wl) == NL80211_BAND_2GHZ)
		b43_phy_write(dev, 0xc33, st->rc33);
	b43_phy_write(dev, 0x547, st->r547);
}

/*
 * The channel type as the PHY tunes it, from the band mac80211 configures:
 * its HT setup, NO_HT or HT20, is one 20 MHz tune, and only HT40's
 * sideband tunes otherwise.
 */
static enum nl80211_channel_type b43_phy_ht_tune_type(struct b43_wldev *dev)
{
	enum nl80211_channel_type type =
		cfg80211_get_chandef_type(&dev->wl->hw->conf.chandef);

	return type == NL80211_CHAN_NO_HT ? NL80211_CHAN_HT20 : type;
}

/*
 * Whether the channel or its type differ from the last init's: wl restores
 * the gain state then (docs/ht-retrace-todo.md, "The hot cycle").
 */
static bool b43_phy_ht_home_changed(struct b43_wldev *dev)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	struct cfg80211_chan_def *chandef = &dev->wl->hw->conf.chandef;

	return phy_ht->home_channel &&
	       (phy_ht->home_channel != chandef->chan->hw_value ||
		phy_ht->home_type != b43_phy_ht_tune_type(dev));
}

/* The RX gain tables of cores 1, 2 and 3 and their gain code tables */
static const u8 b43_phy_ht_lna_tbl[3] = { 0x00, 0x01, 0x28 };
static const u8 b43_phy_ht_lna_code_tbl[3] = { 0x02, 0x03, 0x29 };

/*
 * The RX gain tables of a board without BFL_FEM or BFL_HGPA, per band. wl's values on an Apple BCM4331 card (external LNA and PA),
 * which it writes on every band change; the R6400's (FEM and HGPA boards)
 * give that card's receiver too little gain, at 5 GHz about 30 dB.
 */
static void b43_phy_ht_gain_tables(struct b43_wldev *dev,
				   enum nl80211_band band)
{
	const u8 *gain_tbl = b43_phy_ht_lna_tbl;
	const u8 *code_tbl = b43_phy_ht_lna_code_tbl;
	static const u16 gain[2][3][4] = {
		{ { 0x10, 0x10 }, { 0x0b, 0x11, 0x15, 0x1a },
		  { 0xfd, 0x07, 0x07, 0x07 } },
		{ { 0x0d, 0x0d }, { 0x0e, 0x14, 0x18, 0x1c },
		  { 0xff, 0x07, 0x0b, 0x0b } },
	};
	static const u16 code[2][4] = {
		{ 0, 1, 1, 1 }, { 0, 1, 2, 2 },
	};
	bool ghz5 = band == NL80211_BAND_5GHZ;
	int core, i;

	for (core = 0; core < 3; core++) {
		u8 g = gain_tbl[core], c = code_tbl[core];

		for (i = 0; i < 2; i++)
			b43_httab_write(dev, B43_HTTAB16(g, i),
					gain[ghz5][0][i]);
		for (i = 0; i < 4; i++) {
			b43_httab_write(dev, B43_HTTAB16(g, 0x08 + i),
					gain[ghz5][1][i]);
			b43_httab_write(dev, B43_HTTAB16(g, 0x10 + i),
					gain[ghz5][2][i]);
			b43_httab_write(dev, B43_HTTAB16(c, 0x10 + i),
					code[ghz5][i]);
		}
		for (i = 0; i <= 0xa; i++) {
			if (ghz5) {
				b43_httab_write(dev, B43_HTTAB16(g, 0x20 + i),
						i < 2 ? 0xfa : 0xfd);
				b43_httab_write(dev, B43_HTTAB16(c, 0x20 + i),
						i < 2 ? 1 : 2);
			} else {
				b43_httab_write(dev, B43_HTTAB16(g, 0x20 + i),
						i < 0xa ? 0x00 : 0xfd);
				b43_httab_write(dev, B43_HTTAB16(c, 0x20 + i),
						i < 0xa ? 1 : 2);
			}
		}
	}
}

/* wl's LNA setups, see b43_phy_ht_lna_type() */
enum b43_phy_ht_lna {
	B43_PHY_HT_LNA_ELNA2,
	B43_PHY_HT_LNA_ELNA1,
	B43_PHY_HT_LNA_OTHER,
	B43_PHY_HT_LNA_5G_EXT,
	B43_PHY_HT_LNA_5G,
};

/*
 * On a board with BFL_FEM or BFL_HGPA wl's LNA setup follows the external
 * LNA, as on the QEMU board's variants (b43-tools qemu/northstar.md): at
 * 2.4 GHz BFL_EXTLNA and elna2g, at 5 GHz elna5g alone, whatever the board
 * flags. The R6400's, elna2g 2 with the LNA, is the one b43 keeps for other
 * boards, with the Apple card's gain tables (b43_phy_ht_gain_tables()).
 */
static enum b43_phy_ht_lna b43_phy_ht_lna_type(struct b43_wldev *dev,
					       enum nl80211_band band)
{
	const struct ssbn_sprom *sprom = dev->dev->bus_sprom;

	if (!(sprom->boardflags_lo & (B43_BFL_FEM | B43_BFL_HGPA)))
		return B43_PHY_HT_LNA_ELNA2;
	if (band == NL80211_BAND_5GHZ)
		return sprom->elna5g ? B43_PHY_HT_LNA_5G_EXT : B43_PHY_HT_LNA_5G;
	if (!(sprom->boardflags_lo & B43_BFL_EXTLNA))
		return B43_PHY_HT_LNA_OTHER;
	switch (sprom->elna2g) {
	case 1:
		return B43_PHY_HT_LNA_ELNA1;
	case 2:
		return B43_PHY_HT_LNA_ELNA2;
	default:
		return B43_PHY_HT_LNA_OTHER;
	}
}

static void b43_phy_ht_lna_write(struct b43_wldev *dev, u16 reg, u16 val)
{
	int c;

	for (c = 0; c < 3; c++)
		b43_phy_write(dev, 0x400 + c * 0x40 + reg, val);
}

/*
 * 0x2f2 and 0x2f3 at 5 GHz, after the CRS minimum: wl 7.14 at 20 MHz, 6.30
 * on the Apple card at both widths
 */
static void b43_phy_ht_lna_2f2_5g(struct b43_wldev *dev)
{
	b43_phy_maskset(dev, 0x2f2, 0xff00, 0x1c);
	b43_phy_maskset(dev, 0x2f2, 0x00ff, 0x1c00);
	b43_phy_maskset(dev, 0x2f3, 0xff00, 0x1c);
}

static void b43_phy_ht_lna_setup_elna2(struct b43_wldev *dev,
				       enum nl80211_band band)
{
	static const u16 lna_20[10] = {
		0xff, 0xff, 0x2, 0x5, 0x5, 0x5, 0x5, 0x5, 0x5, 0x5,
	};
	static const u16 lna2_20[10] = {
		0x1, 0x1, 0x2, 0x3, 0x3, 0x3, 0x3, 0x3, 0x3, 0x3,
	};
	static const u16 reg16[3] = { 0x4c, 0x4c, 0x6c };
	const u8 *lna = b43_phy_ht_lna_tbl, *lna2 = b43_phy_ht_lna_code_tbl;
	int c;

	b43_phy_maskset(dev, 0x283, 0xff00, 0x3a);
	b43_phy_maskset(dev, 0x280, 0xff00, 0x3a);
	if (band == NL80211_BAND_5GHZ)
		b43_phy_ht_lna_2f2_5g(dev);
	for (c = 0; c < 3; c++)
		b43_phy_maskset(dev, 0x424 + c * 0x40, ~0x3f, 0x12);
	b43_phy_ht_lna_write(dev, 0x0d, 0xbd);
	b43_phy_ht_lna_write(dev, 0x12, 0x4c);
	b43_phy_ht_lna_write(dev, 0x13, 0x14);
	b43_phy_ht_lna_write(dev, 0x14, 0x22);
	b43_phy_ht_lna_write(dev, 0x15, 0x04);
	for (c = 0; c < 3; c++)
		b43_phy_write(dev, 0x416 + c * 0x40, reg16[c]);
	b43_phy_ht_lna_write(dev, 0x17, 0x18);
	b43_phy_ht_lna_write(dev, 0x10, 0x6c);
	b43_phy_ht_lna_write(dev, 0x11, 0x614);

	b43_httab_write_few(dev, B43_HTTAB16(7, 0x106), 3,
			    0x6136, 0x6136, 0x6136);
	if (!(dev->dev->bus_sprom->boardflags_lo & (B43_BFL_FEM | B43_BFL_HGPA))) {
		b43_phy_ht_gain_tables(dev, band);
		return;
	}
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev, B43_HTTAB16(lna[c], 0x00), 2, 0xd, 0xd);
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev, B43_HTTAB16(lna[c], 0x08), 4,
				    0x9, 0xf, 0x13, 0x13);
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev, B43_HTTAB16(lna2[c], 0x08), 4,
				    0x0, 0x1, 0x2, 0x2);
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev, B43_HTTAB16(lna[c], 0x10), 4,
				    0xfd, 0x7, 0x7, 0x7);
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev, B43_HTTAB16(lna2[c], 0x10), 4,
				    0x0, 0x1, 0x1, 0x1);
	for (c = 0; c < 3; c++)
		b43_httab_write_bulk(dev, B43_HTTAB16(lna[c], 0x20),
				     ARRAY_SIZE(lna_20), lna_20);
	for (c = 0; c < 3; c++)
		b43_httab_write_bulk(dev, B43_HTTAB16(lna2[c], 0x20),
				     ARRAY_SIZE(lna2_20), lna2_20);
}

/* The 5 GHz part before table 8, with and without the external LNA */
static void b43_phy_ht_lna_setup_early_5g(struct b43_wldev *dev, bool ext)
{
	static const u16 lna_20[2][10] = {
		{ 0xf6, 0xf9, 0xfc, 0xff, 0x3, 0x3, 0x3, 0x3, 0x3, 0x3 },
		{ 0x0, 0x0, 0x0, 0x0, 0x3, 0x3, 0x3, 0x3, 0x3, 0x3 },
	};
	static const u16 code_20[2][10] = {
		{ 0x0, 0x1, 0x2, 0x3, 0x4, 0x4, 0x4, 0x4, 0x4, 0x4 },
		{ 0x3, 0x3, 0x3, 0x3, 0x4, 0x4, 0x4, 0x4, 0x4, 0x4 },
	};
	u16 t7 = ext ? 0x624f : 0x6247;
	int c;

	if (ext) {
		b43_phy_ht_lna_write(dev, 0x0d, 0xb4);
		b43_phy_ht_lna_write(dev, 0x12, 0x9e);
	} else {
		b43_phy_ht_lna_write(dev, 0x12, 0x96);
		b43_phy_ht_lna_write(dev, 0x13, 0x04);
	}
	b43_phy_ht_lna_write(dev, 0x14, ext ? 0x82 : 0x80);
	b43_phy_ht_lna_write(dev, 0x15, ext ? 0x24 : 0x14);
	b43_phy_ht_lna_write(dev, 0x16, ext ? 0x8a : 0x82);
	b43_phy_ht_lna_write(dev, 0x17, ext ? 0x18 : 0x308);
	b43_phy_ht_lna_write(dev, 0x10, ext ? 0x9e : 0x8e);
	if (ext)
		b43_phy_ht_lna_write(dev, 0x11, 0x624);
	b43_httab_write_few(dev, B43_HTTAB16(7, 0x106), 3, t7, t7, t7);
	if (!ext)
		for (c = 0; c < 3; c++)
			b43_httab_write_few(dev,
					    B43_HTTAB16(b43_phy_ht_lna_tbl[c], 0),
					    2, 0x8, 0x8);
	for (c = 0; c < 3; c++)
		b43_httab_write_bulk(dev, B43_HTTAB16(b43_phy_ht_lna_tbl[c], 0x20),
				     10, lna_20[ext]);
	for (c = 0; c < 3; c++)
		b43_httab_write_bulk(dev,
				     B43_HTTAB16(b43_phy_ht_lna_code_tbl[c], 0x20),
				     10, code_20[ext]);
}

/* The part of the other two 2.4 GHz setups wl writes before table 8 */
static void b43_phy_ht_lna_setup_early(struct b43_wldev *dev,
				       enum b43_phy_ht_lna type)
{
	int c;

	if (type == B43_PHY_HT_LNA_OTHER) {
		b43_phy_ht_lna_write(dev, 0x10, 0x7e);
		b43_phy_ht_lna_write(dev, 0x11, 0x614);
		b43_httab_write_few(dev, B43_HTTAB16(7, 0x106), 3,
				    0x613f, 0x613f, 0x613f);
		return;
	}
	b43_phy_ht_lna_write(dev, 0x12, 0x6c);
	b43_phy_ht_lna_write(dev, 0x14, 0x60);
	b43_phy_ht_lna_write(dev, 0x15, 0x24);
	b43_phy_ht_lna_write(dev, 0x16, 0x66);
	b43_phy_ht_lna_write(dev, 0x17, 0x318);
	b43_phy_ht_lna_write(dev, 0x10, 0x6e);
	b43_phy_ht_lna_write(dev, 0x11, 0x614);
	b43_httab_write_few(dev, B43_HTTAB16(7, 0x106), 3,
			    0x6137, 0x6137, 0x6137);
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev, B43_HTTAB16(b43_phy_ht_lna_tbl[c], 0),
				    2, 0xa, 0xa);
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev,
				    B43_HTTAB16(b43_phy_ht_lna_code_tbl[c], 0x10),
				    4, 0x0, 0x1, 0x1, 0x1);
}

/*
 * With the external LNA, 0x411 and the LNA1 gains follow elna2g or elna5g,
 * signed: 0x411's bits 10:8 @top - elna within 0-4, 0 below 0, the first
 * gain 8 + 2 * elna, the second 0, 2 below 0 and 1 once the first is
 * negative (wl on the QEMU board, -16 to 15 at 2.4 GHz, -6 to 5 at 5).
 */
static void b43_phy_ht_lna_elna(struct b43_wldev *dev, s8 elna, int top,
				u16 r411)
{
	int c, gain = 8 + 2 * elna;

	b43_phy_ht_lna_write(dev, 0x11,
			     (elna < 0 ? 0 : clamp(top - elna, 0, 4)) << 8 | r411);
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev, B43_HTTAB16(b43_phy_ht_lna_tbl[c], 0), 2,
				    (u16)gain & 0xff,
				    gain < 0 ? 1 : elna < 0 ? 2 : 0);
}

/*
 * The 5 GHz gains wl 7.14 writes after table 8, by external LNA, width and
 * sub-band of the centre channel (up to 46, up to 110, above; the QEMU
 * board, channels 36-165 and centres 38-151): tables 0, 1 and 0x28 at 0x08,
 * per core, and at 0x10, and the field of 0x424. Without the LNA the cores
 * differ, and not by rxgainerr5ga or triso5g.
 */
static const struct b43_phy_ht_lna_5g {
	u8 gain08[3][4];
	u8 gain10[4];
	u8 r424;
} b43_phy_ht_lna_5g_tbl[2][2][3] = {
	[0][0] = {
		{ { { 0xb, 0x11, 0x15, 0x19 },
		    { 0xb, 0x11, 0x15, 0x19 },
		    { 0x8, 0xe, 0x12, 0x16 } },
		  { 0xff, 0x7, 0xb, 0xe }, 0x0a },
		{ { { 0xb, 0x11, 0x15, 0x19 },
		    { 0x9, 0xf, 0x13, 0x17 },
		    { 0x8, 0xe, 0x12, 0x16 } },
		  { 0xff, 0x7, 0xb, 0xe }, 0x0a },
		{ { { 0xb, 0x11, 0x15, 0x19 },
		    { 0x9, 0xf, 0x13, 0x17 },
		    { 0x8, 0xe, 0x12, 0x16 } },
		  { 0xff, 0x7, 0xb, 0xe }, 0x13 },
	},
	[0][1] = {
		{ { { 0x7, 0xe, 0x12, 0x17 },
		    { 0x9, 0x10, 0x14, 0x19 },
		    { 0x7, 0xe, 0x12, 0x17 } },
		  { 0x2, 0xa, 0xe, 0x12 }, 0x0a },
		{ { { 0xa, 0x11, 0x15, 0x1a },
		    { 0x9, 0x10, 0x14, 0x19 },
		    { 0x7, 0xe, 0x12, 0x17 } },
		  { 0x2, 0xa, 0xe, 0x12 }, 0x0a },
		{ { { 0xa, 0x11, 0x15, 0x1a },
		    { 0x8, 0xf, 0x13, 0x18 },
		    { 0x7, 0xe, 0x12, 0x17 } },
		  { 0x2, 0xa, 0xe, 0x12 }, 0x13 },
	},
	[1][0] = {
		{ { { 0xb, 0x11, 0x15, 0x19 },
		    { 0xb, 0x11, 0x15, 0x19 },
		    { 0xb, 0x11, 0x15, 0x19 } },
		  { 0x0, 0x7, 0xb, 0xe }, 0x19 },
		{ { { 0xa, 0x10, 0x14, 0x18 },
		    { 0xa, 0x10, 0x14, 0x18 },
		    { 0xa, 0x10, 0x14, 0x18 } },
		  { 0x0, 0x7, 0xb, 0xe }, 0x19 },
		{ { { 0xa, 0xf, 0x13, 0x17 },
		    { 0xa, 0xf, 0x13, 0x17 },
		    { 0xa, 0xf, 0x13, 0x17 } },
		  { 0x2, 0x9, 0xd, 0x10 }, 0x19 },
	},
	[1][1] = {
		{ { { 0xa, 0x10, 0x14, 0x18 },
		    { 0xa, 0x10, 0x14, 0x18 },
		    { 0xa, 0x10, 0x14, 0x18 } },
		  { 0x0, 0x7, 0xb, 0xe }, 0x18 },
		{ { { 0x9, 0xf, 0x14, 0x17 },
		    { 0x9, 0xf, 0x14, 0x17 },
		    { 0x9, 0xf, 0x14, 0x17 } },
		  { 0x0, 0x7, 0xb, 0xe }, 0x18 },
		{ { { 0x9, 0xe, 0x11, 0x15 },
		    { 0x9, 0xe, 0x11, 0x15 },
		    { 0x9, 0xe, 0x11, 0x15 } },
		  { 0x2, 0x9, 0xd, 0x10 }, 0x18 },
	},
};

/* The 5 GHz rest, after table 8 */
static void b43_phy_ht_lna_setup_late_5g(struct b43_wldev *dev, bool ext)
{
	u8 centre = b43_phy_center_channel(dev);
	bool bw40 = b43_is_40mhz(dev);
	const struct b43_phy_ht_lna_5g *t =
		&b43_phy_ht_lna_5g_tbl[ext][bw40][centre <= 46 ? 0 :
						  centre <= 110 ? 1 : 2];
	u8 crsmin = dev->phy.ht->crsmin_base;
	const u8 *g;
	int c;

	b43_phy_maskset(dev, 0x283, 0xff00, crsmin);
	b43_phy_maskset(dev, 0x280, 0xff00, crsmin);
	if (!bw40)
		b43_phy_ht_lna_2f2_5g(dev);
	for (c = 0; c < 3; c++)
		b43_phy_maskset(dev, 0x424 + c * 0x40, ~0x3f, t->r424);
	if (!ext)
		b43_phy_ht_lna_write(dev, 0x0d, bw40 ? 0xb4 : 0xbc);
	for (c = 0; c < 3; c++) {
		g = t->gain08[c];
		b43_httab_write_few(dev, B43_HTTAB16(b43_phy_ht_lna_tbl[c], 0x08),
				    4, g[0], g[1], g[2], g[3]);
	}
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev, B43_HTTAB16(b43_phy_ht_lna_tbl[c], 0x10),
				    4, t->gain10[0], t->gain10[1],
				    t->gain10[2], t->gain10[3]);
	if (ext)
		b43_phy_ht_lna_elna(dev, dev->dev->bus_sprom->elna5g, 4, 0x24);
}

/* The 2.4 GHz rest, after table 8 */
static void b43_phy_ht_lna_setup_late(struct b43_wldev *dev,
				      enum b43_phy_ht_lna type)
{
	const struct ssbn_sprom *sprom = dev->dev->bus_sprom;
	const u8 *lna = b43_phy_ht_lna_tbl;
	u8 crsmin = dev->phy.ht->crsmin_base;
	int c;

	b43_phy_maskset(dev, 0x283, 0xff00, crsmin);
	b43_phy_maskset(dev, 0x280, 0xff00, crsmin);
	for (c = 0; c < 3; c++)
		b43_phy_maskset(dev, 0x424 + c * 0x40, ~0x3f,
				type == B43_PHY_HT_LNA_ELNA1 ? 0x04 : 0x0d);
	if (type == B43_PHY_HT_LNA_OTHER)
		b43_phy_ht_lna_write(dev, 0x17, 0x28);
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev, B43_HTTAB16(lna[c], 0x08), 4,
				    0x9, 0xf, 0x13, 0x18);
	for (c = 0; c < 3; c++)
		b43_httab_write_few(dev, B43_HTTAB16(lna[c], 0x10), 4,
				    0xfd, 0x7, 0xb, 0xf);

	if (type == B43_PHY_HT_LNA_OTHER && sprom->boardflags_lo & B43_BFL_EXTLNA)
		b43_phy_ht_lna_elna(dev, sprom->elna2g, 5, 0x14);
}

/* The clip thresholds per band, not derived yet */
static void b43_phy_ht_clip_thresholds(struct b43_wldev *dev)
{
	bool ghz5 = b43_current_band(dev->wl) == NL80211_BAND_5GHZ;
	int c;

	for (c = 0; c < 3; c++) {
		b43_phy_maskset(dev, 0x273 + c * 3, 0xff00, ghz5 ? 0x51 : 0x62);
		b43_phy_maskset(dev, 0x273 + c * 3, 0x00ff,
				ghz5 ? 0x4e00 : 0x5f00);
	}
}

/*
 * The gain control setup wl runs at the end of the channel setup, as its
 * captures show it on every 2.4 GHz channel at 20 and 40 MHz. The reads
 * are wl's; b43 has no use for their values yet.
 */
static void b43_phy_ht_gain_ctl_setup(struct b43_wldev *dev,
				      struct ieee80211_channel *channel)
{
	static const u8 crsmin[] = {
		[B43_PHY_HT_LNA_ELNA2] = 0x3a,
		[B43_PHY_HT_LNA_ELNA1] = 0x3b,
		[B43_PHY_HT_LNA_OTHER] = 0x3f,
		[B43_PHY_HT_LNA_5G_EXT] = 0x3f,
		[B43_PHY_HT_LNA_5G] = 0x3f,
	};
	/*
	 * One per channel modulo 4, the same on every capture; a later
	 * setup first clears the pair the previous one set.
	 */
	static const u16 t25_off[4] = { 0x2a, 0x19, 0x09, 0x3a };
	/*
	 * At 40 MHz two pairs, by the centre channel modulo 4, the second
	 * 0x41 below the first, on every channel of the hot 40 MHz capture.
	 */
	static const u16 t25_off40[4] = { 0x6a, 0x5a, 0x4a, 0x7a };
	enum b43_phy_ht_lna type = b43_phy_ht_lna_type(dev, channel->band);
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	u16 buf[4];
	int c, i;

	bool ghz5 = channel->band == NL80211_BAND_5GHZ;

	phy_ht->crsmin_base = crsmin[type];
	if (!ghz5)
		b43_phy_maskset(dev, B43_PHY_OFDM(0x141), 0xff00, 0x46);
	if (type == B43_PHY_HT_LNA_ELNA2)
		b43_phy_ht_lna_setup_elna2(dev, channel->band);
	else if (ghz5)
		b43_phy_ht_lna_setup_early_5g(dev, type == B43_PHY_HT_LNA_5G_EXT);
	else
		b43_phy_ht_lna_setup_early(dev, type);

	b43_httab_write_few(dev, B43_HTTAB16(8, 0x08), 3, 0x8e, 0x96, 0x96);
	b43_httab_write_few(dev, B43_HTTAB16(8, 0x18), 3, 0x8f, 0x9f, 0x9f);
	b43_httab_write_few(dev, B43_HTTAB16(8, 0x28), 3, 0x8f, 0x9f, 0x9f);
	b43_httab_write_few(dev, B43_HTTAB16(8, 0x0c), 3, 0x2, 0x2, 0x2);
	b43_httab_write_few(dev, B43_HTTAB16(8, 0x1c), 3, 0x2, 0x2, 0x2);
	b43_httab_write_few(dev, B43_HTTAB16(8, 0x2c), 3, 0x2, 0x2, 0x2);
	if (type != B43_PHY_HT_LNA_ELNA2 && ghz5)
		b43_phy_ht_lna_setup_late_5g(dev, type == B43_PHY_HT_LNA_5G_EXT);
	else if (type != B43_PHY_HT_LNA_ELNA2)
		b43_phy_ht_lna_setup_late(dev, type);

	b43_httab_read_bulk(dev, B43_HTTAB16(7, 0x106), 3, buf);
	for (i = 0; i < 3; i++) {
		b43_httab_read(dev, B43_HTTAB16(0, 0x0a));
		b43_httab_read(dev, B43_HTTAB16(0, 0x11));
		b43_httab_read(dev, B43_HTTAB16(0, 0x23));
		b43_phy_read(dev, 0x520);
	}
	for (c = 0; c < 3; c++) {
		b43_phy_read(dev, 0x410 + c * 0x40);
		b43_httab_read(dev, B43_HTTAB16(b43_phy_ht_lna_tbl[c], 0x00));
	}

	if (phy_ht->t25_set) {
		b43_httab_write_few(dev, B43_HTTAB32(0x25, phy_ht->t25_off), 2,
				    0, 0);
		if (phy_ht->t25_off2)
			b43_httab_write_few(dev,
					    B43_HTTAB32(0x25, phy_ht->t25_off2),
					    2, 0, 0);
	}
	/* At 5 GHz wl sets no pair */
	phy_ht->t25_set = !ghz5;
	if (phy_ht->t25_set) {
		if (b43_is_40mhz(dev)) {
			phy_ht->t25_off =
				t25_off40[b43_phy_center_channel(dev) % 4];
			phy_ht->t25_off2 = phy_ht->t25_off - 0x41;
		} else {
			phy_ht->t25_off = t25_off[channel->hw_value % 4];
			phy_ht->t25_off2 = 0;
		}
		b43_httab_write_few(dev, B43_HTTAB32(0x25, phy_ht->t25_off), 2,
				    0xa, 0xa);
		if (phy_ht->t25_off2)
			b43_httab_write_few(dev,
					    B43_HTTAB32(0x25, phy_ht->t25_off2),
					    2, 0xa, 0xa);
	}
	b43_phy_ht_tssi_aux_write(dev);
	if (ghz5) {
		/* wl 7.14 and 6.30 alike, on every 5 GHz channel */
		b43_radio_write(dev, R2059_ALL | 0x07d, 0xfe);
		b43_radio_write(dev, R2059_ALL | 0x07e, 0xc0);
		b43_radio_write(dev, R2059_ALL | 0x06f, 0x09);
		b43_radio_write(dev, R2059_ALL | 0x075, 0x0a);
		b43_radio_write(dev, R2059_C2 | 0x048, 0x0d);
		b43_radio_write(dev, R2059_C1 | 0x042, 0x3c);
	}

	b43_phy_ht_gain_state_read(dev, &phy_ht->gain_state);

	/* The clip thresholds, as wl writes them twice */
	for (i = 0; i < 2; i++) {
		b43_phy_ht_clip_thresholds(dev);
		if (i)
			continue;
		/*
		 * On a later init on the channel of the one before wl writes
		 * these two again here; on another it restores the gain state
		 * at the end of the init instead.
		 */
		if (!dev->phy.do_full_init && !b43_phy_ht_home_changed(dev)) {
			u8 crsmin = dev->phy.ht->crsmin_base;

			b43_phy_maskset(dev, 0x280, 0xff00, crsmin);
			b43_phy_maskset(dev, 0x283, 0xff00, crsmin);
		}
		b43_phy_write(dev, 0x1df, 0x1591);
		b43_phy_write(dev, 0x1e1, 0x1591);
	}
}

static void b43_phy_ht_channel_setup(struct b43_wldev *dev,
				const struct b43_phy_ht_channeltab_e_phy *e,
				struct ieee80211_channel *new_channel)
{
	if (new_channel->band == NL80211_BAND_5GHZ) {
		/* Switch to 2 GHz for a moment to access B-PHY regs */
		b43_phy_mask(dev, B43_PHY_HT_BANDCTL, ~B43_PHY_HT_BANDCTL_5GHZ);

		b43_phy_ht_bphy_reset(dev, true);

		/* Switch to 5 GHz */
		b43_phy_set(dev, B43_PHY_HT_BANDCTL, B43_PHY_HT_BANDCTL_5GHZ);
	} else {
		/* Switch to 2 GHz */
		b43_phy_mask(dev, B43_PHY_HT_BANDCTL, ~B43_PHY_HT_BANDCTL_5GHZ);

		b43_phy_ht_bphy_reset(dev, false);
	}

	b43_phy_write(dev, B43_PHY_HT_BW1, e->bw1);
	b43_phy_write(dev, B43_PHY_HT_BW2, e->bw2);
	b43_phy_write(dev, B43_PHY_HT_BW3, e->bw3);
	b43_phy_write(dev, B43_PHY_HT_BW4, e->bw4);
	b43_phy_write(dev, B43_PHY_HT_BW5, e->bw5);
	b43_phy_write(dev, B43_PHY_HT_BW6, e->bw6);

	if (new_channel->hw_value == 14) {
		b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_OFDM_EN, 0);
		b43_phy_set(dev, B43_PHY_HT_TEST, 0x0800);
	} else {
		b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_OFDM_EN,
				      B43_PHY_HT_CLASS_CTL_OFDM_EN);
		if (new_channel->band == NL80211_BAND_2GHZ)
			b43_phy_mask(dev, B43_PHY_HT_TEST, ~0x840);
	}

	b43_phy_ht_tx_power_fix(dev);

	b43_phy_ht_spur_avoid(dev, new_channel);
	b43_phy_ht_gain_ctl_setup(dev, new_channel);
}

static int b43_phy_ht_set_channel(struct b43_wldev *dev,
				  struct ieee80211_channel *channel,
				  enum nl80211_channel_type channel_type)
{
	struct b43_phy *phy = &dev->phy;

	const struct b43_phy_ht_channeltab_e_radio2059 *chent_r2059 = NULL;

	if (phy->radio_ver == 0x2059) {
		chent_r2059 = b43_phy_ht_get_channeltab_e_r2059(dev,
				b43_is_40mhz(dev) ? phy->chandef->center_freq1 :
						    channel->center_freq);
		if (!chent_r2059) {
			b43err(dev->wl, "HT-PHY: no radio 2059 entry for %u MHz\n",
			       b43_is_40mhz(dev) ? phy->chandef->center_freq1 :
						   channel->center_freq);
			return -ESRCH;
		}
	} else {
		return -ESRCH;
	}

	/* The primary channel's sideband at 40 MHz, as the N-PHY rev 7 sets it */
	if (channel_type == NL80211_CHAN_HT40MINUS) {
		b43_phy_set(dev, B43_PHY_HT_RXCTL, B43_PHY_HT_RXCTL_BSELU20);
		b43_phy_set(dev, 0x310, 0x8000);
	} else if (channel_type == NL80211_CHAN_HT40PLUS) {
		b43_phy_mask(dev, B43_PHY_HT_RXCTL, ~B43_PHY_HT_RXCTL_BSELU20);
		b43_phy_mask(dev, 0x310, 0x7fff);
	}

	if (phy->radio_ver == 0x2059) {
		b43_radio_2059_channel_setup(dev, chent_r2059);
		b43_phy_ht_channel_setup(dev, &(chent_r2059->phy_regs),
					 channel);
	} else {
		return -ESRCH;
	}

	return 0;
}

/**************************************************
 * Basic PHY ops.
 **************************************************/

static int b43_phy_ht_op_allocate(struct b43_wldev *dev)
{
	struct b43_phy_ht *phy_ht;

	phy_ht = devm_kzalloc(dev->dev->dev, sizeof(*phy_ht), GFP_KERNEL);
	if (!phy_ht)
		return -ENOMEM;
	dev->phy.ht = phy_ht;

	return 0;
}

static void b43_phy_ht_op_prepare_structs(struct b43_wldev *dev)
{
	struct b43_phy *phy = &dev->phy;
	struct b43_phy_ht *phy_ht = phy->ht;
	u8 glitch_high = phy_ht->glitch_high;
	unsigned int home_channel = phy_ht->home_channel;
	enum nl80211_channel_type home_type = phy_ht->home_type;
	int i;

	memset(phy_ht, 0, sizeof(*phy_ht));
	/*
	 * wl keeps across a down the turns over the glitch threshold and the
	 * channel of its last init
	 */
	phy_ht->glitch_high = glitch_high;
	phy_ht->home_channel = home_channel;
	phy_ht->home_type = home_type;

	phy_ht->tx_pwr_ctl = true;
	for (i = 0; i < 3; i++)
		phy_ht->tx_pwr_idx[i] = B43_PHY_HT_TXPCTL_CMD_C1_INIT + 1;
	phy_ht->tx_gain_idx = 40;

	for (i = 0; i < 3; i++)
		phy_ht->bb_mult_save[i] = -1;
}

/*
 * On BCM4331 boards whose 2.4 GHz external PAs are driven by the analog PA
 * control lines (BFL2_ANAPACTRL_2G, e.g. the Netgear R6400 v1 and v2), bcma
 * leaves the digital ones (EXTPA_EN, EXTPA_EN2) enabled and the external LNA
 * off, as for every BCM4331: the receiver is deaf. Switch the chipcontrol to
 * the analog lines and enable the external LNA when the board has one. The
 * 12x9 package (9, 11) wires the ext PA lines to GPIO 2/5 and is left alone.
 */
static void b43_phy_ht_ext_pa_analog(struct b43_wldev *dev)
{
	struct bcmn_bus *bus = dev->dev->bdev->bus;
	struct bcmn_drv_cc *cc = &bus->drv_cc;
	u32 set = BCMN_CHIPCTL_4331_EXTPA_ANA_EN;
	u32 old;

	if (bus->chipinfo.id != BCMN_CHIP_ID_BCM4331 ||
	    bus->chipinfo.pkg == 9 || bus->chipinfo.pkg == 11 ||
	    b43_current_band(dev->wl) != NL80211_BAND_2GHZ)
		return;

	if (dev->dev->bus_sprom->boardflags_lo & B43_BFL_EXTLNA)
		set |= BCMN_CHIPCTL_4331_EXT_LNA;
	old = bcmn_cc_read32(cc, BCMN_CC_CHIPCTL);
	bcmn_cc_maskset32(cc, BCMN_CC_CHIPCTL,
			  ~(BCMN_CHIPCTL_4331_EXTPA_EN |
			    BCMN_CHIPCTL_4331_EXTPA_EN2), set);
	if (old != bcmn_cc_read32(cc, BCMN_CC_CHIPCTL))
		b43dbg(dev->wl, "HT-PHY: analog PA control, chipcontrol 0x%08x -> 0x%08x\n",
		       old, bcmn_cc_read32(cc, BCMN_CC_CHIPCTL));
}

static int b43_phy_ht_op_init(struct b43_wldev *dev)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	u16 tmp;
	u16 clip_state[3];
	bool saved_tx_pwr_ctl;
	bool ghz5 = b43_current_band(dev->wl) == NL80211_BAND_5GHZ;
	bool anapactrl = dev->dev->bus_sprom->boardflags2_hi &
			 (ghz5 ? SSBN_BFL2_HI_ANAPACTRL_5G :
				 SSBN_BFL2_HI_ANAPACTRL_2G);
	int i;

	if (dev->dev->bus_type != B43_BUS_BCMA) {
		b43err(dev->wl, "HT-PHY is supported only on BCMA bus!\n");
		return -EOPNOTSUPP;
	}

	/* Before anything of the PHY and radio is set up */
	if (anapactrl)
		b43_phy_ht_ext_pa_analog(dev);

	if (dev->phy.do_full_init)
		b43_phy_ht_tables_init(dev);

	b43_phy_mask(dev, 0x0be, ~0x2);

	b43_phy_ht_zero_extg(dev);

	b43_phy_mask(dev, B43_PHY_EXTG(0), ~0x3);

	b43_phy_write(dev, B43_PHY_HT_AFE_C1_OVER, 0);
	b43_phy_write(dev, B43_PHY_HT_AFE_C2_OVER, 0);
	b43_phy_write(dev, B43_PHY_HT_AFE_C3_OVER, 0);

	b43_phy_write(dev, B43_PHY_EXTG(0x103), 0x20);
	b43_phy_write(dev, B43_PHY_EXTG(0x101), 0x20);
	b43_phy_write(dev, 0x20d, 0xb8);
	b43_phy_write(dev, B43_PHY_EXTG(0x14f), 0xc8);
	b43_phy_write(dev, 0x70, 0x50);
	b43_phy_write(dev, 0x1ff, 0x30);
	b43_phy_ht_tx_dig_filters(dev);
	b43_phy_write(dev, B43_PHY_EXTG(0x18f), 0);

	if (b43_current_band(dev->wl) == NL80211_BAND_5GHZ)
		b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN, 0);
	else
		b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN,
				      phy_ht->cck_rx_off ? 0 :
				      B43_PHY_HT_CLASS_CTL_CCK_EN);

	b43_phy_set(dev, 0xb1, 0x91);
	b43_phy_write(dev, 0x32f, 0x0003);
	b43_phy_write(dev, 0x077, 0x0010);
	b43_phy_write(dev, 0x0b4, 0x0258);

	b43_phy_write(dev, 0x0b9, 0x0072);

	b43_httab_write_few(dev, B43_HTTAB16(7, 0x14e), 2, 0x010f, 0x010f);
	b43_httab_write_few(dev, B43_HTTAB16(7, 0x15e), 2, 0x010f, 0x010f);
	b43_httab_write_few(dev, B43_HTTAB16(7, 0x16e), 2, 0x010f, 0x010f);

	b43_phy_ht_afe_unk1(dev);

	b43_httab_write_few(dev, B43_HTTAB16(7, 0x130), 9, 0x777, 0x111, 0x111,
			    0x777, 0x111, 0x111, 0x777, 0x111, 0x111);

	b43_httab_write(dev, B43_HTTAB16(7, 0x120), 0x0777);
	b43_httab_write(dev, B43_HTTAB16(7, 0x124), 0x0777);

	b43_httab_write(dev, B43_HTTAB16(8, 0x00), 0x02);
	b43_httab_write(dev, B43_HTTAB16(8, 0x10), 0x02);
	b43_httab_write(dev, B43_HTTAB16(8, 0x20), 0x02);

	b43_phy_ht_tssi_aux_write(dev);

	b43_phy_maskset(dev, 0x1dd, 0xff00, 0x1c);
	b43_phy_maskset(dev, 0x1db, 0xff00, 0x55);
	b43_phy_maskset(dev, 0x1d9, 0xff00, 0x1c);
	b43_phy_maskset(dev, 0x1d7, 0xff00, 0x55);
	b43_phy_write(dev, 0x06a, 0x2);
	b43_phy_set(dev, 0x324, 0x0f00);
	b43_phy_set(dev, B43_PHY_OFDM(0x004), 0x2000);
	b43_phy_set(dev, B43_PHY_OFDM(0x044), 0x2000);
	b43_phy_set(dev, B43_PHY_OFDM(0x084), 0x2000);

	/* At 5 GHz, wl 7.14 and 6.30 alike */
	if (ghz5)
		b43_radio_write(dev, R2059_ALL | 0x182, 0x2);

	/* Copy some tables entries: from 0x144 at 20 MHz, 0x149 at 40, as wl */
	for (i = 0; i < 3; i++) {
		u16 src = (b43_is_40mhz(dev) ? 0x149 : 0x144) + i * 0x10;

		tmp = b43_httab_read(dev, B43_HTTAB16(7, src));
		b43_httab_write(dev, B43_HTTAB16(7, 0x14a + i * 0x10), tmp);
	}

	/* Reset CCA */
	b43_phy_force_clock(dev, true);
	tmp = b43_phy_read(dev, B43_PHY_HT_BBCFG);
	b43_phy_write(dev, B43_PHY_HT_BBCFG, tmp | B43_PHY_HT_BBCFG_RSTCCA);
	b43_phy_write(dev, B43_PHY_HT_BBCFG, tmp & ~B43_PHY_HT_BBCFG_RSTCCA);
	b43_phy_force_clock(dev, false);

	b43_mac_phy_clock_set(dev, true);

	b43_phy_ht_classifier(dev, 0, 0);
	b43_phy_ht_read_clip_detection(dev, clip_state);

	if (b43_current_band(dev->wl) == NL80211_BAND_2GHZ)
		b43_phy_ht_bphy_init(dev);

	/* The TX gain table of the band: the PHY init runs on a band switch */
	b43_httab_write_bulk(dev, B43_HTTAB32(0x1a, 0xc0),
			B43_HTTAB_1A_C0_LATE_SIZE,
			b43_current_band(dev->wl) == NL80211_BAND_5GHZ ?
			b43_httab_0x1a_0xc0_late_5g : b43_httab_0x1a_0xc0_late);

	saved_tx_pwr_ctl = phy_ht->tx_pwr_ctl;
	b43_phy_ht_tx_power_fix(dev);
	b43_phy_ht_tx_power_ctl(dev, false);
	/* The vmid search measured it (b43_phy_ht_tssi_aux_write()) */
	if (!b43_phy_ht_tssi_searched(dev))
		b43_phy_ht_tx_power_ctl_idle_tssi(dev, false);
	b43_phy_ht_tx_power_ctl_setup(dev);
	b43_phy_ht_tssi_setup(dev);
	if (dev->rxchain != 0x7)
		b43_phy_ht_set_rx_cores(dev, dev->rxchain, dev->txchain);
	b43_phy_ht_tx_power_ctl(dev, saved_tx_pwr_ctl);
	phy_ht->crsmin_idx = 0;
	phy_ht->crsmin_since = 0;
	if (dev->phy.do_full_init)
		phy_ht->wd_ticks = 0;

	/* Only after the first init, as wl */
	if (dev->phy.do_full_init) {
		b43_phy_ht_gain_state_read(dev, &phy_ht->gain_state);
		b43_phy_ht_gain_state_write(dev, &phy_ht->gain_state);
		if (!ghz5)
			b43_phy_ht_gain_state_write(dev, &phy_ht->gain_state);
	}

	/*
	 * Without the analog PA control of the band wl 7.14 on the QEMU board
	 * and 6.30 on the Apple card at 5 GHz leave table 7 alone and set
	 * 0x828 instead. 7.14 writes 0x259 at 5 GHz too, 6.30 on the Apple
	 * card, the one b43 has run at 5 GHz, does not.
	 */
	if (anapactrl) {
		b43_httab_write_few(dev, B43_HTTAB16(7, 0x10), 9, 0x4, 0x3, 0x6,
				    0x5, 0x2, 0x1, 0x8, 0x1f, 0x1f);
		b43_httab_write_few(dev, B43_HTTAB16(7, 0x90), 9, 0x46, 0x4, 0x2,
				    0x2, 0x4, 0x4, 0x6, 0x1, ghz5 ? 0x0 : 0x1);
		for (i = 0; i < 7; i++) {
			b43_httab_write(dev, B43_HTTAB16(7, 0x19 + i), 0x1f);
			b43_httab_write(dev, B43_HTTAB16(7, 0x99 + i), 0x1);
		}
	} else {
		b43_phy_set(dev, B43_PHY_EXTG(0x028), 0x7);
	}
	if (!ghz5) {
		b43_phy_maskset(dev, 0x259, ~0x00f0, 0x0040);
		b43_phy_maskset(dev, 0x259, ~0x0f00, 0x0400);
	}

	/*
	 * On another channel than the last init's wl restores the gain state
	 * four times, with the clip thresholds between the second and the
	 * third (the hot captures; on the same channel, as the second cycle
	 * of attach-2x-ch11, it does not).
	 */
	if (b43_phy_ht_home_changed(dev)) {
		for (i = 0; i < 2; i++)
			b43_phy_ht_gain_state_write(dev, &phy_ht->gain_state);
		b43_phy_ht_clip_thresholds(dev);
		for (i = 0; i < 2; i++)
			b43_phy_ht_gain_state_write(dev, &phy_ht->gain_state);
	}
	phy_ht->home_channel = dev->wl->hw->conf.chandef.chan->hw_value;
	phy_ht->home_type = b43_phy_ht_tune_type(dev);

	return 0;
}

/* https://bcm-v4.sipsolutions.net/802.11/Radio/Switch%20Radio */
static void b43_phy_ht_op_software_rfkill(struct b43_wldev *dev,
					bool blocked)
{
	if (b43_read32(dev, B43_MMIO_MACCTL) & B43_MACCTL_ENABLED)
		b43err(dev->wl, "MAC not suspended\n");

	if (blocked) {
		b43_phy_mask(dev, B43_PHY_HT_RF_CTL_CMD,
			     ~B43_PHY_HT_RF_CTL_CMD_CHIP0_PU);
	} else {
		if (dev->phy.radio_ver == 0x2059)
			b43_radio_2059_init(dev);
		else
			B43_WARN_ON(1);

		dev->phy.ht->tuned_channel = 0;
		b43_switch_channel(dev, dev->phy.channel);
	}
}

static void b43_phy_ht_op_switch_analog(struct b43_wldev *dev, bool on)
{
	if (on) {
		b43_phy_write(dev, B43_PHY_HT_AFE_C1, 0x00cd);
		b43_phy_write(dev, B43_PHY_HT_AFE_C1_OVER, 0x0000);
		b43_phy_write(dev, B43_PHY_HT_AFE_C2, 0x00cd);
		b43_phy_write(dev, B43_PHY_HT_AFE_C2_OVER, 0x0000);
		b43_phy_write(dev, B43_PHY_HT_AFE_C3, 0x00cd);
		b43_phy_write(dev, B43_PHY_HT_AFE_C3_OVER, 0x0000);
	} else {
		b43_phy_write(dev, B43_PHY_HT_AFE_C1_OVER, 0x07ff);
		b43_phy_write(dev, B43_PHY_HT_AFE_C1, 0x00fd);
		b43_phy_write(dev, B43_PHY_HT_AFE_C2_OVER, 0x07ff);
		b43_phy_write(dev, B43_PHY_HT_AFE_C2, 0x00fd);
		b43_phy_write(dev, B43_PHY_HT_AFE_C3_OVER, 0x07ff);
		b43_phy_write(dev, B43_PHY_HT_AFE_C3, 0x00fd);
	}
}

/*
 * As the AC-PHY's: the radio stays on the channel it is tuned to, which
 * mac80211's configuration after the start asks for again. wl tunes once in
 * its up.
 */
static int b43_phy_ht_op_switch_channel(struct b43_wldev *dev,
					unsigned int new_channel)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	struct ieee80211_channel *channel = dev->wl->hw->conf.chandef.chan;
	enum nl80211_channel_type channel_type = b43_phy_ht_tune_type(dev);
	int err;

	/* On 5 GHz, b43_phy_ht_set_channel() rejects untabulated channels */
	if (b43_current_band(dev->wl) == NL80211_BAND_2GHZ &&
	    (new_channel < 1 || new_channel > 14))
		return -EINVAL;

	if (phy_ht->tuned_channel == channel->hw_value &&
	    phy_ht->tuned_type == channel_type)
		return 0;

	phy_ht->tuned_channel = 0;
	err = b43_phy_ht_set_channel(dev, channel, channel_type);
	if (err)
		return err;
	phy_ht->tuned_channel = channel->hw_value;
	phy_ht->tuned_type = channel_type;
	return 0;
}

static unsigned int b43_phy_ht_op_get_default_chan(struct b43_wldev *dev)
{
	if (b43_current_band(dev->wl) == NL80211_BAND_2GHZ)
		return 11;
	return 36;
}

/**************************************************
 * R/W ops.
 **************************************************/

static void b43_phy_ht_op_maskset(struct b43_wldev *dev, u16 reg, u16 mask,
				 u16 set)
{
	b43_write16f(dev, B43_MMIO_PHY_CONTROL, reg);
	b43_write16(dev, B43_MMIO_PHY_DATA,
		    (b43_read16(dev, B43_MMIO_PHY_DATA) & mask) | set);
}

static u16 b43_phy_ht_op_radio_read(struct b43_wldev *dev, u16 reg)
{
	/* HT-PHY needs 0x200 for read access */
	reg |= 0x200;

	b43_write16f(dev, B43_MMIO_RADIO24_CONTROL, reg);
	return b43_read16(dev, B43_MMIO_RADIO24_DATA);
}

static void b43_phy_ht_op_radio_write(struct b43_wldev *dev, u16 reg,
				      u16 value)
{
	b43_write16f(dev, B43_MMIO_RADIO24_CONTROL, reg);
	b43_write16(dev, B43_MMIO_RADIO24_DATA, value);
}

/*
 * wl's own locale at 2.4 GHz, in qdBm before the margin, by primary channel,
 * the same at 20 and 40 MHz: measured, as the AC's b43_phy_ac_locale_*,
 * from the target the R6400 writes on every channel of the hot captures
 * (0x56 on ch 1 and 11, 0x5a from its SROM elsewhere, at both widths; 7l
 * and 11u, both centred on 9, differ). A conducted limit, which cfg80211's
 * per channel EIRP cannot express. Only the rows that bind.
 */
static const struct b43_ppr_locale b43_phy_ht_locale_2g[] = {
	{ 1, 1, 92 },
	{ 11, 11, 92 },
};

static u8 b43_phy_ht_locale_ceiling(const struct ieee80211_channel *chan)
{
	if (chan->band != NL80211_BAND_2GHZ)
		return 0;
	return b43_ppr_locale_limit(b43_phy_ht_locale_2g,
				    ARRAY_SIZE(b43_phy_ht_locale_2g),
				    chan->hw_value);
}

/* A distance under the target in quarter dB as the 6-bit field takes it */
static u8 b43_phy_ht_po(u8 qdb)
{
	return min(b43_ppr_half_db(qdb), 0x3fU);
}

/*
 * Each rate's offset under @target, in half dB. For its own frames the
 * microcode puts word 10 of the rate block in bits 8:3 of PHY control word
 * 1 (ucode29 0x078D, 0x13AC); wl writes the SROM's half-dB offsets there
 * (b43_phy_ht_rate_po_write()). b43_generate_tx_phy_ctl1() puts the offset
 * in the same bits of every frame. A 40 MHz row the SROM loader left empty
 * takes the 20 MHz one.
 */
static void b43_phy_ht_rate_po_update(struct b43_wldev *dev, u8 target)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	const struct b43_ppr *ppr = &phy_ht->tx_pwr_ppr;
	enum b43_ppr_bw bw, row;
	struct b43_ppr dist;
	unsigned int m, i;

	b43_ppr_dist(ppr, target, &dist);
	for (i = 0; i < B43_PPR_CCK_RATES; i++)
		phy_ht->rate_po_cck[i] =
			b43_phy_ht_po(b43_ppr_get_cck(&dist, i));
	for (bw = B43_PPR_BW_20; bw <= B43_PPR_BW_40; bw++) {
		row = b43_ppr_get_bw_max(ppr, bw) ? bw : B43_PPR_BW_20;
		for (m = 0; m < B43_PPR_OFDM_MODES; m++)
			for (i = 0; i < B43_PPR_OFDM_RATES; i++)
				phy_ht->rate_po_ofdm[bw][m][i] = b43_phy_ht_po(
					b43_ppr_get_ofdm(&dist, row, m, i));
		for (m = 0; m < B43_PPR_MODE_NUM; m++)
			for (i = 0; i < 8; i++)
				phy_ht->rate_po_mcs[bw][m][i] = b43_phy_ht_po(
					b43_ppr_get_mcs(&dist, row, m, i));
	}
}

/*
 * The powers per rate of the cores in @coremask: brcmsmac's chain, as for
 * the N-PHY and the AC. The SROM's power per rate, capped by wl's locale,
 * the regulatory limit less the antenna gain and the user's, less
 * brcmsmac's 6 qdBm of hardware gain, at least 8 dBm.
 */
static void b43_phy_ht_ppr(struct b43_wldev *dev, struct b43_ppr *ppr,
			   enum b43_band band, u8 coremask)
{
	struct b43_phy *phy = &dev->phy;
	const struct ssbn_sprom *sprom = dev->dev->bus_sprom;
	struct ieee80211_channel *chan = phy->chandef->chan;

	if (sprom->revision >= 9)
		b43_ppr_load_sprom_r9(ppr, sprom, band, coremask);
	else
		b43_ppr_load_sprom_r8(ppr, sprom, band, coremask, true);
	if (b43_phy_ht_locale_ceiling(chan))
		b43_ppr_apply_max(ppr, b43_phy_ht_locale_ceiling(chan));
	if (chan->max_power)
		b43_ppr_apply_max(ppr, max_t(int, INT_TO_Q52(chan->max_power) -
					     sprom->antenna_gain.a0, 0));
	if (phy->desired_txpower)
		b43_ppr_apply_max(ppr, INT_TO_Q52(phy->desired_txpower));
	b43_ppr_add(ppr, -6);
	b43_ppr_apply_min(ppr, INT_TO_Q52(8));
}

/*
 * Each core's target is the highest of its powers, as wl's (on the R6400
 * 0x60 - 6 = 0x5a, 92 - 6 = 0x56 on ch 1 and 11; a core with a lower
 * maxp2ga gets its own lower target, the others keep theirs). Each frame
 * goes out its rate's offset under the targets
 * (b43_phy_ht_rate_po_update()), the same for every core.
 */
static enum b43_txpwr_result
b43_phy_ht_op_recalc_txpower(struct b43_wldev *dev, bool ignore_tssi)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	struct b43_ppr *ppr = &phy_ht->tx_pwr_ppr;
	struct b43_ppr core_ppr;
	enum b43_band band;
	bool changed = false;
	int c;

	if (!b43_ppr_band(dev->phy.chandef->chan, &band))
		return B43_TXPWR_RES_DONE;
	b43_phy_ht_ppr(dev, ppr, band, 0x7);
	b43_phy_ht_rate_po_update(dev, b43_ppr_get_max(ppr));

	for (c = 0; c < 3; c++) {
		u8 target;

		b43_phy_ht_ppr(dev, &core_ppr, band, BIT(c));
		target = b43_ppr_get_max(&core_ppr);
		changed |= phy_ht->tx_pwr_target[c] != target;
		phy_ht->tx_pwr_target[c] = target;
	}
	return changed ? B43_TXPWR_RES_NEED_ADJUST : B43_TXPWR_RES_DONE;
}

/*
 * wl's temperature measurement: the 2059's 0x00c through 1, 3, 5 and 7,
 * eight RSSI readings of the first core at each, with the AFE of every
 * core overridden as for the TX calibration. What wl does with the
 * readings is not known; nothing is written from them in the captures.
 */
static void b43_phy_ht_tempsense(struct b43_wldev *dev)
{
	static const u8 t8[4] = { 0x0a, 0x0e, 0x02, 0x03 };
	static const u16 t8_val[4] = { 0xce, 0x03, 0x00, 0x20 };
	u16 r0c, t8s[4], afe, over, r1ae, save[3][4];
	int c, i, v;

	r0c = b43_radio_read(dev, R2059_C1 | 0x00c);
	for (i = 0; i < 4; i++)
		t8s[i] = b43_httab_read(dev, B43_HTTAB16(8, t8[i]));
	afe = b43_phy_read(dev, B43_PHY_HT_AFE_C1);
	over = b43_phy_read(dev, B43_PHY_HT_AFE_C1_OVER);
	r1ae = b43_phy_read(dev, 0x1ae);
	for (i = 0; i < 4; i++)
		b43_httab_write(dev, B43_HTTAB16(8, t8[i]), t8_val[i]);
	b43_phy_write(dev, 0x1ae, 0);
	b43_phy_mask(dev, B43_PHY_HT_AFE_C1, ~0x0080);
	b43_phy_set(dev, B43_PHY_HT_AFE_C1_OVER, 0x0080);
	b43_phy_mask(dev, B43_PHY_HT_AFE_C1, ~0x0040);
	b43_phy_set(dev, B43_PHY_HT_AFE_C1_OVER, 0x0040);

	for (v = 1; v <= 7; v += 2) {
		b43_radio_write(dev, R2059_C1 | 0x00c, v);
		for (c = 0; c < 3; c++) {
			save[c][0] = b43_phy_read(dev, B43_PHY_HT_AFE_C1 + c * 4);
			save[c][1] = b43_phy_read(dev, B43_PHY_HT_AFE_C1_OVER + c * 4);
			save[c][2] = b43_phy_read(dev, B43_PHY_EXTG(0x048 + c * 0x20));
			save[c][3] = b43_phy_read(dev, B43_PHY_EXTG(0x041 + c * 0x20));
		}
		for (c = 0; c < 3; c++) {
			b43_phy_mask(dev, B43_PHY_HT_AFE_C1 + c * 4, ~0x0100);
			b43_phy_mask(dev, B43_PHY_HT_AFE_C1 + c * 4, ~0x0400);
			b43_phy_set(dev, B43_PHY_HT_AFE_C1_OVER + c * 4, 0x0200);
			b43_phy_set(dev, B43_PHY_HT_AFE_C1_OVER + c * 4, 0x0400);
		}
		for (i = 0; i < 8; i++)
			b43_phy_read(dev, B43_PHY_HT_RSSI_C1);
		for (c = 0; c < 3; c++) {
			b43_phy_write(dev, B43_PHY_HT_AFE_C1 + c * 4, save[c][0]);
			b43_phy_write(dev, B43_PHY_HT_AFE_C1_OVER + c * 4, save[c][1]);
			b43_phy_write(dev, B43_PHY_EXTG(0x048 + c * 0x20), save[c][2]);
			b43_phy_write(dev, B43_PHY_EXTG(0x041 + c * 0x20), save[c][3]);
		}
	}

	b43_radio_write(dev, R2059_C1 | 0x00c, r0c);
	for (i = 0; i < 4; i++)
		b43_httab_write(dev, B43_HTTAB16(8, t8[i]), t8s[i]);
	b43_phy_write(dev, B43_PHY_HT_AFE_C1_OVER, over);
	b43_phy_write(dev, B43_PHY_HT_AFE_C1, afe);
	b43_phy_write(dev, 0x1ae, r1ae);
}

/*
 * A background noise sample, which wl asks for on every turn: the result
 * window cleared, then the command bit written alone. The microcode answers
 * with B43_IRQ_NOISESAMPLE_OK, and the core calls
 * b43_phy_ht_op_noise_sample_done().
 */
static void b43_phy_ht_noise_sample_request(struct b43_wldev *dev)
{
	u16 off;

	for (off = 0x0308; off <= 0x0312; off += 2)
		b43_shm_write16(dev, B43_SHM_SHARED, off, 0);
	b43_write32(dev, B43_MMIO_MACCMD, B43_MACCMD_BGNOISE);
}

/* The sample: 0x008c, then a 32-bit cell per core from 0x0308, and 0x0314 */
static void b43_phy_ht_op_noise_sample_done(struct b43_wldev *dev)
{
	u16 off;

	b43_shm_read16(dev, B43_SHM_SHARED, 0x008c);
	for (off = 0x0308; off <= 0x0314; off += 2)
		b43_shm_read16(dev, B43_SHM_SHARED, off);
}

/*
 * The CRS minimum power wl's watchdog keeps, from the R6400 v1's captures
 * (docs/ht-retrace-todo.md, "The watchdog's 0x280 and 0x283"): two turns in
 * a row with the glitches and bad PLCPs over the threshold raise the index
 * by 16, each further one again; otherwise, two turns after the last write,
 * it goes down by 1. The threshold lies between 336 and 376 in the
 * captures; 376 is the lowest count they show over it. The cap is the
 * N-PHY's in brcmsmac, NPHY_NOISE_CRSMINPWR_ARRAY_MAX_INDEX_REV_7, which no
 * capture reaches.
 */
#define B43_PHY_HT_GLITCH_HIGH		376
#define B43_PHY_HT_CRSMIN_IDX_MAX	56

static void b43_phy_ht_crsmin_write(struct b43_wldev *dev)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	u8 val = (phy_ht->crsmin_base * 16 + 11 * phy_ht->crsmin_idx) / 16;

	b43_phy_maskset(dev, 0x280, 0xff00, val);
	b43_phy_maskset(dev, 0x283, 0xff00, val);
	phy_ht->crsmin_since = 0;
}

static void b43_phy_ht_crsmin_update(struct b43_wldev *dev)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;

	if (phy_ht->glitch_high == 3) {
		phy_ht->crsmin_idx = min(phy_ht->crsmin_idx + 16,
					 (unsigned int)B43_PHY_HT_CRSMIN_IDX_MAX);
		b43_phy_ht_crsmin_write(dev);
	} else if (++phy_ht->crsmin_since >= 2) {
		if (phy_ht->crsmin_idx)
			phy_ht->crsmin_idx--;
		b43_phy_ht_crsmin_write(dev);
	}
}

/*
 * The statistics wl reads on every turn: four macstat counters, the
 * rxcrsglitch, bphy_rxcrsglitch, rxbadplcp and bphy_badplcp, the block at
 * 0x06c0, and its first six 32-bit counters high, low, high. The first four
 * give the turn's OFDM glitches and bad PLCPs, since the turn before or,
 * after the counters were reset, since then.
 */
static void b43_phy_ht_wd_stats(struct b43_wldev *dev)
{
	static const u16 macstat[] = { 0x010e, 0x0158, 0x010c, 0x015e };
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	u16 cnt[ARRAY_SIZE(macstat)], d[ARRAY_SIZE(macstat)];
	bool reset;
	u16 off;
	int i;

	for (i = 0; i < ARRAY_SIZE(macstat); i++)
		cnt[i] = b43_shm_read16(dev, B43_SHM_SHARED, macstat[i]);
	reset = !phy_ht->glitch_prev_valid || cnt[0] < phy_ht->glitch_prev[0];
	for (i = 0; i < ARRAY_SIZE(macstat); i++)
		d[i] = reset ? cnt[i] : cnt[i] - phy_ht->glitch_prev[i];
	memcpy(phy_ht->glitch_prev, cnt, sizeof(cnt));
	phy_ht->glitch_prev_valid = true;
	phy_ht->glitch_high = (phy_ht->glitch_high << 1 |
		((int)d[0] - d[1] + d[2] - d[3] >= B43_PHY_HT_GLITCH_HIGH)) & 3;

	for (off = 0x06c0; off <= 0x06e2; off += 2)
		b43_shm_read16(dev, B43_SHM_SHARED, off);
	for (off = 0x06c0; off <= 0x06d4; off += 4) {
		b43_shm_read16(dev, B43_SHM_SHARED, off + 2);
		b43_shm_read16(dev, B43_SHM_SHARED, off);
		b43_shm_read16(dev, B43_SHM_SHARED, off + 2);
	}
}

/* The temperature measurement, in a MAC suspend of its own */
static void b43_phy_ht_wd_tempsense(struct b43_wldev *dev)
{
	b43_mac_suspend(dev);
	b43_phy_ht_tempsense(dev);
	b43_mac_enable(dev);
}

/*
 * wl's 1 s watchdog: after the core's part (b43_watchdog_poll()), a MAC
 * suspend in which it updates the CRS minimum power, then it asks for a
 * noise sample, reads its statistics and the TSF. On the 17th and 18th of
 * every 30 ticks of its timer, counted from the driver's first init, it
 * measures the temperature: on the 17th after the TSF, on the 18th right
 * after the request, in every capture.
 */
static void b43_phy_ht_op_pwork_1sec(struct b43_wldev *dev)
{
	struct b43_phy_ht *phy_ht = dev->phy.ht;
	unsigned int tick = ++phy_ht->wd_ticks % 30;
	u64 tsf;

	b43_watchdog_poll(dev);
	b43_mac_suspend(dev);
	b43_phy_ht_crsmin_update(dev);
	b43_mac_enable(dev);
	b43_phy_ht_noise_sample_request(dev);
	if (tick == 18)
		b43_phy_ht_wd_tempsense(dev);
	b43_phy_ht_wd_stats(dev);
	b43_tsf_read(dev, &tsf);
	if (tick == 17)
		b43_phy_ht_wd_tempsense(dev);
}

/*
 * The rate blocks wl gives a power offset, in its order, and the rate's index
 * in its row of the PPR.
 */
static const struct b43_phy_ht_rate_po_block {
	u8 rate;
	u8 idx;
} b43_phy_ht_rate_po_blocks[] = {
	{ B43_CCK_RATE_1MB, 0 }, { B43_CCK_RATE_2MB, 1 },
	{ B43_CCK_RATE_5MB, 2 }, { B43_OFDM_RATE_6MB, 0 },
	{ B43_OFDM_RATE_9MB, 1 }, { B43_CCK_RATE_11MB, 3 },
	{ B43_OFDM_RATE_12MB, 2 }, { B43_OFDM_RATE_18MB, 3 },
	{ B43_OFDM_RATE_24MB, 4 }, { B43_OFDM_RATE_36MB, 5 },
	{ B43_OFDM_RATE_48MB, 6 }, { B43_OFDM_RATE_54MB, 7 },
};

/* A rate block's power offset under the target, in half dB */
#define B43_HT_RT_TXPWR_PO	20

/*
 * Each legacy rate's offset into its rate block, CCK on 2.4 GHz only: as wl
 * before it sets the control up again. On the R6400 at ch 6, 36, 48 and
 * 54 Mb/s at 2, 4 and 6, the nibbles of legofdmbw202gpo.
 */
static void b43_phy_ht_rate_po_write(struct b43_wldev *dev)
{
	const struct b43_phy_ht *phy_ht = dev->phy.ht;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b43_phy_ht_rate_po_blocks); i++) {
		const struct b43_phy_ht_rate_po_block *r =
			&b43_phy_ht_rate_po_blocks[i];
		bool cck = b43_is_cck_rate(r->rate);
		u16 block;
		u8 po;

		if (cck && !b43_ppr_has_cck(&phy_ht->tx_pwr_ppr))
			continue;
		if (cck)
			po = phy_ht->rate_po_cck[r->idx];
		else
			po = phy_ht->rate_po_ofdm[B43_PPR_BW_20][B43_PPR_SISO]
						 [r->idx];
		block = b43_rate_block(dev, r->rate);
		b43_shm_write16(dev, B43_SHM_SHARED, block + B43_HT_RT_TXPWR_PO,
				po);
	}
}

/*
 * As wl does when its target changes: it reads each core's estimate at
 * index 2 three times, writes the rate offsets, sets the control up again
 * and turns it on.
 */
static void b43_phy_ht_op_adjust_txpower(struct b43_wldev *dev)
{
	int i, c;

	/* From the TX power work too, with the MAC running; nests in bss_start */
	b43_mac_suspend(dev);
	for (i = 0; i < 3; i++)
		for (c = 0; c < 3; c++)
			b43_httab_read(dev, B43_HTTAB8(26 + c, 2));
	b43_phy_ht_rate_po_write(dev);
	b43_phy_ht_tx_power_ctl_setup(dev);
	b43_phy_ht_tx_power_ctl(dev, true);
	b43_mac_enable(dev);
}

/**************************************************
 * TX I/Q and LO calibration
 **************************************************/

/*
 * The N-PHY's tone (b43_nphy_gen_load_samples()), loaded into table 0x11
 * as wl does on the HT-PHY: 2500 kHz at 250 for the TX calibration.
 */
static u16 b43_phy_ht_load_tone(struct b43_wldev *dev, u32 freq, u16 max)
{
	u16 bw = b43_is_40mhz(dev) ? 40 : 20;
	u16 len = bw << 3;
	s32 rot = b43_tone_rot(freq, bw);
	s32 angle = 0;
	u32 *data;
	int i;

	data = kzalloc_objs(*data, len);
	if (!data)
		return 0;
	for (i = 0; i < len; i++, angle += rot)
		data[i] = b43_tone_pack10(b43_tone_sample(angle, max));
	b43_httab_write_bulk(dev, B43_HTTAB32(0x11, 0), len, data);
	kfree(data);
	return len;
}

static void b43_phy_ht_txcal_ladder(struct b43_wldev *dev, u16 bbmult)
{
	unsigned int i;
	u16 lo, iq;

	for (i = 0; i < B43_TXCAL_LADDER_STEPS; i++) {
		b43_txcal_ladder(i, bbmult, &lo, &iq);
		b43_httab_write(dev, B43_HTTAB16(13, i), lo);
		b43_httab_write(dev, B43_HTTAB16(13, 0x20 + i), iq);
	}
}

/* The N-PHY rev 3 full calibration's commands, and the third core's */
static const u16 b43_phy_ht_txiqlo_cmds[] = {
	0x8434, 0x8334, 0x8084, 0x8267, 0x8056, 0x8234,
	0x9434, 0x9334, 0x9084, 0x9267, 0x9056, 0x9234,
	0xa434, 0xa334, 0xa084, 0xa267, 0xa056, 0xa234,
};

struct b43_phy_ht_txcal_save {
	u16 radio[3][8];
	u16 afe[3], afe_over[3], t8[3];
	u16 rfctl[3][3];
	u16 bbcfg;
	u16 classifier;
	u16 clip[3];
	u16 gain[3], bbmult[3];
};

/* The 2059's registers of each core wl saves, in its order */
static const u16 b43_phy_ht_txcal_radio[8] = {
	0x155, 0x159, 0x15a, 0x15b, 0x156, 0x157, 0x15c, 0x158,
};

/*
 * As wl sets the PHY and the radio up for the calibration, in its order.
 * Where it writes a register back unchanged from 0, the field it means is
 * not known: those writes keep the register as it is.
 */
static void b43_phy_ht_txcal_setup(struct b43_wldev *dev,
				   struct b43_phy_ht_txcal_save *sv)
{
	static const u16 routing[3] = { R2059_C1, R2059_C2, R2059_C3 };
	static const u16 afe[3][2] = {
		{ B43_PHY_HT_AFE_C1, B43_PHY_HT_AFE_C1_OVER },
		{ B43_PHY_HT_AFE_C2, B43_PHY_HT_AFE_C2_OVER },
		{ B43_PHY_HT_AFE_C3, B43_PHY_HT_AFE_C3_OVER },
	};
	/*
	 * The radio's loopback: 0x155, 0x15a, 0x159 and 0x15b differ at
	 * 5 GHz, and the gain is TX gain index 25 there, 0 at 2.4 GHz
	 * (wl on an Apple BCM4331, traced on channels 6, 36 and 149; the
	 * same on both 5 GHz channels).
	 */
	bool ghz5 = b43_current_band(dev->wl) == NL80211_BAND_5GHZ;
	u32 gain[3];
	int c, i;

	for (c = 0; c < 3; c++)
		gain[c] = b43_httab_read(dev, B43_HTTAB32(26, 0xc0 + (ghz5 ? 25 : 0)));

	sv->classifier = b43_phy_ht_classifier(dev, 0, 0);
	b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN |
				   B43_PHY_HT_CLASS_CTL_OFDM_EN, 0);
	b43_phy_ht_read_clip_detection(dev, sv->clip);
	for (c = 0; c < 3; c++)
		b43_phy_write(dev, B43_PHY_HT_C1_CLIP1THRES + c * 0x40, 0xffff);
	b43_phy_ht_reset_cca(dev);

	for (c = 0; c < 3; c++) {
		for (i = 0; i < 8; i++)
			sv->radio[c][i] = b43_radio_read(dev, routing[c] |
						b43_phy_ht_txcal_radio[i]);
		b43_radio_write(dev, routing[c] | 0x156, 0x43);
		b43_radio_write(dev, routing[c] | 0x157, 0x55);
		b43_radio_write(dev, routing[c] | 0x158, 0);
		b43_radio_write(dev, routing[c] | 0x15c, 0);
		b43_radio_write(dev, routing[c] | 0x155, ghz5 ? 0x0a : 0x06);
		b43_radio_write(dev, routing[c] | 0x15a, ghz5 ? 0x31 : 0x00);
		b43_radio_write(dev, routing[c] | 0x159, ghz5 ? 0x04 : 0x06);
		b43_radio_write(dev, routing[c] | 0x15b, ghz5 ? 0x00 : 0x31);
	}

	for (c = 0; c < 3; c++) {
		u16 rf = B43_PHY_EXTG(0x040 + c * 0x20);

		sv->afe[c] = b43_phy_read(dev, afe[c][0]);
		sv->afe_over[c] = b43_phy_read(dev, afe[c][1]);
		b43_phy_mask(dev, afe[c][0], ~0x0100);
		b43_phy_mask(dev, afe[c][0], ~0x0400);
		/*
		 * The overridden bit 9 as wl has it: wl's AFE value is 0x0fcd,
		 * b43's 0x00cd. Left clear, the engine returns zeros or
		 * garbage on an Apple BCM4331, and the LO correction it applies
		 * ruins every frame.
		 */
		b43_phy_set(dev, afe[c][0], 0x0200);
		b43_phy_set(dev, afe[c][1], 0x0200);
		b43_phy_set(dev, afe[c][1], 0x0400);
		sv->t8[c] = b43_httab_read(dev, B43_HTTAB16(8, 3 + c * 0x10));
		b43_httab_write(dev, B43_HTTAB16(8, 3 + c * 0x10), 0);

		sv->rfctl[c][0] = b43_phy_read(dev, rf + 0xc);
		b43_phy_mask(dev, rf + 0xc, 0xffff);
		b43_phy_mask(dev, rf + 0xc, 0xffff);
		b43_phy_mask(dev, rf + 0xc, 0xffff);
		b43_phy_set(dev, rf + 0xc, 0x0080);
		b43_phy_set(dev, rf + 0xc, 0x1000);
		b43_phy_set(dev, rf + 0xc, 0x0400);
		sv->rfctl[c][1] = b43_phy_read(dev, rf + 0x4);
		sv->rfctl[c][2] = b43_phy_read(dev, rf);
		b43_phy_mask(dev, rf + 0x4, 0xffff);
		b43_phy_set(dev, rf, 0x0002);
	}

	sv->bbcfg = b43_phy_read(dev, B43_PHY_HT_BBCFG);
	b43_phy_mask(dev, B43_PHY_HT_BBCFG, 0xffff);

	for (c = 0; c < 3; c++) {
		sv->gain[c] = b43_httab_read(dev, B43_HTTAB16(7, 0x110 + c));
		b43_httab_write(dev, B43_HTTAB16(7, 0x110 + c), gain[c] >> 16);
		b43_phy_read(dev, B43_PHY_EXTG(0x108));
		b43_phy_mask(dev, B43_PHY_EXTG(0x108), 0);
		sv->bbmult[c] = b43_httab_read(dev, B43_HTTAB16(13, 0x63 + c * 4));
		b43_httab_write(dev, B43_HTTAB16(13, 0x63 + c * 4), gain[c] & 0xff);
		b43_httab_write(dev, B43_HTTAB16(13, 0x73 + c * 4), gain[c] & 0xff);
	}
}

static void b43_phy_ht_txcal_restore(struct b43_wldev *dev,
				     const struct b43_phy_ht_txcal_save *sv)
{
	static const u16 routing[3] = { R2059_C1, R2059_C2, R2059_C3 };
	static const u16 afe[3][2] = {
		{ B43_PHY_HT_AFE_C1, B43_PHY_HT_AFE_C1_OVER },
		{ B43_PHY_HT_AFE_C2, B43_PHY_HT_AFE_C2_OVER },
		{ B43_PHY_HT_AFE_C3, B43_PHY_HT_AFE_C3_OVER },
	};
	int c, i;

	b43_phy_ht_reset_cca(dev);
	b43_phy_write(dev, B43_PHY_HT_IQLOCAL_CMDGCTL, 0);
	for (c = 0; c < 3; c++) {
		b43_phy_mask(dev, B43_PHY_EXTG(0x108), 0);
		b43_httab_write(dev, B43_HTTAB16(7, 0x110 + c), sv->gain[c]);
		b43_httab_write(dev, B43_HTTAB16(13, 0x63 + c * 4), sv->bbmult[c]);
		b43_httab_write(dev, B43_HTTAB16(13, 0x73 + c * 4), sv->bbmult[c]);
	}
	for (c = 0; c < 3; c++) {
		u16 rf = B43_PHY_EXTG(0x040 + c * 0x20);

		b43_phy_write(dev, afe[c][0], sv->afe[c]);
		b43_phy_write(dev, afe[c][1], sv->afe_over[c]);
		b43_httab_write(dev, B43_HTTAB16(8, 3 + c * 0x10), sv->t8[c]);
		b43_phy_write(dev, rf + 0xc, sv->rfctl[c][0]);
		b43_phy_write(dev, rf + 0x4, sv->rfctl[c][1]);
		b43_phy_write(dev, rf, sv->rfctl[c][2]);
	}
	b43_phy_write(dev, B43_PHY_HT_BBCFG, sv->bbcfg);
	b43_phy_ht_reset_cca(dev);
	for (c = 0; c < 3; c++)
		for (i = 0; i < 8; i++)
			b43_radio_write(dev, routing[c] |
					b43_phy_ht_txcal_radio[i],
					sv->radio[c][i]);
	b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN |
				   B43_PHY_HT_CLASS_CTL_OFDM_EN,
			      sv->classifier);
	b43_phy_ht_write_clip_detection(dev, sv->clip);
}

/*
 * The TX I/Q and LO calibration as wl runs it at the start of the BSS: the
 * N-PHY rev 3 full calibration on three cores, with the coefficients in
 * table 13 (eight per core from 0x40, the engine's results seven per core
 * from 0x80) and the best ones written to 0x60/0x70 of each core.
 */
static void b43_phy_ht_cal_tx_iq_lo(struct b43_wldev *dev)
{
	struct b43_phy_ht_txcal_save sv;
	u16 coef[3][4] = { };
	bool laddered[3] = { };
	int c, i, n;

	b43_phy_ht_txcal_setup(dev, &sv);

	b43_phy_write(dev, B43_PHY_HT_IQLOCAL_CMDGCTL, 0x8ad9);
	for (c = 0; c < 3; c++) {
		b43_httab_write_few(dev, B43_HTTAB16(13, 0x40 + c * 8), 2, 0, 0);
		for (i = 3; i < 6; i++)
			b43_httab_write(dev, B43_HTTAB16(13, 0x40 + c * 8 + i), 0);
	}

	n = b43_phy_ht_load_tone(dev, b43_is_40mhz(dev) ? 5000 : 2500, 250);
	b43_phy_ht_run_samples(dev, n, 0xffff, 0, true);

	for (i = 0; i < ARRAY_SIZE(b43_phy_ht_txiqlo_cmds); i++) {
		u16 cmd = b43_phy_ht_txiqlo_cmds[i];
		u16 core = (cmd & 0x3000) >> 12;
		u16 type = (cmd & 0x0f00) >> 8;
		u16 cb = 0x40 + core * 8, rb = 0x80 + core * 7;
		int k;

		if (!laddered[core]) {
			b43_phy_ht_txcal_ladder(dev, 0x40);
			laddered[core] = true;
		}
		b43_phy_write(dev, B43_PHY_HT_IQLOCAL_CMDNNUM,
			      b43_is_40mhz(dev) ? 0x7987 : 0x6876);
		if (type == 4)
			b43_httab_write(dev, B43_HTTAB16(13, cb + 3), 0);
		if (type == 3 || type == 4)
			b43_httab_write(dev, B43_HTTAB16(13, cb + type), 0);
		b43_phy_write(dev, B43_PHY_HT_IQLOCAL_CMD, cmd);
		for (k = 0; k < 2000; k++) {
			if (!(b43_phy_read(dev, B43_PHY_HT_IQLOCAL_CMD) & 0xc000))
				break;
			udelay(10);
		}
		if (type == 0) {
			u16 r[2];

			b43_httab_read_bulk(dev, B43_HTTAB16(13, rb), 2, r);
			b43_httab_write_bulk(dev, B43_HTTAB16(13, cb), 2, r);
			coef[core][0] = r[0];
			coef[core][1] = r[1];
		} else {
			u16 off = type == 2 ? 3 : type + 1;
			u16 r = b43_httab_read(dev, B43_HTTAB16(13, rb + off));

			b43_httab_write(dev, B43_HTTAB16(13, cb + off), r);
			if (type == 2)
				coef[core][2] = r;
		}
	}

	b43dbg(dev->wl, "HT-PHY TX I/Q LO cal ch %u: %04x/%04x lo %04x, %04x/%04x lo %04x, %04x/%04x lo %04x\n",
	       dev->phy.channel, coef[0][0], coef[0][1], coef[0][2],
	       coef[1][0], coef[1][1], coef[1][2],
	       coef[2][0], coef[2][1], coef[2][2]);
	for (c = 0; c < 3; c++) {
		b43_httab_write_bulk(dev, B43_HTTAB16(13, 0x60 + c * 4), 2, coef[c]);
		b43_httab_write_bulk(dev, B43_HTTAB16(13, 0x70 + c * 4), 2, coef[c]);
		b43_httab_write(dev, B43_HTTAB16(13, 0x62 + c * 4), coef[c][2]);
		b43_httab_write(dev, B43_HTTAB16(13, 0x72 + c * 4), coef[c][2]);
	}

	b43_phy_ht_stop_playback(dev);
	b43_phy_ht_txcal_restore(dev, &sv);
}

/**************************************************
 * RX I/Q calibration
 **************************************************/

struct b43_phy_ht_iq_est {
	u32 i_pwr, q_pwr;
	s32 iq_prod;
};

/*
 * The I/Q estimator, as wl drives it; its accumulators per core from 0x12c,
 * 0x134 and 0x13a: the I/Q product, then the Q power, then the I power,
 * high word first.
 */
static void b43_phy_ht_rx_iq_est(struct b43_wldev *dev,
				 struct b43_phy_ht_iq_est *est, u16 samps)
{
	u16 st;
	int c;

	b43_phy_read(dev, 0x0b1);
	b43_phy_write(dev, 0x12b, samps);
	b43_phy_maskset(dev, 0x12a, ~0xff, 32);
	b43_phy_mask(dev, 0x129, ~0x2);
	b43_phy_set(dev, 0x129, 0x1);
	if (read_poll_timeout_atomic(b43_phy_read, st, !(st & 0x1), 10, 10000,
				     false, dev, 0x129))
		b43err(dev->wl, "HT-PHY: RX I/Q estimate timeout\n");
	for (c = 0; c < 3; c++) {
		static const u16 base[3] = { 0x12c, 0x134, 0x13a };
		u16 b = base[c];

		est[c].q_pwr = b43_phy_read(dev, b + 3) << 16;
		est[c].q_pwr |= b43_phy_read(dev, b + 2);
		est[c].i_pwr = b43_phy_read(dev, b + 5) << 16;
		est[c].i_pwr |= b43_phy_read(dev, b + 4);
		est[c].iq_prod = b43_phy_read(dev, b + 1) << 16;
		est[c].iq_prod |= b43_phy_read(dev, b);
	}
}

/* brcmsmac's nphy_ipa_rxcal_gaintbl_2GHz_rev7: lpf_biq0, lna2, txpwrindex */
static const u8 b43_phy_ht_rxcal_gain[6][3] = {
	{ 0, 0, 10 }, { 0, 1, 10 }, { 1, 2, 10 },
	{ 1, 3, 10 }, { 4, 3, 10 }, { 6, 3, 10 },
};

/*
 * The RX gain override of a core, as wl writes it: mix TIA gain 3, LNA2,
 * LNA1 0 to 0x845, the LPF gains to 0x847, then the three enables. The
 * captures show biq1 at 0 only; its place in 0x847 is brcmsmac's rev 7
 * one relative to biq0.
 */
static void b43_phy_ht_rxcal_gain_set(struct b43_wldev *dev, int core,
				      int idx, u16 biq1)
{
	u16 rf = B43_PHY_EXTG(0x040 + core * 0x20);

	b43_phy_write(dev, rf + 0x5, 3 << 4 | b43_phy_ht_rxcal_gain[idx][1] << 2);
	b43_phy_write(dev, rf + 0x7, biq1 << 4 | b43_phy_ht_rxcal_gain[idx][0]);
	b43_phy_set(dev, rf, 0x0800);
	b43_phy_set(dev, rf, 0x1000);
	b43_phy_set(dev, rf, 0x2000);
}

struct b43_phy_ht_rxcal_save {
	u16 bbcfg, bbmult[3], gain[3], afe, afe_over, r801, r297;
	u16 rfctl[7];
	u16 radio[9];
};

/* The 2059's registers of a core wl saves for the RX calibration */
static const u16 b43_phy_ht_rxcal_radio[9] = {
	0x15e, 0x15d, 0x160, 0x15f, 0x172, 0x173, 0x174, 0x09b, 0x0a6,
};

/* The RF controls of a core wl saves, offsets from 0x840 + 0x20 * core */
static const u8 b43_phy_ht_rxcal_rfctl[7] = { 0xc, 0x4, 0x0, 0x9, 0x2, 0xa, 0x3 };

/*
 * As wl sets a core up for its RX calibration. Where it writes a register
 * back unchanged from 0, the field it means is not known: those writes keep
 * the register as it is.
 */
static void b43_phy_ht_rxcal_setup(struct b43_wldev *dev, int core,
				   struct b43_phy_ht_rxcal_save *sv)
{
	static const u16 routing[3] = { R2059_C1, R2059_C2, R2059_C3 };
	static const u8 lna2[3] = { 0x02, 0x03, 0x29 };
	u16 afe = B43_PHY_HT_AFE_C1 + core * 4;
	u16 over = B43_PHY_HT_AFE_C1_OVER + core * 4;
	u16 rf = B43_PHY_EXTG(0x040 + core * 0x20);
	u16 r = routing[core];
	int c, i;

	sv->bbcfg = b43_phy_read(dev, B43_PHY_HT_BBCFG);
	b43_phy_mask(dev, B43_PHY_HT_BBCFG, 0xffff);
	for (c = 0; c < 3; c++)
		sv->bbmult[c] = b43_httab_read(dev, B43_HTTAB16(13, 0x63 + c * 4));
	b43_httab_read_bulk(dev, B43_HTTAB16(7, 0x110), 3, sv->gain);

	sv->afe = b43_phy_read(dev, afe);
	sv->afe_over = b43_phy_read(dev, over);
	b43_phy_mask(dev, afe, ~0x0004);
	b43_phy_set(dev, over, 0x0004);
	b43_phy_mask(dev, afe, 0xffff);
	b43_phy_set(dev, over, 0x0040);

	sv->r801 = b43_phy_read(dev, B43_PHY_HT_RF_SEQ_CORE);
	b43_phy_mask(dev, B43_PHY_HT_RF_SEQ_CORE, ~0x7000);
	b43_phy_maskset(dev, B43_PHY_HT_RF_SEQ_CORE, ~0x0007, BIT(core));

	sv->rfctl[0] = b43_phy_read(dev, rf + 0xc);
	b43_phy_mask(dev, rf + 0xc, 0xffff);
	b43_phy_mask(dev, rf + 0xc, 0xffff);
	b43_phy_set(dev, rf + 0xc, 0x1000);
	b43_phy_set(dev, rf + 0xc, 0x0040);
	b43_phy_mask(dev, rf + 0xc, 0xffff);
	b43_phy_set(dev, rf + 0xc, 0x0400);
	for (i = 1; i < 7; i++)
		sv->rfctl[i] = b43_phy_read(dev, rf + b43_phy_ht_rxcal_rfctl[i]);
	b43_phy_mask(dev, rf + 0x4, 0xffff);
	b43_phy_mask(dev, rf + 0x4, 0xffff);
	b43_phy_set(dev, rf, 0x0002);
	b43_phy_set(dev, rf, 0x0100);
	b43_phy_mask(dev, rf + 0x9, 0xffff);
	b43_phy_set(dev, rf + 0x9, 0x0400);
	b43_phy_mask(dev, rf + 0x9, 0xffff);
	b43_phy_maskset(dev, rf + 0x9, ~0x0020, b43_is_40mhz(dev) ? 0x20 : 0);
	b43_phy_set(dev, rf + 0x2, 0x0020);
	b43_phy_set(dev, rf + 0x2, 0x0040);
	b43_phy_set(dev, rf + 0x2, 0x0080);
	b43_phy_set(dev, rf + 0x2, 0x0004);
	b43_phy_set(dev, rf + 0xa, 0x0001);
	b43_phy_set(dev, rf + 0xa, 0x0008);
	b43_phy_set(dev, rf + 0x3, 0x0001);
	b43_phy_set(dev, rf + 0x3, 0x0008);

	sv->r297 = b43_phy_read(dev, 0x297 + core * 4);
	b43_phy_mask(dev, 0x297 + core * 4, 0xffff);

	for (i = 0; i < 9; i++)
		sv->radio[i] = b43_radio_read(dev, r | b43_phy_ht_rxcal_radio[i]);
	b43_radio_write(dev, r | 0x15e, 3);
	b43_radio_write(dev, r | 0x15d, 0x7f);
	b43_radio_read(dev, r | 0x172);
	b43_radio_write(dev, r | 0x172, 0);
	b43_radio_write(dev, r | 0x173, 0x27);
	b43_radio_write(dev, r | 0x174, 0x27);
	b43_radio_write(dev, r | 0x09b, 0x24);
	b43_radio_write(dev, r | 0x0a6, 2);

	b43_phy_read(dev, 0x410);
	b43_httab_read(dev, B43_HTTAB16(lna2[core], 0x23));
	b43_httab_read(dev, B43_HTTAB32(26, 0xf2));
}

static void b43_phy_ht_rxcal_restore(struct b43_wldev *dev, int core,
				     const struct b43_phy_ht_rxcal_save *sv)
{
	static const u16 routing[3] = { R2059_C1, R2059_C2, R2059_C3 };
	u16 rf = B43_PHY_EXTG(0x040 + core * 0x20);
	int c, i;

	b43_phy_ht_reset_cca(dev);
	for (i = 0; i < 9; i++)
		b43_radio_write(dev, routing[core] | b43_phy_ht_rxcal_radio[i],
				sv->radio[i]);
	b43_phy_write(dev, B43_PHY_HT_BBCFG, sv->bbcfg);
	b43_phy_ht_reset_cca(dev);
	for (c = 0; c < 3; c++) {
		b43_httab_write(dev, B43_HTTAB16(13, 0x63 + c * 4), sv->bbmult[c]);
		b43_httab_write(dev, B43_HTTAB16(13, 0x73 + c * 4), sv->bbmult[c]);
	}
	b43_httab_write_bulk(dev, B43_HTTAB16(7, 0x110), 3, sv->gain);
	b43_phy_write(dev, B43_PHY_HT_AFE_C1 + core * 4, sv->afe);
	b43_phy_write(dev, B43_PHY_HT_AFE_C1_OVER + core * 4, sv->afe_over);
	b43_phy_write(dev, B43_PHY_HT_RF_SEQ_CORE, sv->r801);
	for (i = 0; i < 7; i++)
		b43_phy_write(dev, rf + b43_phy_ht_rxcal_rfctl[i], sv->rfctl[i]);
	b43_phy_write(dev, 0x297 + core * 4, sv->r297);
	b43_phy_ht_force_rf_sequence(dev, B43_PHY_HT_RF_SEQ_TRIG_RST2RX);
}

/*
 * The RX I/Q calibration as wl runs it after the TX one: brcmsmac's rev 7
 * one on three cores. For each core the TX gain of index 10 loops a tone of
 * 2000 kHz at 181 back, the RX gain is searched over the rev 7 table as
 * brcmsmac does, and the compensation is computed from a 0x4000 sample
 * estimate and written to 0x9a-0x9f.
 */
static void b43_phy_ht_cal_rx_iq(struct b43_wldev *dev)
{
	struct b43_phy_ht_rxcal_save sv;
	struct b43_phy_ht_iq_est est[3];
	u16 rx_tone = b43_is_40mhz(dev) ? 4000 : 2000;
	u16 cls, clip[3], comp[6];
	int core, c, n;

	cls = b43_phy_ht_classifier(dev, 0, 0);
	b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN |
				   B43_PHY_HT_CLASS_CTL_OFDM_EN, 0);
	b43_phy_ht_read_clip_detection(dev, clip);
	for (c = 0; c < 3; c++)
		b43_phy_write(dev, B43_PHY_HT_C1_CLIP1THRES + c * 0x40, 0xffff);
	b43_phy_ht_reset_cca(dev);
	b43_phy_ht_force_rf_sequence(dev, B43_PHY_HT_RF_SEQ_TRIG_RST2RX);
	for (c = 0; c < 6; c++)
		b43_phy_write(dev, 0x9a + c, 0);

	for (core = 0; core < 3; core++) {
		struct b43_rxcal_gain g;
		u32 pwr;
		bool done = false;
		u16 biq1;
		s32 a, b;

		b43_rxcal_gain_init(&g, 3,
				    ARRAY_SIZE(b43_phy_ht_rxcal_gain) - 1);
		b43_phy_ht_rxcal_setup(dev, core, &sv);
		b43_phy_ht_rxcal_gain_set(dev, core, g.idx, 0);
		b43_phy_ht_tx_gain_fix(dev, b43_phy_ht_rxcal_gain[g.idx][2]);

		while (!done) {
			n = b43_phy_ht_load_tone(dev, rx_tone, 181);
			b43_phy_ht_run_samples(dev, n, 0xffff, 0, false);
			b43_phy_ht_rx_iq_est(dev, est, 0x400);
			pwr = b43_tone_pwr(est[core].i_pwr, est[core].q_pwr,
					   0x400);
			done = b43_rxcal_gain_step(&g, pwr);
			b43_phy_ht_stop_playback(dev);
			b43_phy_ht_reset_cca(dev);
			if (!done) {
				b43_phy_ht_rxcal_gain_set(dev, core, g.idx, 0);
				b43_phy_ht_tx_gain_fix(dev,
					b43_phy_ht_rxcal_gain[g.idx][2]);
			}
		}
		biq1 = b43_rxcal_gain_biq1(b43_phy_ht_rxcal_gain[g.optim][0], 0,
					   b43_rxcal_gain_delta(&g));
		b43_phy_ht_rxcal_gain_set(dev, core, g.optim, biq1);
		b43_phy_ht_tx_gain_fix(dev, b43_phy_ht_rxcal_gain[g.optim][2]);

		n = b43_phy_ht_load_tone(dev, rx_tone, 181);
		b43_phy_ht_run_samples(dev, n, 0xffff, 0, false);
		for (c = 0; c < 6; c++)
			comp[c] = b43_phy_read(dev, 0x9a + c);
		b43_phy_ht_rx_iq_est(dev, est, 0x4000);
		b43_phy_write(dev, 0x9a + core * 2, 0);
		b43_phy_write(dev, 0x9b + core * 2, 0);
		if (b43_rx_iq_comp(est[core].iq_prod, est[core].i_pwr,
				   est[core].q_pwr, &a, &b) == B43_RX_IQ_COMP_OK) {
			comp[core * 2] = a & 0x3ff;
			comp[core * 2 + 1] = b & 0x3ff;
		}
		for (c = 0; c < 6; c++)
			b43_phy_write(dev, 0x9a + c, comp[c]);
		b43_phy_ht_stop_playback(dev);
		b43_phy_ht_rxcal_restore(dev, core, &sv);
	}

	b43_phy_ht_classifier(dev, B43_PHY_HT_CLASS_CTL_CCK_EN |
				   B43_PHY_HT_CLASS_CTL_OFDM_EN, cls);
	b43_phy_ht_write_clip_detection(dev, clip);
	b43_httab_write(dev, B43_HTTAB16(13, 0x5f), 0xacdc);
}

/*
 * One calibration pass of wl's at the start of the BSS: the TX power
 * control off with its indices kept, the idle TSSI measured and the
 * control set up again, the TX I/Q and LO and the RX I/Q calibrations,
 * and the control on.
 */
static void b43_phy_ht_cal_pass(struct b43_wldev *dev)
{
	b43_phy_ht_tx_power_ctl(dev, false);
	b43_phy_ht_tx_power_ctl_idle_tssi(dev, b43_phy_ht_tssi_searched(dev));
	b43_phy_ht_tx_power_ctl_setup(dev);
	b43_phy_ht_cal_tx_iq_lo(dev);
	b43_phy_ht_cal_rx_iq(dev);
	b43_phy_ht_tx_power_ctl(dev, true);
}

/*
 * The calibrations that close a channel switch, as wl runs them after the
 * later init of its down and up (b43_phy_recycle()) when the BSS starts:
 * the channel's target, the TX power twice, a calibration pass, the power
 * again and a second pass. Then the MAC goes on.
 */
static void b43_phy_ht_op_channel_calibrate(struct b43_wldev *dev,
					     bool cac_done)
{
	b43_phy_ht_op_recalc_txpower(dev, true);
	b43_phy_ht_op_adjust_txpower(dev);
	b43_phy_ht_op_adjust_txpower(dev);
	b43_phy_ht_cal_pass(dev);
	b43_phy_ht_op_adjust_txpower(dev);
	b43_phy_ht_cal_pass(dev);
	b43_mac_enable(dev);
}

/**************************************************
 * PHY ops struct.
 **************************************************/

B43_CAL_TABLE(b43_phy_ht_cal_entries) = {
	B43_CAL_ENTRY(HT_CAL_RCAL_TIMEOUT, RCAL, "timeout", EVALUATED, 1,
		      B43_CAL_X(radio, 4)),
	B43_CAL_ENTRY(HT_CAL_RCAL_STATUS, RCAL, "status", READBACK, 1,
		      B43_CAL_X(status, 2)),
	B43_CAL_ENTRY(HT_CAL_RCCAL_TIMEOUT, RCCAL, "timeout", EVALUATED, 3,
		      B43_CAL_U(pass)),
	B43_CAL_ENTRY(HT_CAL_RCCAL_DONE, RCCAL, "done", READBACK, 1,
		      B43_CAL_X(osccap, 2)),
	B43_CAL_ENTRY(HT_CAL_IDLE_TSSI_RSSI, IDLE_TSSI, "rssi", SAMPLED, 3,
		      B43_CAL_U(core), B43_CAL_SV(rssi, 2)),
	B43_CAL_ENTRY(HT_CAL_IDLE_TSSI, IDLE_TSSI, "idle", COMPUTED, 3,
		      B43_CAL_U(core), B43_CAL_U(idle)),
	B43_CAL_ENTRY(HT_CAL_TXPWR, TXPWR, "target", COMPUTED, 3,
		      B43_CAL_U(core), B43_CAL_U(target), B43_CAL_SV(pa, 3)),
};

const struct b43_phy_operations b43_phyops_ht = {
	.allocate		= b43_phy_ht_op_allocate,
	.prepare_structs	= b43_phy_ht_op_prepare_structs,
	.init			= b43_phy_ht_op_init,
	.phy_maskset		= b43_phy_ht_op_maskset,
	.radio_read		= b43_phy_ht_op_radio_read,
	.radio_write		= b43_phy_ht_op_radio_write,
	.software_rfkill	= b43_phy_ht_op_software_rfkill,
	.switch_analog		= b43_phy_ht_op_switch_analog,
	.switch_channel		= b43_phy_ht_op_switch_channel,
	.get_default_chan	= b43_phy_ht_op_get_default_chan,
	.recalc_txpower		= b43_phy_ht_op_recalc_txpower,
	.adjust_txpower		= b43_phy_ht_op_adjust_txpower,
	.pwork_1sec		= b43_phy_ht_op_pwork_1sec,
	.noise_sample_done	= b43_phy_ht_op_noise_sample_done,
	.channel_calibrate	= b43_phy_ht_op_channel_calibrate,
    B43_CAL_OPS(b43_phy_ht_cal_entries)
};
