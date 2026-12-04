/* SPDX-License-Identifier: GPL-2.0
 * Minimal stub of b43-next/b43.h for the
 * userspace test build. Only the fields and macros touched by the
 * scratch code we compile are declared; the concrete storage lives in
 * test/main.c which owns the mock device instance.
 *
 * The b43_{phy,radio}_{read,write,mask,maskset,set,read_log,force_clock}
 * accessors and b43_{read,write,write16f}16 are declared here as extern;
 * they are provided by wrap.c which emits the wl-diag trace line and
 * simulates the return value from an in-memory register mirror.
 */
#ifndef _STUB_B43_H
#define _STUB_B43_H

#include <linux/types.h>
#include <linux/kernel.h>

#include "fw_layout.h"

/* Forward decls used by the header shape. */
struct b43_wldev;
struct b43_wl;
struct b43_phy;
struct b43_phy_ac;
struct ieee80211_channel;
struct ieee80211_hw;

/* Bus discriminator; scratch code checks == B43_BUS_BCMA. */
enum b43_bus_type {
	B43_BUS_SSB  = 0,
	B43_BUS_BCMA = 1,
};

/* Bands (mac80211 style). */
enum nl80211_band {
	NL80211_BAND_2GHZ = 0,
	NL80211_BAND_5GHZ = 1,
};
enum nl80211_channel_type {
	NL80211_CHAN_NO_HT = 0,
	NL80211_CHAN_HT20,
	NL80211_CHAN_HT40MINUS,
	NL80211_CHAN_HT40PLUS,
};
/*
 * Same order and values as include/uapi/linux/nl80211.h. The previous stub
 * numbered these from zero without NL80211_CHAN_WIDTH_20_NOHT, so every
 * value was one below the real one -- harmless while both sides used the
 * stub, wrong the moment the driver source is read against upstream.
 */
enum nl80211_chan_width {
	NL80211_CHAN_WIDTH_20_NOHT,
	NL80211_CHAN_WIDTH_20,
	NL80211_CHAN_WIDTH_40,
	NL80211_CHAN_WIDTH_80,
	NL80211_CHAN_WIDTH_80P80,
	NL80211_CHAN_WIDTH_160,
};

/* Debug switch used inside b43_phy_read_log macros. */
#define B43_DEBUG 0

/*
 * B43_WARN_ON — mirrors b43-next/b43.h upstream:
 * WARN_ON active when CONFIG_B43_NEXT_DEBUG is set, evaluated-and-dropped
 * otherwise. Test build follows the DEBUG=0 branch, so it evaluates x
 * and drops it (keeps -Werror=unused-value quiet).
 */
#define B43_WARN_ON(x) ({ int __b43_warn = !!(x); __b43_warn; })

#define INT_TO_Q52(i)	((i) << 2)

/*
 * Trimmed mock mac80211 chandef so scratch code can read chan/width.
 */
struct cfg80211_chan_def {
	struct ieee80211_channel *chan;
	enum nl80211_chan_width width;
	int center_freq1;
	int center_freq2;
};

/*
 * Subset of the cfg80211 channel flags. Only the one the PHY reads is here.
 * IEEE80211_CHAN_RADAR is set by cfg80211 from the wiphy's regulatory domain,
 * on the sub-bands where radar detection is required.
 */
#define IEEE80211_CHAN_RADAR	(1 << 3)

struct ieee80211_channel {
	int band;
	u16 center_freq;
	u16 hw_value;
	/*
	 * Regulatory ceiling for this channel, in whole dBm, as cfg80211
	 * fills it from the wiphy's regulatory domain. The TX power
	 * derivation consumes it; see b43_phy_ac_txpwr_target().
	 */
	int max_power;
	u32 flags;
};

struct ieee80211_conf {
	struct cfg80211_chan_def chandef;
	/* As in-tree: mac80211 asks for radar detection. */
	bool radar_enabled;
};

struct wiphy;

struct ieee80211_hw {
	struct ieee80211_conf conf;
	struct wiphy *wiphy;
};

/*
 * Per-channel regulatory lookup. Upstream this walks the wiphy's band
 * definitions; the harness scripts a small table so the per-sub-channel path
 * can be exercised without a regulatory core.
 */
struct ieee80211_channel *ieee80211_get_channel(struct wiphy *wiphy, int freq);
void b43_test_reg_init(int dflt, const char *map);
/*
 * phy_ac.c's b43_mac_bw_set(), static there: the Makefile's copy of phy_ac.c
 * declares it instead of defining it, so the call reaches wrap.c, which emits
 * the capture's MAC.BW.
 */
void b43_mac_bw_set(struct b43_wldev *dev, u32 bw);
void b43_test_oracle_coverage_report(void);

/*
 * SROM rev 11 per-chain power info. Exactly the shape defined by
 * bcma/include/ssb-next/ssbn.h —
 * keep field order/types byte-identical so this stub interoperates
 * with anything using the same offsets.
 */
struct ssbn_sprom_core_pwr_info {
	u8 itssi_2g, itssi_5g;
	u8 maxpwr_2g, maxpwr_5gl, maxpwr_5g, maxpwr_5gh;
	u16 pa_2g[4], pa_5gl[4], pa_5g[4], pa_5gh[4];
	/* rev 11 additions */
	u8 maxp2ga;
	u8 maxp5ga[4];
	u16 pa2ga[3];
	u16 pa5ga[12];
};

/*
 * Rev-11 per-rate power offsets, as added to struct ssbn_sprom in
 * bcma/include/ssb-next/ssbn.h. Four u32 per
 * band in the real layout (20/40/80/160 MHz); only the two the TX power
 * derivation consumes are mirrored here.
 */
struct ssbn_sprom_rxgains {
	u8 elnagain[3];
	u8 triso[3];
	u8 trelnabyp[3];
};

/*
 * Bus-level device abstraction. On real hardware this is either
 * struct bcmn_device or struct ssbn_device wrapped in b43_bus_dev; here
 * we hold only the fields the scratch code reads.
 */
#define WRITE_ONCE(x, val)	((x) = (val))
#define READ_ONCE(x)		(x)

struct ssbn_sprom {
	u8 il0mac[6];		/* MAC address of the 802.11 core */
	/*
	 * Per-rate power offsets at 5 GHz, per sub-band and width. Names and
	 * shape are bcma/include/ssb-next/ssbn.h's -- flat fields, not an array
	 * of structs.
	 */
	u32 mcsbw205glpo, mcsbw405glpo, mcsbw805glpo;
	u32 mcsbw205gmpo, mcsbw405gmpo, mcsbw805gmpo;
	u32 mcsbw205ghpo, mcsbw405ghpo, mcsbw805ghpo;
	/* The same at 2.4 GHz, 20 and 40 MHz, and the CCK rates' nibbles. */
	u32 mcsbw202gpo, mcsbw402gpo;
	u16 cckbw202gpo;
	/* Antenna gain per band, quarter-dB, SROM ag0/ag1. Index 1 is 5 GHz. */
	u16 pdoffset40ma[3];
	u16 pdoffset80ma[3];
	u8 pdoffset2g40ma[3];	/* 4 bits, signed */
	u8 pdoffset2g40mvalid;
	u16 rpcal2g;
	u16 rpcal5gb[4];
	s8 antenna_gain_qdb[2];
	u16 mcslr5gpo[3];
	u16 sb20in40hrpo;
	u16 sb20in40lrpo;
	u16 sb20in80and160hr5gpo[3];
	u16 sb20in80and160lr5gpo[3];
	u16 sb40and80hr5gpo[3];
	u16 sb40and80lr5gpo[3];
	u16 dot11agduphrpo;
	u16 dot11agduplrpo;

	/* Single-chain maxima and rate offsets of rev 8 and before (ppr.c). */
	u8 maxpwr_bg, maxpwr_al, maxpwr_a, maxpwr_ah;
	u16 cck2gpo;
	u32 ofdm2gpo, ofdm5glpo, ofdm5gpo, ofdm5ghpo;
	u16 mcs2gpo[8], mcs5glpo[8], mcs5gpo[8], mcs5ghpo[8];
	u16 cddpo, stbcpo, bw40po;
	/* Per-rate offsets of rev 9 and 10 (ppr.c), with mcsbw20* above. */
	u32 legofdmbw202gpo, legofdmbw205glpo, legofdmbw205gmpo, legofdmbw205ghpo;

	u8 revision;
	u16 boardflags_lo, boardflags_hi;
	u16 boardflags2_lo, boardflags2_hi;
	u8 rxchain;
	u8 txchain;
	u8 subband;
	u8 subband5gver;
	/* LED behaviour per GPIO pin: ledbh0-3 from the SROM, 4-15 from the NVRAM
	 * (gpio_ext[] is in bcma/include/ssb-next/ssbn.h). The PHY does not read
	 * them; they are here because board_profile.h fills them for the
	 * integration suite. */
	u8 gpio0, gpio1, gpio2, gpio3;
	u8 gpio_ext[12];
	/* boardflags3 e AvVmid_c0..2 dalla NVRAM, come in bcma/. */
	u32 boardflags3;
	u8 avvmid[3][5][2];
	u8 avvmid_valid;
	/* FEM/PA block (SROM11_FEM_CFG1/2), decoded as in bcma. */
	u8 tssiposslope2g, epagain2g, pdgain2g, tworangetssi2g, papdcap2g, femctrl;
	u8 tssiposslope5g, epagain5g, pdgain5g, tworangetssi5g, papdcap5g, gainctrlsph;
	/* Temperature fields, already in upstream ssb.h. */
	u8 tempthresh, tempoffset;
	u8 phycal_tempdelta, temps_period, temps_hysteresis;
	u16 tssifloor2g;
	u16 tssifloor5g[4];
	struct ssbn_sprom_core_pwr_info core_pwr_info[4];
	struct ssbn_sprom_rxgains rxgains_2g;
	struct ssbn_sprom_rxgains rxgains_5gl;
	struct ssbn_sprom_rxgains rxgains_5gm;
	struct ssbn_sprom_rxgains rxgains_5gh;
	/* extend on demand */
};

struct bcmn_drv_cc { int _dummy; };
struct bcmn_bus    { struct bcmn_drv_cc drv_cc; };
struct bcmn_device { struct bcmn_bus *bus; };

struct b43_bus_dev {
	enum b43_bus_type bus_type;
	u16 chip_id;
	u16 board_type;	/* come in-tree (bus.h) */
	struct ssbn_sprom *bus_sprom;
	struct bcmn_device *bdev;   /* only meaningful when bus_type==BCMA */
	struct device *dev;
};

/*
 * Radio version constants (only the bits the code compares are used).
 */
#define B43_PHYTYPE_N		0x04
#define B43_PHYTYPE_LP		0x05
#define B43_PHYTYPE_HT		0x07
#define B43_PHYTYPE_LCN		0x08
#define B43_PHYTYPE_LCN40	0x0a
#define B43_PHYTYPE_AC		0x0b

/*
 * The work of the radar poll (b43_phy_ac_radar_work()). The harness calls
 * b43_phy_ac_radar_poll() itself, so nothing is queued or locked.
 */
struct work_struct { int unused; };
struct delayed_work { struct work_struct work; };
struct mutex { int unused; };

#define INIT_DELAYED_WORK(work, func)	((void)(work), (void)(func))
#define msecs_to_jiffies(ms)		(ms)

static inline void mutex_lock(struct mutex *lock) { }
static inline void mutex_unlock(struct mutex *lock) { }
static inline void ieee80211_queue_delayed_work(struct ieee80211_hw *hw,
						struct delayed_work *work,
						unsigned long delay) { }
static inline void ieee80211_radar_detected(struct ieee80211_hw *hw,
					    void *chanctx) { }

struct b43_phy {
	struct delayed_work work;
	/*
	 * Current width and channel. In b43 b43_phy_init() points them at the
	 * hardware's config, before switch_analog() and b43_software_rfkill(),
	 * and b43_op_config() points them again at every channel change;
	 * b43_is_40mhz() reads from here. The harness does it in mount_board(),
	 * so the PHY's code sees the same object.
	 */
	const struct cfg80211_chan_def *chandef;
	/*
	 * PHY type and revision, which b43 publishes in shared memory for the
	 * ucode; see b43_phy_ac_shm_readback_block().
	 */
	u8  type;
	u8  rev;
	u16 radio_ver;
	u8  radio_rev;
	/* As in-tree: the channel, which the calibration statistics record. */
	unsigned int channel;
	struct b43_phy_ac *ac;
	/* Some scratch code touches phy.dacbuf_cap / phy.lpf_cap directly. */
	u8 dacbuf_cap;
	u8 lpf_cap;
	/* As in-tree: the power limit from mac80211, in dBm. */
	int desired_txpower;
	/*
	 * First bring-up against a later one. In-tree b43_phy_init() handles it:
	 * true until the first successful ops->init. Here the flow sets it, so
	 * the same code is measured against an attach capture or a down->up one.
	 */
	bool do_full_init;
};

struct b43_wl {
	struct mutex mutex;
	struct ieee80211_hw *hw;
	u8 radar_region;
};

struct b43_wldev {
	struct b43_bus_dev *dev;
	struct b43_calstat *calstat;
	/* As in-tree: nesting depth of b43_mac_suspend. */
	int mac_suspended;
	struct b43_wl *wl;
	struct b43_phy phy;
	/* As in-tree: the chains of the board (b43_setup_chains()). */
	u8 txchain;
	u8 rxchain;
	/* As in-tree: the channel availability check holds TX. */
	bool cac_pending;
	/* As in-tree: the AP detects radars, the detector is armed. */
	bool radar_arm;
	/* As in-tree: what depends on the microcode. */
	struct {
		struct b43_fw_layout layout;
	} fw;
	/* As in-tree: the shadow of the five HOSTFn words, the direct maps. */
	u16 mhfs[5];
	bool mhf_hold;
	u16 dirmap_ofdm[16];
	u16 dirmap_cck[16];
};

#define B43_STAT_STARTED	2
static inline int b43_status(struct b43_wldev *dev) { return B43_STAT_STARTED; }

/*
 * Log macros. Route everything to stderr so it does not interleave
 * with the wl-diag trace on stdout.
 */
#define b43dbg(wl, fmt, ...)  fprintf(stderr, "b43dbg: "  fmt, ##__VA_ARGS__)
#define b43info(wl, fmt, ...) fprintf(stderr, "b43info: " fmt, ##__VA_ARGS__)
#define b43warn(wl, fmt, ...) fprintf(stderr, "b43warn: " fmt, ##__VA_ARGS__)
#define b43err(wl, fmt, ...)  fprintf(stderr, "b43err: "  fmt, ##__VA_ARGS__)

/*
 * Low-level hardware accessors -- provided by wrap.c. On real hardware
 * these live in main.c / phy_common.c.
 */
u16  b43_phy_read(struct b43_wldev *dev, u16 reg);
void b43_phy_write(struct b43_wldev *dev, u16 reg, u16 val);
void b43_phy_mask(struct b43_wldev *dev, u16 reg, u16 mask);
void b43_phy_set(struct b43_wldev *dev, u16 reg, u16 val);
void b43_phy_maskset(struct b43_wldev *dev, u16 reg, u16 mask, u16 set);
void b43_phy_force_clock(struct b43_wldev *dev, bool force);
void b43_phy_bw_clk_set(struct b43_wldev *dev, u32 bits);

u16  b43_radio_read(struct b43_wldev *dev, u16 reg);
void b43_radio_write(struct b43_wldev *dev, u16 reg, u16 val);
void b43_radio_mask(struct b43_wldev *dev, u16 reg, u16 mask);
void b43_radio_set(struct b43_wldev *dev, u16 reg, u16 val);
void b43_radio_maskset(struct b43_wldev *dev, u16 reg, u16 mask, u16 set);

u16  b43_read16(struct b43_wldev *dev, u16 offset);
u32  b43_read32(struct b43_wldev *dev, u16 offset);
void b43_write32(struct b43_wldev *dev, u16 offset, u32 val);
void b43_write16(struct b43_wldev *dev, u16 offset, u16 val);
void b43_write16f(struct b43_wldev *dev, u16 offset, u16 val);

/* SHM (ucode shared memory) -- kernel: b43/main.h; the tracer emits them
 * as OBJ.RD/OBJ.WR (implementation in wrap.c). */
#define B43_SHM_SHARED 0x0001
#define B43_SHM_SCRATCH 0x0002
#define B43_SHM_SC_MINCONT 0x0003
#define B43_SHM_SC_MAXCONT 0x0004
#define B43_SHM_SC_SRLIMIT 0x0006
#define B43_SHM_SC_LRLIMIT 0x0007
u16  b43_shm_read16(struct b43_wldev *dev, u16 routing, u16 offset);
void b43_shm_write16(struct b43_wldev *dev, u16 routing, u16 offset, u16 val);

/* MAC gating -- no-op in test (state mask in b43_phy_ac tracks the bit). */
void b43_mac_enable(struct b43_wldev *dev);
void b43_mac_suspend(struct b43_wldev *dev);
void b43_mac_suspend_enable(struct b43_wldev *dev);
void b43_mac_phy_clock_set(struct b43_wldev *dev, bool on);

/*
 * The core's host flags (main.c): b43_mhf_maskset() and b43_mhf_write().
 * wrap.c implements them as the core does, plus the MAC.MHF record with
 * which the vendor's hook traces every update.
 */
void b43_mhf_maskset(struct b43_wldev *dev, unsigned int slot, u16 mask,
		     u16 set);
void b43_mhf_write(struct b43_wldev *dev, unsigned int slot);

/* Generic switch-analog helper called by ops. */
void b43_phyop_switch_analog_generic(struct b43_wldev *dev, bool on);

/* Band query. Backed by a mutable global in wrap.c. */
enum nl80211_band b43_current_band(struct b43_wl *wl);

/* Generic PHY init (used by phy_common as a fallback). */
int b43_phy_init(struct b43_wldev *dev);

/* Kernel helper used by chan-def code. */
static inline enum nl80211_channel_type
cfg80211_get_chandef_type(const struct cfg80211_chan_def *c)
{
	(void)c;
	return NL80211_CHAN_NO_HT;
}

/*
 * bcma chipcommon accessors used by phy_ac op_init / op_software_rfkill /
 * set_channel. Real bodies live in bcma-next/driver_chipcommon*.c.
 * In the test build we provide no-op logging stubs in wrap.c that record
 * the call in the trace stream and return 0.
 */
u32 bcmn_chipco_gpio_out(struct bcmn_drv_cc *cc, u32 mask, u32 value);
u32 bcmn_chipco_gpio_outen(struct bcmn_drv_cc *cc, u32 mask, u32 value);
u32 bcmn_chipco_gpio_control(struct bcmn_drv_cc *cc, u32 mask, u32 value);
#ifndef BCMN_CC_PMU_PLL_CTL3
#define BCMN_CC_PMU_PLL_CTL3 3
#endif
u32 bcmn_chipco_pll_read(struct bcmn_drv_cc *cc, u32 offset);
void b43_test_pll_set(u32 offset, u32 val);
void bcmn_chipco_regctl_maskset(struct bcmn_drv_cc *cc, u32 offset,
				u32 mask, u32 set);
#define BCMN_CC_CHIPCTL 0x0028
void bcmn_cc_set32(struct bcmn_drv_cc *cc, u16 offset, u32 set);
void bcmn_cc_mask32(struct bcmn_drv_cc *cc, u16 offset, u32 mask);

enum bcmn_clkmode {
	BCMN_CLKMODE_FAST,
	BCMN_CLKMODE_DYNAMIC,
};
void bcmn_core_set_clockmode(struct bcmn_device *core,
			     enum bcmn_clkmode clkmode);

/* SPROM boardflags_lo, as in b43.h. */
#define B43_BFL_BTCOEXIST	0x0001

/* MMIO offsets touched via b43_write16/b43_read16 in scratch. */
#define B43_MMIO_PHY_CONTROL      0x3FC
#define B43_MMIO_PHY_DATA         0x3FE
#define B43_MMIO_RADIO24_CONTROL  0x1F8
#define B43_MMIO_RADIO24_DATA     0x1FA

/*
 * Shared memory cells of the five host flag words, and MACCTL: values from
 * the kernel's b43.h, served here because phy_ac.c's host flag functions are
 * in the link (their decisions, not only their label, are what the
 * comparison checks).
 */
#define B43_SHM_SH_HOSTF1         0x005E
#define B43_SHM_SH_RADAR          0x0066
#define B43_HF_RADARW             0x2000
#define B43_SHM_SH_HOSTF2         0x0060
#define B43_SHM_SH_HOSTF3         0x0062
#define B43_SHM_SH_HOSTF4         0x0078
#define B43_SHM_SH_HOSTF5         0x00D4
#define B43_SHM_SH_RFATT          0x0064
#define B43_SHM_SH_CHAN           0x00A0
#define B43_SHM_SH_CTS_DURATION   0x00B8
#define B43_SHM_SH_OFDMDIRECT     0x01C0
#define B43_SHM_SH_OFDMBASIC      0x01E0
#define B43_SHM_SH_CCKDIRECT      0x0200

#define B43_CCK_RATE_1MB          0x02
#define B43_CCK_RATE_2MB          0x04
#define B43_CCK_RATE_5MB          0x0B
#define B43_CCK_RATE_11MB         0x16
#define B43_OFDM_RATE_6MB         0x0C
#define B43_OFDM_RATE_9MB         0x12
#define B43_OFDM_RATE_12MB        0x18
#define B43_OFDM_RATE_18MB        0x24
#define B43_OFDM_RATE_24MB        0x30
#define B43_OFDM_RATE_36MB        0x48
#define B43_OFDM_RATE_48MB        0x60
#define B43_OFDM_RATE_54MB        0x6C
#define B43_SHM_SH_SLOTT          0x0010
#define B43_SHM_SH_PRETBTT        0x0096
#define B43_SHM_SH_TXCORE_AC      0x05D4
#define B43_SHM_SH_MAXRXFRMLEN    0x0020
#define B43_SHM_SH_WATCHDOG_8TU   0x003C
#define B43_SHM_SH_PHYVER         0x0050
#define B43_SHM_SH_PHYTYPE        0x0052
#define B43_SHM_SH_KTP            0x0056
#define B43_SHM_SH_IFSCTL1        0x005A
#define B43_SHM_SH_PRMAXTIME      0x0074
#define B43_SHM_SH_JSSIAUX        0x008C
#define B43_SHM_SH_SPUWKUP        0x0094
#define B43_SHM_SH_MIMO_MAXSYM    0x00BA
#define B43_SHM_SH_BEACPHYCTL_AC  0x00CC
#define B43_SHM_SH_BEACPWROFF_AC  0x00CE
#define B43_SHM_SH_AGING_THRSH    0x007C
#define B43_SHM_SH_MBURST_TXOP    0x0082
#define B43_MMIO_MACCTL           0x120
#define B43_MACCTL_ENABLED        0x00000001	/* b43.h */
#define B43_MACCTL_PSM_RUN        0x00000002	/* b43.h */
#define B43_MACCTL_PSM_JMP0       0x00000004	/* b43.h */
#define B43_MACCTL_IHR_ENABLED    0x00000400	/* b43.h */
#define B43_MACCTL_GPOUTSMSK      0x0000C000	/* b43.h */
#define B43_MACCTL_INFRA          0x00020000	/* b43.h */
#define B43_MACCTL_AP             0x00040000	/* b43.h */
#define B43_MACCTL_AWAKE          0x04000000	/* b43.h */
#define B43_MMIO_PHY0             0x3E6
#define B43_MMIO_PSM_PHY_HDR      0x492
#define B43_PSM_HDR_MAC_PHY_CLOCK_EN	0x00000002
#define B43_PSM_HDR_MAC_PHY_FORCE_CLK	0x00000004
#define B43_BCMA_IOCTL_PHY_BW_20MHZ	0x00000040
#define B43_BCMA_IOCTL_PHY_BW_40MHZ	0x00000080
#define B43_BCMA_IOCTL_PHY_BW_80MHZ	0x000000C0
#define B43_DMA64_TXSUSPEND       0x00000002	/* dma.h */
#define B43_MMIO_MACCMD           0x124
#define B43_MACCMD_BGNOISE        0x00000010

#endif /* _STUB_B43_H */
