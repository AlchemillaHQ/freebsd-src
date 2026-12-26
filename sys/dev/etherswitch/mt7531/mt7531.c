/*
 * Copyright (c) 2026 Hayzam Sherif <hayzam@FreeBSD.org>
 *
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * The VLAN table, address table and port status handling follows
 * mtkswitch(4), Copyright (c) 2016 Stanislav Galabov.
 */

/*
 * MediaTek MT7531 Gigabit Ethernet switch, on an MDIO bus.
 *
 * Seven ports: 0-4 with internal PHYs, 5 and 6 with SGMII/HSGMII
 * interfaces; on the MT7531BE port 5 is RGMII instead.  The switch
 * registers are 32 bits wide and reached through a page register at the
 * switch's MDIO address; the PHYs are reached through the switch's own
 * indirect access register.
 *
 * The CPU ports are those whose device tree node has an "ethernet"
 * property.  They must be port 5 or 6, with a fixed link: 2500base-x, or
 * 1000 Mbit/s RGMII.  The switch can also mark each frame with its port
 * number (MediaTek's special tag).  FreeBSD has no support for such port
 * tags, so they stay off, and ports are separated with 802.1Q VLANs and
 * vlan(4) on the CPU's interface.  By default every port is an untagged
 * member of VLAN 1, which makes the switch a plain switch.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/gpio.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/socket.h>
#include <sys/sockio.h>

#include <net/if.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/if_var.h>

#include <dev/etherswitch/etherswitch.h>
#include <dev/gpio/gpiobusvar.h>
#include <dev/mii/mii.h>
#include <dev/mii/miivar.h>
#include <dev/mii/mii_fdt.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <dev/etherswitch/mt7531/mt7531reg.h>

#include "etherswitch_if.h"
#include "mdio_if.h"
#include "miibus_if.h"

/* CPU ports: forced 1000 code (2.5G comes from the HSGMII line rate). */
#define	MT7531_CPU_PMCR							\
	(PMCR_FORCE_LNK | PMCR_FORCE_SPD | PMCR_FORCE_DPX |		\
	 PMCR_FORCE_RX_FC | PMCR_FORCE_TX_FC | PMCR_IPG_SHORT |		\
	 PMCR_MAC_MODE | PMCR_TX_EN | PMCR_RX_EN | PMCR_BKOFF_EN |	\
	 PMCR_BACKPR_EN | PMCR_SPEED_1000 | PMCR_DPX | PMCR_LINK)

struct mt7531_softc {
	device_t		dev;
	struct mtx		mtx;
	struct callout		tick;
	int			smi;		/* switch MDIO address */
	int			rev;
	uint32_t		cpuports;	/* mask of ports */
	uint32_t		pause;		/* those with flow control */
	mii_contype_t		port5_mode;	/* as a CPU port */
	etherswitch_info_t	info;
	int			vid[MT7531_NVLANGROUPS];
	char			ifname[IFNAMSIZ];
	if_t			ifp[MT7531_NPHYS];
	device_t		miibus[MT7531_NPHYS];
};

#define	MT7531_LOCK(sc)		mtx_lock(&(sc)->mtx)
#define	MT7531_UNLOCK(sc)	mtx_unlock(&(sc)->mtx)
#define	MT7531_LOCK_ASSERT(sc)	mtx_assert(&(sc)->mtx, MA_OWNED)

static struct ofw_compat_data compat_data[] = {
	{ "mediatek,mt7531",	1 },
	{ NULL,			0 }
};

/* --------------------------------------------------- Register access */

static uint32_t
mt7531_read(struct mt7531_softc *sc, uint32_t reg)
{
	device_t bus = device_get_parent(sc->dev);
	int lo, hi;

	MT7531_LOCK_ASSERT(sc);
	MDIO_WRITEREG(bus, sc->smi, MT7531_SMI_PAGE, reg >> 6);
	lo = MDIO_READREG(bus, sc->smi, MT7531_SMI_LO(reg));
	hi = MDIO_READREG(bus, sc->smi, MT7531_SMI_HI);
	return ((uint32_t)(hi & 0xffff) << 16 | (lo & 0xffff));
}

static void
mt7531_write(struct mt7531_softc *sc, uint32_t reg, uint32_t val)
{
	device_t bus = device_get_parent(sc->dev);

	MT7531_LOCK_ASSERT(sc);
	MDIO_WRITEREG(bus, sc->smi, MT7531_SMI_PAGE, reg >> 6);
	/* The low half first: the high half commits the write. */
	MDIO_WRITEREG(bus, sc->smi, MT7531_SMI_LO(reg), val & 0xffff);
	MDIO_WRITEREG(bus, sc->smi, MT7531_SMI_HI, val >> 16);
}

static void
mt7531_rmw(struct mt7531_softc *sc, uint32_t reg, uint32_t clr, uint32_t set)
{
	mt7531_write(sc, reg, (mt7531_read(sc, reg) & ~clr) | set);
}

static int
mt7531_iac(struct mt7531_softc *sc, uint32_t cmd, uint32_t *data)
{
	uint32_t val;
	int i;

	MT7531_LOCK_ASSERT(sc);
	mt7531_write(sc, MT7531_PHY_IAC, cmd | IAC_ACCESS);
	for (i = 0; i < 1000; i++) {
		val = mt7531_read(sc, MT7531_PHY_IAC);
		if ((val & IAC_ACCESS) == 0) {
			if (data != NULL)
				*data = val & IAC_DATA_MASK;
			return (0);
		}
		DELAY(100);
	}
	device_printf(sc->dev, "PHY access timeout\n");
	return (ETIMEDOUT);
}

static int
mt7531_phy_read(struct mt7531_softc *sc, int phy, int reg)
{
	uint32_t val;

	if (mt7531_iac(sc, IAC_START_C22 | IAC_CMD_C22_READ |
	    (phy & 0x1f) << IAC_ADDR_SHIFT | (reg & 0x1f) << IAC_REG_SHIFT,
	    &val) != 0)
		return (-1);
	return (val);
}

static int
mt7531_phy_write(struct mt7531_softc *sc, int phy, int reg, int val)
{
	return (mt7531_iac(sc, IAC_START_C22 | IAC_CMD_WRITE |
	    (phy & 0x1f) << IAC_ADDR_SHIFT | (reg & 0x1f) << IAC_REG_SHIFT |
	    (val & IAC_DATA_MASK), NULL));
}

/* A register that cannot be read is left alone. */
static void
mt7531_phy_rmw(struct mt7531_softc *sc, int phy, int reg, int clr, int set)
{
	int val;

	val = mt7531_phy_read(sc, phy, reg);
	if (val >= 0)
		mt7531_phy_write(sc, phy, reg, (val & ~clr) | set);
}

static int
mt7531_phy_read_c45(struct mt7531_softc *sc, int phy, int dev, int reg)
{
	uint32_t base, val;

	base = IAC_START_C45 | (phy & 0x1f) << IAC_ADDR_SHIFT |
	    (dev & 0x1f) << IAC_REG_SHIFT;
	if (mt7531_iac(sc, base | IAC_CMD_C45_ADDR | (reg & 0xffff),
	    NULL) != 0 ||
	    mt7531_iac(sc, base | IAC_CMD_C45_READ, &val) != 0)
		return (-1);
	return (val);
}

static int
mt7531_phy_write_c45(struct mt7531_softc *sc, int phy, int dev, int reg,
    int val)
{
	uint32_t base;

	base = IAC_START_C45 | (phy & 0x1f) << IAC_ADDR_SHIFT |
	    (dev & 0x1f) << IAC_REG_SHIFT;
	if (mt7531_iac(sc, base | IAC_CMD_C45_ADDR | (reg & 0xffff), NULL) != 0)
		return (ETIMEDOUT);
	return (mt7531_iac(sc, base | IAC_CMD_WRITE | (val & 0xffff), NULL));
}

/* ----------------------------------------------------------- Set-up */

/*
 * The SGMII PCS of port 5 or 6 for 2500base-x without in-band
 * negotiation; the same block and sequence as the SoC side.
 */
static void
mt7531_pcs_config(struct mt7531_softc *sc, int port)
{
	uint32_t base = MT7531_PCS_BASE(port);

	mt7531_rmw(sc, base + PCS_QPHY_PWR_STATE, 0, PCS_PHYA_PWD);
	mt7531_rmw(sc, base + PCS_RESERVED_0, 0, PCS_SW_RESET);
	mt7531_rmw(sc, base + PCS_ANA_RGC3, RGC3_SPEED_MASK, RGC3_SPEED_3125M);
	mt7531_write(sc, base + PCS_LINK_TIMER, 10000000 / 16);	/* 10 ms */
	mt7531_rmw(sc, base + PCS_SGMII_MODE, SGMII_IF_MODE_SGMII |
	    SGMII_SPEED_DUPLEX_AN | SGMII_REMOTE_FAULT_DIS, 0);
	mt7531_rmw(sc, base + PCS_CONTROL_1, PCS_BMCR_ANENABLE, 0);
	DELAY(100);
	mt7531_write(sc, base + PCS_QPHY_PWR_STATE, 0);
	mt7531_rmw(sc, base + PCS_RESERVED_0, PCS_SW_RESET, 0);
}

static bool
mt7531_is_rgmii(mii_contype_t mode)
{
	return (mode == MII_CONTYPE_RGMII || mode == MII_CONTYPE_RGMII_ID ||
	    mode == MII_CONTYPE_RGMII_RXID || mode == MII_CONTYPE_RGMII_TXID);
}

/* Port 5 in RGMII, with the clock delays that its mode asks for. */
static void
mt7531_rgmii_config(struct mt7531_softc *sc)
{
	uint32_t val;

	val = CLKGEN_GP_CLK_EN;
	if (sc->port5_mode != MII_CONTYPE_RGMII_ID &&
	    sc->port5_mode != MII_CONTYPE_RGMII_RXID)
		val |= CLKGEN_RXCLK_NO_DELAY;
	if (sc->port5_mode != MII_CONTYPE_RGMII_ID &&
	    sc->port5_mode != MII_CONTYPE_RGMII_TXID)
		val |= CLKGEN_TXCLK_NO_REVERSE;
	mt7531_rmw(sc, MT7531_CLKGEN_CTRL, CLKGEN_SKEW_OUT_MASK |
	    CLKGEN_SKEW_IN_MASK | CLKGEN_RXCLK_NO_DELAY |
	    CLKGEN_TXCLK_NO_REVERSE | CLKGEN_GP_MODE_MASK, val);
}

/*
 * Set the core PLL to 500 MHz, running from the crystal meanwhile, and
 * start the RGMII and SGMII clocks.
 */
static void
mt7531_pll_setup(struct mt7531_softc *sc)
{
	bool xtal40;

	if (sc->rev > 0)
		xtal40 = (mt7531_read(sc, MT7531_TOP_SIG_SR) &
		    TOP_SIG_XTAL40) != 0;
	else
		xtal40 = (mt7531_read(sc, MT7531_HWTRAP) & HWTRAP_XTAL25) == 0;

	mt7531_rmw(sc, MT7531_PLLGP_EN, PLLGP_COREPLL_EN, 0);
	mt7531_rmw(sc, MT7531_PLLGP_EN, 0, PLLGP_SW_CLKSW);
	mt7531_rmw(sc, MT7531_PLLGP_CR0, COREPLL_EN, 0);
	mt7531_rmw(sc, MT7531_PLLGP_EN, 0, PLLGP_SW_PLLGP);
	mt7531_rmw(sc, MT7531_PLLGP_CR0, COREPLL_POSDIV_MASK,
	    COREPLL_POSDIV(2u));
	DELAY(30);
	mt7531_rmw(sc, MT7531_PLLGP_CR0, COREPLL_PCW_MASK,
	    COREPLL_PCW(xtal40 ? 0x190000u : 0x140000u));
	mt7531_rmw(sc, MT7531_PLLGP_CR0, 0, COREPLL_PCW_CHG);
	DELAY(10);
	mt7531_rmw(sc, MT7531_PLLGP_CR0, COREPLL_PCW_CHG, 0);
	mt7531_write(sc, MT7531_PLLGP_CR5, PLLGP_CR5_SGMII_CLK);
	mt7531_write(sc, MT7531_PLLGP_CR2, PLLGP_CR2_RGMII_CLK);
	mt7531_rmw(sc, MT7531_PLLGP_CR0, 0, COREPLL_EN);
	mt7531_rmw(sc, MT7531_PLLGP_EN, 0, PLLGP_COREPLL_EN);
	DELAY(30);
}

static void
mt7531_atu_flush(struct mt7531_softc *sc)
{
	int i;

	MT7531_LOCK_ASSERT(sc);
	mt7531_write(sc, MT7531_ATC, ATC_BUSY | ATC_MAT_NON_STATIC |
	    ATC_CMD_CLEAN);
	for (i = 0; i < 1000 && (mt7531_read(sc, MT7531_ATC) & ATC_BUSY); i++)
		DELAY(10);
}

static int
mt7531_vtcr(struct mt7531_softc *sc, uint32_t cmd)
{
	uint32_t val;
	int i;

	MT7531_LOCK_ASSERT(sc);
	mt7531_write(sc, MT7531_VTCR, VTCR_BUSY | cmd);
	for (i = 0; i < 1000; i++) {
		val = mt7531_read(sc, MT7531_VTCR);
		if ((val & VTCR_BUSY) == 0)
			return ((val & VTCR_IDX_INVALID) != 0 ? EINVAL : 0);
		DELAY(10);
	}
	return (ETIMEDOUT);
}

static int
mt7531_vlan_write(struct mt7531_softc *sc, int vid, uint32_t members,
    uint32_t untagged)
{
	uint32_t vawd2;
	int i;

	MT7531_LOCK_ASSERT(sc);
	vawd2 = 0;
	for (i = 0; i < MT7531_NPORTS; i++) {
		if ((members & ~untagged & (1u << i)) != 0)
			vawd2 |= VAWD2_TAGGED(i);
	}
	mt7531_write(sc, MT7531_VAWD1, VAWD1_IVL_MAC | VAWD1_VTAG_EN |
	    (members & VAWD1_MEMBER_MASK) << VAWD1_MEMBER_SHIFT | VAWD1_VALID);
	mt7531_write(sc, MT7531_VAWD2, vawd2);
	return (mt7531_vtcr(sc, VTCR_FUNC_WRITE | vid));
}

/*
 * VLAN group 0 is VID 1, with every port an untagged member and PVID 1.
 * The switch reset has cleared the VLAN table.
 */
static void
mt7531_vlan_init(struct mt7531_softc *sc)
{
	int i;

	MT7531_LOCK_ASSERT(sc);
	mt7531_vlan_write(sc, 1, MT7531_ALL_PORTS, MT7531_ALL_PORTS);
	sc->vid[0] = 1 | ETHERSWITCH_VID_VALID;
	for (i = 0; i < MT7531_NPORTS; i++)
		mt7531_rmw(sc, MT7531_PPBV1(i), PPBV_PVID_MASK, 1);
	mt7531_atu_flush(sc);
}

static int
mt7531_reset(struct mt7531_softc *sc, phandle_t node)
{
	gpio_pin_t pin;
	int i;

	if (gpio_pin_get_by_ofw_property(sc->dev, node, "reset-gpios",
	    &pin) != 0) {
		if (bootverbose)
			device_printf(sc->dev,
			    "no reset GPIO, keeping the switch state\n");
		return (0);
	}
	/* A low pulse: the binding describes the line as active high. */
	gpio_pin_setflags(pin, GPIO_PIN_OUTPUT);
	gpio_pin_set_active(pin, false);
	DELAY(5000);
	gpio_pin_set_active(pin, true);
	gpio_pin_release(pin);
	MT7531_LOCK(sc);
	for (i = 0; i < 1000; i++) {
		if (mt7531_read(sc, MT7531_HWTRAP) != 0)
			break;
		DELAY(1000);
	}
	MT7531_UNLOCK(sc);
	if (i == 1000) {
		device_printf(sc->dev, "switch does not leave reset\n");
		return (ETIMEDOUT);
	}
	return (0);
}

static int
mt7531_setup(struct mt7531_softc *sc)
{
	uint32_t val;
	int p, v;
	bool port5_sgmii;

	MT7531_LOCK_ASSERT(sc);
	val = mt7531_read(sc, MT7531_CREV);
	if (CREV_ID(val) != MT7531_ID) {
		device_printf(sc->dev, "unexpected chip id %#x\n", val);
		return (ENXIO);
	}
	sc->rev = CREV_REV(val);
	port5_sgmii = (mt7531_read(sc, MT7531_TOP_SIG_SR) &
	    TOP_SIG_DUAL_SGMII) != 0;
	if ((sc->cpuports & (1u << 5)) != 0 &&
	    port5_sgmii == mt7531_is_rgmii(sc->port5_mode)) {
		device_printf(sc->dev, "port 5 of this switch is %s, not %s\n",
		    port5_sgmii ? "SGMII" : "RGMII",
		    mii_fdt_contype_to_name(sc->port5_mode));
		return (ENXIO);
	}

	/* Every MAC forced down before the software reset. */
	for (p = 0; p < MT7531_NPORTS; p++)
		mt7531_write(sc, MT7531_PMCR(p), PMCR_LINK_DOWN);
	mt7531_write(sc, MT7531_SYS_CTRL, SYS_CTRL_SW_RST | SYS_CTRL_REG_RST);
	DELAY(100);
	mt7531_rmw(sc, MT7531_SMT0_IOLB, 0, SMT0_IOLB_MDC);
	if (!port5_sgmii)
		mt7531_pll_setup(sc);

	/* PHY PLL on; EEE not advertised. */
	v = mt7531_phy_read_c45(sc, 0, MT7531_MMD_VEND2, CORE_PLL_GROUP4);
	if (v >= 0)
		mt7531_phy_write_c45(sc, 0, MT7531_MMD_VEND2, CORE_PLL_GROUP4,
		    (v | RG_SYSPLL_DMY2 | PHY_PLL_BYPASS_MODE) & ~PHY_PLL_OFF);
	for (p = 0; p < MT7531_NPHYS; p++)
		mt7531_phy_write_c45(sc, p, MT7531_MMD_AN, AN_EEE_ADV, 0);

	/* The CPU ports.  Port 5 or 6 as anything else stays down. */
	for (p = MT7531_NPHYS; p < MT7531_NPORTS; p++) {
		if ((sc->cpuports & (1u << p)) == 0) {
			mt7531_write(sc, MT7531_PMCR(p), PMCR_LINK_DOWN);
			continue;
		}
		if (p == 5 && !port5_sgmii)
			mt7531_rgmii_config(sc);
		else
			mt7531_pcs_config(sc, p);
		mt7531_write(sc, MT7531_PMCR(p), MT7531_CPU_PMCR |
		    ((sc->pause & (1u << p)) != 0 ?
		    PMCR_RX_FC | PMCR_TX_FC : 0));
	}

	/*
	 * Forwarding by VLAN table on every port, egress tagging as the
	 * table says, flooding to every port, trapped frames to the CPU.
	 */
	for (p = 0; p < MT7531_NPORTS; p++) {
		mt7531_rmw(sc, MT7531_PCR(p), PCR_MATRIX_MASK |
		    PCR_PORT_VLAN_MASK, PCR_MATRIX(MT7531_ALL_PORTS) |
		    PCR_PORT_VLAN_SECURITY);
		mt7531_rmw(sc, MT7531_PVC(p), PVC_EG_TAG_MASK |
		    PVC_VLAN_ATTR_MASK | PVC_SPEC_TAG, PVC_EG_TAG_TABLE);
	}
	mt7531_rmw(sc, MT7531_MFC, MFC_FFP_MASK,
	    MFC_BC_FFP(MT7531_ALL_PORTS) | MFC_UNM_FFP(MT7531_ALL_PORTS) |
	    MFC_UNU_FFP(MT7531_ALL_PORTS));
	mt7531_rmw(sc, MT7531_CFC, CFC_CPU_PMAP_MASK, sc->cpuports);
	mt7531_vlan_init(sc);

	/* PHYs on, with auto downshift and link-down power saving. */
	for (p = 0; p < MT7531_NPHYS; p++) {
		mt7531_phy_write(sc, p, MT7531_PHY_PAGE, 1);
		mt7531_phy_rmw(sc, p, MT7531_PHY_EXT_REG_14, 0,
		    PHY_EN_DOWNSHIFT);
		mt7531_phy_rmw(sc, p, MT7531_PHY_EXT_REG_17, 0,
		    PHY_LINKDOWN_POWER_SAVING);
		mt7531_phy_write(sc, p, MT7531_PHY_PAGE, 0);
		mt7531_phy_rmw(sc, p, MII_BMCR, BMCR_PDOWN, 0);
	}
	return (0);
}

/* ------------------------------------------------------- Port media */

static int
mt7531_ifmedia_upd(if_t ifp)
{
	struct mt7531_softc *sc = if_getsoftc(ifp);

	mii_mediachg(device_get_softc(sc->miibus[if_getdunit(ifp)]));
	return (0);
}

static void
mt7531_ifmedia_sts(if_t ifp, struct ifmediareq *ifmr)
{
	struct mt7531_softc *sc = if_getsoftc(ifp);
	struct mii_data *mii;

	mii = device_get_softc(sc->miibus[if_getdunit(ifp)]);
	mii_pollstat(mii);
	ifmr->ifm_active = mii->mii_media_active;
	ifmr->ifm_status = mii->mii_media_status;
}

/* The PHY port status from the MAC, without touching the PHYs. */
static void
mt7531_port_media(uint32_t pmsr, u_int *status, u_int *active)
{
	*status = IFM_AVALID;
	*active = IFM_ETHER;
	if ((pmsr & PMSR_LINK) == 0) {
		*active |= IFM_NONE;
		return;
	}
	*status |= IFM_ACTIVE;
	switch (pmsr & PMSR_SPEED_MASK) {
	case PMSR_SPEED_10:
		*active |= IFM_10_T;
		break;
	case PMSR_SPEED_100:
		*active |= IFM_100_TX;
		break;
	default:
		*active |= IFM_1000_T;
		break;
	}
	*active |= (pmsr & PMSR_DPX) != 0 ? IFM_FDX : IFM_HDX;
	if ((pmsr & PMSR_TX_FC) != 0)
		*active |= IFM_ETH_TXPAUSE;
	if ((pmsr & PMSR_RX_FC) != 0)
		*active |= IFM_ETH_RXPAUSE;
}

static void
mt7531_tick(void *arg)
{
	struct mt7531_softc *sc = arg;
	struct mii_data *mii;
	struct mii_softc *miisc;
	uint32_t pmsr;
	bool flap;
	int p;

	MT7531_LOCK_ASSERT(sc);
	flap = false;
	for (p = 0; p < MT7531_NPHYS; p++) {
		if (sc->miibus[p] == NULL)
			continue;
		mii = device_get_softc(sc->miibus[p]);
		pmsr = mt7531_read(sc, MT7531_PMSR(p));
		if (((mii->mii_media_status & IFM_ACTIVE) != 0) !=
		    ((pmsr & PMSR_LINK) != 0))
			flap = true;
		mt7531_port_media(pmsr, &mii->mii_media_status,
		    &mii->mii_media_active);
		LIST_FOREACH(miisc, &mii->mii_phys, mii_list) {
			if (IFM_INST(mii->mii_media.ifm_cur->ifm_media) ==
			    miisc->mii_inst)
				mii_phy_update(miisc, MII_POLLSTAT);
		}
	}
	/* Forget the addresses learned on a port that went down. */
	if (flap)
		mt7531_atu_flush(sc);
	callout_reset(&sc->tick, hz, mt7531_tick, sc);
}

/* ------------------------------------------------------------ miibus */

static int
mt7531_miibus_readreg(device_t dev, int phy, int reg)
{
	struct mt7531_softc *sc = device_get_softc(dev);
	int val;

	if (phy >= MT7531_NPHYS)
		return (0xffff);
	MT7531_LOCK(sc);
	val = mt7531_phy_read(sc, phy, reg);
	MT7531_UNLOCK(sc);
	return (val < 0 ? 0xffff : val);
}

static int
mt7531_miibus_writereg(device_t dev, int phy, int reg, int val)
{
	struct mt7531_softc *sc = device_get_softc(dev);
	int error;

	if (phy >= MT7531_NPHYS)
		return (ENXIO);
	MT7531_LOCK(sc);
	error = mt7531_phy_write(sc, phy, reg, val);
	MT7531_UNLOCK(sc);
	return (error);
}

/* ------------------------------------------------------ etherswitch */

static etherswitch_info_t *
mt7531_getinfo(device_t dev)
{
	struct mt7531_softc *sc = device_get_softc(dev);

	return (&sc->info);
}

static void
mt7531_es_lock(device_t dev)
{
	MT7531_LOCK((struct mt7531_softc *)device_get_softc(dev));
}

static void
mt7531_es_unlock(device_t dev)
{
	MT7531_UNLOCK((struct mt7531_softc *)device_get_softc(dev));
}

static int
mt7531_es_readreg(device_t dev, int reg)
{
	struct mt7531_softc *sc = device_get_softc(dev);

	MT7531_LOCK_ASSERT(sc);
	return (mt7531_read(sc, reg));
}

static int
mt7531_es_writereg(device_t dev, int reg, int val)
{
	struct mt7531_softc *sc = device_get_softc(dev);

	MT7531_LOCK_ASSERT(sc);
	mt7531_write(sc, reg, val);
	return (0);
}

static int
mt7531_getport(device_t dev, etherswitch_port_t *p)
{
	struct mt7531_softc *sc = device_get_softc(dev);
	struct ifmediareq *ifmr;
	struct mii_data *mii;
	uint32_t pmsr;

	if (p->es_port < 0 || p->es_port >= MT7531_NPORTS)
		return (EINVAL);
	MT7531_LOCK(sc);
	p->es_pvid = mt7531_read(sc, MT7531_PPBV1(p->es_port)) &
	    PPBV_PVID_MASK;
	p->es_flags = (sc->cpuports & (1u << p->es_port)) != 0 ?
	    ETHERSWITCH_PORT_CPU : 0;
	pmsr = mt7531_read(sc, MT7531_PMSR(p->es_port));
	MT7531_UNLOCK(sc);

	if (p->es_port < MT7531_NPHYS && sc->miibus[p->es_port] != NULL) {
		mii = device_get_softc(sc->miibus[p->es_port]);
		return (ifmedia_ioctl(mii->mii_ifp, &p->es_ifr,
		    &mii->mii_media, SIOCGIFMEDIA));
	}
	/* Ports 5 and 6: the MAC status. */
	ifmr = &p->es_ifmr;
	ifmr->ifm_count = 0;
	ifmr->ifm_mask = 0;
	ifmr->ifm_status = IFM_AVALID |
	    ((pmsr & PMSR_LINK) != 0 ? IFM_ACTIVE : 0);
	ifmr->ifm_active = IFM_ETHER |
	    (p->es_port == 5 && mt7531_is_rgmii(sc->port5_mode) ?
	    IFM_1000_T : IFM_2500_X) |
	    ((pmsr & PMSR_DPX) != 0 ? IFM_FDX : IFM_HDX);
	ifmr->ifm_current = ifmr->ifm_active;
	return (0);
}

static int
mt7531_setport(device_t dev, etherswitch_port_t *p)
{
	struct mt7531_softc *sc = device_get_softc(dev);
	struct mii_data *mii;

	if (p->es_port < 0 || p->es_port >= MT7531_NPORTS)
		return (EINVAL);
	if ((p->es_flags & ~ETHERSWITCH_PORT_CPU) != 0)
		return (ENOTSUP);
	if (p->es_pvid != 0) {
		MT7531_LOCK(sc);
		mt7531_rmw(sc, MT7531_PPBV1(p->es_port), PPBV_PVID_MASK,
		    p->es_pvid & PPBV_PVID_MASK);
		MT7531_UNLOCK(sc);
	}
	if (p->es_port < MT7531_NPHYS && sc->miibus[p->es_port] != NULL) {
		mii = device_get_softc(sc->miibus[p->es_port]);
		return (ifmedia_ioctl(mii->mii_ifp, &p->es_ifr,
		    &mii->mii_media, SIOCSIFMEDIA));
	}
	return (0);
}

static int
mt7531_getvgroup(device_t dev, etherswitch_vlangroup_t *vg)
{
	struct mt7531_softc *sc = device_get_softc(dev);
	uint32_t vawd1, vawd2;
	int i;

	if (vg->es_vlangroup < 0 || vg->es_vlangroup >= MT7531_NVLANGROUPS)
		return (EINVAL);
	vg->es_member_ports = 0;
	vg->es_untagged_ports = 0;
	vg->es_fid = 0;
	MT7531_LOCK(sc);
	vg->es_vid = sc->vid[vg->es_vlangroup];
	if ((vg->es_vid & ETHERSWITCH_VID_VALID) == 0 ||
	    mt7531_vtcr(sc, VTCR_FUNC_READ |
	    (vg->es_vid & ETHERSWITCH_VID_MASK)) != 0) {
		MT7531_UNLOCK(sc);
		return (0);
	}
	vawd1 = mt7531_read(sc, MT7531_VAWD1);
	vawd2 = mt7531_read(sc, MT7531_VAWD2);
	MT7531_UNLOCK(sc);
	if ((vawd1 & VAWD1_VALID) == 0)
		return (0);
	vg->es_member_ports = (vawd1 >> VAWD1_MEMBER_SHIFT) & VAWD1_MEMBER_MASK;
	for (i = 0; i < MT7531_NPORTS; i++) {
		if ((vawd2 & VAWD2_MASK(i)) == 0)
			vg->es_untagged_ports |= 1u << i;
	}
	vg->es_untagged_ports &= vg->es_member_ports;
	return (0);
}

static int
mt7531_setvgroup(device_t dev, etherswitch_vlangroup_t *vg)
{
	struct mt7531_softc *sc = device_get_softc(dev);
	int error, i, old, vid;

	if (vg->es_vlangroup < 0 || vg->es_vlangroup >= MT7531_NVLANGROUPS ||
	    vg->es_fid != 0)
		return (EINVAL);
	vid = vg->es_vid & ETHERSWITCH_VID_MASK;
	MT7531_LOCK(sc);
	for (i = 0; i < MT7531_NVLANGROUPS; i++) {
		if (vid != 0 && i != vg->es_vlangroup &&
		    sc->vid[i] == (vid | ETHERSWITCH_VID_VALID)) {
			MT7531_UNLOCK(sc);
			return (EBUSY);
		}
	}
	/* A new VID for the group drops the old one from the table. */
	old = sc->vid[vg->es_vlangroup];
	if ((old & ETHERSWITCH_VID_VALID) != 0 &&
	    (old & ETHERSWITCH_VID_MASK) != vid)
		mt7531_vtcr(sc, VTCR_FUNC_INVALIDATE |
		    (old & ETHERSWITCH_VID_MASK));
	error = 0;
	if (vid == 0) {
		sc->vid[vg->es_vlangroup] = 0;
	} else {
		sc->vid[vg->es_vlangroup] = vid | ETHERSWITCH_VID_VALID;
		if (vg->es_member_ports == 0)
			error = mt7531_vtcr(sc, VTCR_FUNC_INVALIDATE | vid);
		else
			error = mt7531_vlan_write(sc, vid,
			    vg->es_member_ports, vg->es_untagged_ports);
	}
	mt7531_atu_flush(sc);
	MT7531_UNLOCK(sc);
	return (error);
}

static int
mt7531_getconf(device_t dev, etherswitch_conf_t *conf)
{
	conf->cmd = ETHERSWITCH_CONF_VLAN_MODE;
	conf->vlan_mode = ETHERSWITCH_VLAN_DOT1Q;
	return (0);
}

static int
mt7531_setconf(device_t dev, etherswitch_conf_t *conf)
{
	if ((conf->cmd & ETHERSWITCH_CONF_VLAN_MODE) != 0 &&
	    conf->vlan_mode != ETHERSWITCH_VLAN_DOT1Q)
		return (EINVAL);
	return (0);
}

/* ----------------------------------------------------------- Attach */

/*
 * Find the CPU ports.  One whose link is not supported stays down; there
 * must be at least one other.
 */
static int
mt7531_parse_ports(struct mt7531_softc *sc, phandle_t node)
{
	phandle_t child, fixed, ports;
	pcell_t port, speed;
	mii_contype_t mode;
	bool rgmii;

	ports = ofw_bus_find_child(node, "ports");
	if (ports <= 0)
		ports = ofw_bus_find_child(node, "ethernet-ports");
	for (child = ports > 0 ? OF_child(ports) : 0; child > 0;
	    child = OF_peer(child)) {
		if (!ofw_bus_node_status_okay(child) ||
		    !OF_hasprop(child, "ethernet") ||
		    OF_getencprop(child, "reg", &port, sizeof(port)) !=
		    sizeof(port))
			continue;
		if (port != 5 && port != 6) {
			device_printf(sc->dev,
			    "port %u cannot be a CPU port\n", port);
			continue;
		}
		fixed = ofw_bus_find_child(child, "fixed-link");
		if (fixed <= 0 || OF_getencprop(fixed, "speed", &speed,
		    sizeof(speed)) != sizeof(speed))
			speed = 0;
		mode = mii_fdt_get_contype(child);
		rgmii = port == 5 && mt7531_is_rgmii(mode);
		if ((!rgmii && mode != MII_CONTYPE_2500BX) ||
		    speed != (rgmii ? 1000 : 2500) ||
		    !OF_hasprop(fixed, "full-duplex")) {
			device_printf(sc->dev, "CPU port %u: only a "
			    "2500base-x%s fixed link is supported\n", port,
			    port == 5 ? " or 1000 Mbit/s RGMII" : "");
			continue;
		}
		if (port == 5)
			sc->port5_mode = mode;
		sc->cpuports |= 1u << port;
		if (OF_hasprop(fixed, "pause"))
			sc->pause |= 1u << port;
	}
	if (sc->cpuports == 0) {
		device_printf(sc->dev, "no usable CPU port\n");
		return (ENXIO);
	}
	return (0);
}

static int
mt7531_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);
	device_set_desc(dev, "MediaTek MT7531 Ethernet switch");
	return (BUS_PROBE_DEFAULT);
}

static int
mt7531_detach(device_t dev)
{
	struct mt7531_softc *sc = device_get_softc(dev);
	int error, p;

	callout_drain(&sc->tick);
	error = bus_generic_detach(dev);
	if (error != 0)
		return (error);
	for (p = 0; p < MT7531_NPHYS; p++) {
		if (sc->ifp[p] != NULL)
			if_free(sc->ifp[p]);
	}
	mtx_destroy(&sc->mtx);
	return (0);
}

static int
mt7531_attach(device_t dev)
{
	struct mt7531_softc *sc = device_get_softc(dev);
	phandle_t node;
	pcell_t reg;
	int error, p;

	sc->dev = dev;
	node = ofw_bus_get_node(dev);
	mtx_init(&sc->mtx, device_get_nameunit(dev), NULL, MTX_DEF);
	callout_init_mtx(&sc->tick, &sc->mtx, 0);
	if (OF_getencprop(node, "reg", &reg, sizeof(reg)) != sizeof(reg)) {
		device_printf(dev, "no MDIO address\n");
		error = ENXIO;
		goto fail;
	}
	sc->smi = reg;
	if ((error = mt7531_parse_ports(sc, node)) != 0)
		goto fail;
	if ((error = mt7531_reset(sc, node)) != 0)
		goto fail;
	MT7531_LOCK(sc);
	error = mt7531_setup(sc);
	MT7531_UNLOCK(sc);
	if (error != 0)
		goto fail;
	if (bootverbose)
		device_printf(dev, "rev %d, CPU ports %#x\n", sc->rev,
		    sc->cpuports);

	strlcpy(sc->info.es_name, "MediaTek MT7531", sizeof(sc->info.es_name));
	sc->info.es_nports = MT7531_NPORTS;
	sc->info.es_nvlangroups = MT7531_NVLANGROUPS;
	sc->info.es_vlan_caps = ETHERSWITCH_VLAN_DOT1Q;

	snprintf(sc->ifname, sizeof(sc->ifname), "%sport",
	    device_get_nameunit(dev));
	for (p = 0; p < MT7531_NPHYS; p++) {
		sc->ifp[p] = if_alloc(IFT_ETHER);
		if_setsoftc(sc->ifp[p], sc);
		if_setflagbits(sc->ifp[p], IFF_UP | IFF_BROADCAST |
		    IFF_DRV_RUNNING | IFF_SIMPLEX, 0);
		if_initname(sc->ifp[p], sc->ifname, p);
		if (mii_attach(dev, &sc->miibus[p], sc->ifp[p],
		    mt7531_ifmedia_upd, mt7531_ifmedia_sts, BMSR_DEFCAPMASK,
		    p, MII_OFFSET_ANY, 0) != 0) {
			device_printf(dev, "port %d: no PHY\n", p);
			sc->miibus[p] = NULL;
		}
	}
	bus_identify_children(dev);
	bus_attach_children(dev);
	MT7531_LOCK(sc);
	callout_reset(&sc->tick, hz, mt7531_tick, sc);
	MT7531_UNLOCK(sc);
	return (0);
fail:
	mt7531_detach(dev);
	return (error);
}

static device_method_t mt7531_methods[] = {
	DEVMETHOD(device_probe,		mt7531_probe),
	DEVMETHOD(device_attach,	mt7531_attach),
	DEVMETHOD(device_detach,	mt7531_detach),

	DEVMETHOD(bus_add_child,	device_add_child_ordered),

	DEVMETHOD(miibus_readreg,	mt7531_miibus_readreg),
	DEVMETHOD(miibus_writereg,	mt7531_miibus_writereg),

	DEVMETHOD(etherswitch_getinfo,	mt7531_getinfo),
	DEVMETHOD(etherswitch_lock,	mt7531_es_lock),
	DEVMETHOD(etherswitch_unlock,	mt7531_es_unlock),
	DEVMETHOD(etherswitch_readreg,	mt7531_es_readreg),
	DEVMETHOD(etherswitch_writereg,	mt7531_es_writereg),
	DEVMETHOD(etherswitch_readphyreg, mt7531_miibus_readreg),
	DEVMETHOD(etherswitch_writephyreg, mt7531_miibus_writereg),
	DEVMETHOD(etherswitch_getport,	mt7531_getport),
	DEVMETHOD(etherswitch_setport,	mt7531_setport),
	DEVMETHOD(etherswitch_getvgroup, mt7531_getvgroup),
	DEVMETHOD(etherswitch_setvgroup, mt7531_setvgroup),
	DEVMETHOD(etherswitch_getconf,	mt7531_getconf),
	DEVMETHOD(etherswitch_setconf,	mt7531_setconf),
	DEVMETHOD_END
};

static DEFINE_CLASS_0(mt7531sw, mt7531_driver, mt7531_methods,
    sizeof(struct mt7531_softc));

DRIVER_MODULE(mt7531sw, mdio, mt7531_driver, NULL, NULL);
DRIVER_MODULE(miibus, mt7531sw, miibus_driver, NULL, NULL);
DRIVER_MODULE_ORDERED(etherswitch, mt7531sw, etherswitch_driver, NULL, NULL,
    SI_ORDER_ANY);
MODULE_DEPEND(mt7531sw, mdio, 1, 1, 1);
MODULE_DEPEND(mt7531sw, etherswitch, 1, 1, 1);
FDTCOMPAT_PNP_INFO(compat_data, mdio);
