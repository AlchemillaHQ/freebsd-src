/*
 * Copyright (c) 2026 Hayzam Sherif <hayzam@FreeBSD.org>
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */

/*
 * MediaTek Ethernet frame engine.
 *
 * The frame engine has two GMACs behind the GDM forwarding blocks and one
 * set of DMA engines that both share.  Transmit uses QDMA: a linked list
 * of descriptors, each frame tagged with its forward port, plus a free
 * queue of buffers that QDMA uses internally.  Receive uses PDMA ring 0,
 * and the descriptor tells which GDM the frame came from.  Each enabled
 * "mediatek,eth-mac" child gets an ifnet.
 *
 * GMACs connect through the SGMII PCS of SGMIISYS0/1 (syscons, as are the
 * ETHSYS system and reset registers).  Only 2500base-x fixed links are
 * supported so far.  The devices on the MDIO lines (PHYs, a switch) attach
 * to an "mdio" child for the "mdio-bus" node.  What differs between
 * versions of the frame engine is in struct mtketh_conf.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mbuf.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/sysctl.h>

#include <machine/atomic.h>
#include <machine/bus.h>

#include <net/bpf.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/if_var.h>
#include <net/if_vlan_var.h>

#include <netinet/in.h>
#include <netinet/ip.h>
#include <netinet/ip6.h>
#include <netinet/tcp.h>

#include <dev/clk/clk.h>
#include <dev/fdt/fdt_common.h>
#include <dev/fdt/simplebus.h>
#include <dev/mii/mii.h>
#include <dev/mii/miivar.h>
#include <dev/mii/mii_fdt.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/syscon/syscon.h>

#include <dev/mtketh/if_mtkethreg.h>

#include "mdio_if.h"
#include "syscon_if.h"

#define	MTKETH_NMACS		2
#define	MTKETH_TX_RING		1024
#define	MTKETH_TX_MAXSEGS	35	/* a 64 KB TSO frame in clusters */
#define	MTKETH_TX_MAXSIZE	(IP_MAXPACKET + ETHER_HDR_LEN + \
				    ETHER_VLAN_ENCAP_LEN)
#define	MTKETH_TX_MINSEG	16	/* shortest segment TX DMA takes */
#define	MTKETH_FQ_CNT		2048
#define	MTKETH_FQ_PAGE		2048
#define	MTKETH_RX_RING		1024
#define	MTKETH_RX_BUF		MCLBYTES
#define	MTKETH_RX_BUDGET	256
#define	MTKETH_CSUM_FEATURES	(CSUM_IP | CSUM_TCP | CSUM_UDP | \
				    CSUM_TCP_IPV6 | CSUM_UDP_IPV6)

/* Interrupt moderation: RX after 8 frames or 20 us, TX after 16 or 40 us. */
#define	MTKETH_DELAY_INT						\
	(DLY_RX_EN | (8u << DLY_RX_PINT_SHIFT) | (1u << DLY_RX_PTIME_SHIFT) | \
	 DLY_TX_EN | (16u << DLY_TX_PINT_SHIFT) | (2u << DLY_TX_PTIME_SHIFT))

#define	RD4(sc, off)		bus_read_4((sc)->res, (off))
#define	WR4(sc, off, val)	bus_write_4((sc)->res, (off), (val))
#define	MD4(sc, off, clr, set)						\
	WR4((sc), (off), (RD4((sc), (off)) & ~(clr)) | (set))
#define	PDMA(sc, off)		((sc)->conf->pdma + (off))
#define	QDMA(sc, off)		((sc)->conf->qdma + (off))

#define	MTKETH_LOCK(sc)		mtx_lock(&(sc)->mtx)
#define	MTKETH_UNLOCK(sc)	mtx_unlock(&(sc)->mtx)
#define	MTKETH_ASSERT_LOCKED(sc) mtx_assert(&(sc)->mtx, MA_OWNED)

struct mtketh_softc;

/* What differs between versions of the frame engine. */
struct mtketh_conf {
	bus_size_t		pdma;		/* PDMA registers */
	bus_size_t		qdma;		/* QDMA registers */
	bus_size_t		mib;		/* GDM MIB counters */
	uint32_t		rst;		/* ETHSYS RSTCTRL bits */
	uint32_t		rst_idle;	/* ETHSYS idle checks, or 0 */
	const char * const	*clks;		/* clocks, in enable order */
	int			nclks;
	void			(*init)(struct mtketh_softc *);
};

/* GDM MIB counters, accumulated from the read-to-clear registers. */
struct mtketh_mib {
	uint64_t		rx_bytes;
	uint64_t		rx_frames;
	uint64_t		rx_overflow;
	uint64_t		rx_fcs_errors;
	uint64_t		rx_short;
	uint64_t		rx_long;
	uint64_t		rx_csum_errors;
	uint64_t		rx_pause;
	uint64_t		tx_skip;
	uint64_t		tx_collisions;
	uint64_t		tx_bytes;
	uint64_t		tx_frames;
};

struct mtketh_mac {
	struct mtketh_softc	*sc;
	int			id;
	if_t			ifp;
	struct ifmedia		media;
	struct syscon		*pcs;
	bool			pause;
	bool			attached;
	bool			running;
	bool			link;
	bool			oactive;
	uint8_t			eaddr[ETHER_ADDR_LEN];
	struct mtketh_mib	mib;
};

struct mtketh_buf {
	struct mbuf		*m;
	bus_dmamap_t		map;
};

struct mtketh_softc {
	device_t		dev;
	const struct mtketh_conf *conf;
	struct resource		*res;
	struct resource		*irq_res[2];	/* fe1 (TX), fe2 (RX) */
	void			*irq_cookie[2];
	clk_t			*clks;
	int			nclks;
	struct mtx		mtx;
	struct mtx		mdio_mtx;
	struct callout		tick;
	struct syscon		*ethsys;
	struct mtketh_mac	*mac[MTKETH_NMACS];
	int			nrunning;
	bool			dma_running;

	/* QDMA transmit ring and free queue. */
	bus_dma_tag_t		txd_tag;
	bus_dmamap_t		txd_map;
	struct mtketh_txd	*txd;
	bus_addr_t		txd_pa;
	bus_dma_tag_t		txbuf_tag;
	struct mtketh_buf	txbuf[MTKETH_TX_RING];
	int			tx_next;	/* next free descriptor */
	int			tx_last;	/* last released descriptor */
	int			tx_free;
	bus_dma_tag_t		fq_tag;
	bus_dmamap_t		fq_map;
	struct mtketh_txd	*fq;
	bus_addr_t		fq_pa;
	bus_dma_tag_t		fqbuf_tag;
	bus_dmamap_t		fqbuf_map;
	void			*fqbuf;
	bus_addr_t		fqbuf_pa;

	/* PDMA receive ring 0. */
	bus_dma_tag_t		rxd_tag;
	bus_dmamap_t		rxd_map;
	struct mtketh_rxd	*rxd;
	bus_addr_t		rxd_pa;
	bus_dma_tag_t		rxbuf_tag;
	struct mtketh_buf	rxbuf[MTKETH_RX_RING];
	bus_dmamap_t		rx_spare;
	int			rx_idx;		/* last descriptor given back */

	/* Statistics. */
	uint64_t		rx_nombuf;
	uint64_t		rx_badport;
	uint64_t		rx_badlen;
	uint64_t		tx_defrag;
	uint64_t		tx_minseg;
};

static void	mtketh_start_locked(struct mtketh_mac *);
static int	mtketh_tx_reclaim(struct mtketh_softc *);

/* ------------------------------------------------------------- MDIO */

static int
mtketh_mdio_wait(struct mtketh_softc *sc)
{
	int i;

	for (i = 0; i < 10000; i++) {
		if ((RD4(sc, MAC_PIAC) & PIAC_ACCESS) == 0)
			return (0);
		DELAY(1);
	}
	return (ETIMEDOUT);
}

static int
mtketh_mdio_readreg(device_t dev, int phy, int reg)
{
	struct mtketh_softc *sc = device_get_softc(dev);
	int val;

	mtx_lock(&sc->mdio_mtx);
	val = -1;
	if (mtketh_mdio_wait(sc) == 0) {
		WR4(sc, MAC_PIAC, PIAC_ACCESS | PIAC_START_C22 |
		    PIAC_CMD_READ | ((phy & 0x1f) << PIAC_ADDR_SHIFT) |
		    ((reg & 0x1f) << PIAC_REG_SHIFT));
		if (mtketh_mdio_wait(sc) == 0)
			val = RD4(sc, MAC_PIAC) & PIAC_DATA_MASK;
	}
	mtx_unlock(&sc->mdio_mtx);
	return (val);
}

static int
mtketh_mdio_writereg(device_t dev, int phy, int reg, int val)
{
	struct mtketh_softc *sc = device_get_softc(dev);
	int error;

	mtx_lock(&sc->mdio_mtx);
	error = mtketh_mdio_wait(sc);
	if (error == 0) {
		WR4(sc, MAC_PIAC, PIAC_ACCESS | PIAC_START_C22 |
		    PIAC_CMD_WRITE | ((phy & 0x1f) << PIAC_ADDR_SHIFT) |
		    ((reg & 0x1f) << PIAC_REG_SHIFT) | (val & PIAC_DATA_MASK));
		error = mtketh_mdio_wait(sc);
	}
	mtx_unlock(&sc->mdio_mtx);
	return (error);
}

/* The MDC rate comes from the "clock-frequency" of the MDIO node. */
static void
mtketh_mdio_init(struct mtketh_softc *sc, phandle_t mdio)
{
	uint32_t freq;

	freq = 0;
	OF_getencprop(mdio, "clock-frequency", &freq, sizeof(freq));
	if (freq == 0)
		freq = 2500000;
	MD4(sc, MAC_PPSC, PPSC_MDC_CFG_MASK, PPSC_MDC_TURBO |
	    (MIN(howmany(25000000, freq), 63) << PPSC_MDC_CFG_SHIFT));
}

/* The MDIO bus is the only child; it gets the "mdio-bus" node. */
static void
mtketh_mdio_add(struct mtketh_softc *sc, phandle_t mdio)
{
	struct ofw_bus_devinfo *obd;
	device_t child;

	obd = malloc(sizeof(*obd), M_DEVBUF, M_WAITOK | M_ZERO);
	if (ofw_bus_gen_setup_devinfo(obd, mdio) != 0) {
		free(obd, M_DEVBUF);
		return;
	}
	child = device_add_child(sc->dev, "mdio", DEVICE_UNIT_ANY);
	device_set_ivars(child, obd);
	bus_attach_children(sc->dev);
}

static void
mtketh_child_deleted(device_t dev, device_t child)
{
	struct ofw_bus_devinfo *obd = device_get_ivars(child);

	if (obd != NULL) {
		ofw_bus_gen_destroy_devinfo(obd);
		free(obd, M_DEVBUF);
	}
}

static const struct ofw_bus_devinfo *
mtketh_get_devinfo(device_t dev, device_t child)
{
	return (device_get_ivars(child));
}

/* -------------------------------------------------------------- DMA */

static void
mtketh_dmamap_cb(void *arg, bus_dma_segment_t *segs, int nseg, int error)
{
	if (error != 0)
		return;
	if (nseg != 1)
		panic("%s: %d segments", __func__, nseg);
	*(bus_addr_t *)arg = segs[0].ds_addr;
}

static int
mtketh_dma_alloc(struct mtketh_softc *sc, bus_size_t size, bus_size_t align,
    bus_dma_tag_t *tag, bus_dmamap_t *map, void **va, bus_addr_t *pa)
{
	int error;

	error = bus_dma_tag_create(bus_get_dma_tag(sc->dev), align, 0,
	    BUS_SPACE_MAXADDR_32BIT, BUS_SPACE_MAXADDR, NULL, NULL,
	    size, 1, size, 0, NULL, NULL, tag);
	if (error != 0)
		return (error);
	error = bus_dmamem_alloc(*tag, va,
	    BUS_DMA_COHERENT | BUS_DMA_WAITOK | BUS_DMA_ZERO, map);
	if (error != 0)
		return (error);
	return (bus_dmamap_load(*tag, *map, *va, size, mtketh_dmamap_cb, pa,
	    BUS_DMA_NOWAIT));
}

static void
mtketh_dma_free(bus_dma_tag_t tag, bus_dmamap_t map, void *va)
{
	if (va != NULL) {
		bus_dmamap_unload(tag, map);
		bus_dmamem_free(tag, va, map);
	}
	if (tag != NULL)
		bus_dma_tag_destroy(tag);
}

static int
mtketh_newbuf(struct mtketh_softc *sc, int i)
{
	bus_dma_segment_t seg;
	bus_dmamap_t map;
	struct mbuf *m;
	int nsegs;

	m = m_getcl(M_NOWAIT, MT_DATA, M_PKTHDR);
	if (m == NULL)
		return (ENOBUFS);
	m->m_len = m->m_pkthdr.len = MTKETH_RX_BUF;
	if (bus_dmamap_load_mbuf_sg(sc->rxbuf_tag, sc->rx_spare, m, &seg,
	    &nsegs, BUS_DMA_NOWAIT) != 0) {
		m_freem(m);
		return (ENOBUFS);
	}
	if (sc->rxbuf[i].m != NULL) {
		bus_dmamap_sync(sc->rxbuf_tag, sc->rxbuf[i].map,
		    BUS_DMASYNC_POSTREAD);
		bus_dmamap_unload(sc->rxbuf_tag, sc->rxbuf[i].map);
	}
	map = sc->rxbuf[i].map;
	sc->rxbuf[i].map = sc->rx_spare;
	sc->rx_spare = map;
	sc->rxbuf[i].m = m;
	bus_dmamap_sync(sc->rxbuf_tag, sc->rxbuf[i].map, BUS_DMASYNC_PREREAD);
	sc->rxd[i].rxd1 = htole32((uint32_t)seg.ds_addr);
	return (0);
}

static void
mtketh_rx_rearm(struct mtketh_softc *sc, int i)
{
	sc->rxd[i].rxd3 = 0;
	sc->rxd[i].rxd4 = 0;
	sc->rxd[i].rxd2 = htole32(RXD2_PLEN0(MTKETH_RX_BUF));
}

static int
mtketh_dma_init(struct mtketh_softc *sc)
{
	bus_addr_t pa;
	int error, i;

	/* QDMA free queue: descriptors and their buffer pages. */
	error = mtketh_dma_alloc(sc, MTKETH_FQ_CNT * sizeof(struct mtketh_txd),
	    64, &sc->fq_tag, &sc->fq_map, (void **)&sc->fq, &sc->fq_pa);
	if (error != 0)
		return (error);
	error = mtketh_dma_alloc(sc, MTKETH_FQ_CNT * MTKETH_FQ_PAGE, PAGE_SIZE,
	    &sc->fqbuf_tag, &sc->fqbuf_map, &sc->fqbuf, &sc->fqbuf_pa);
	if (error != 0)
		return (error);
	for (i = 0; i < MTKETH_FQ_CNT; i++) {
		pa = sc->fq_pa + ((i + 1) % MTKETH_FQ_CNT) *
		    sizeof(struct mtketh_txd);
		sc->fq[i].txd1 = htole32(sc->fqbuf_pa + i * MTKETH_FQ_PAGE);
		sc->fq[i].txd2 = htole32(pa);
		sc->fq[i].txd3 = htole32(TXD3_PLEN0(MTKETH_FQ_PAGE));
	}
	bus_dmamap_sync(sc->fq_tag, sc->fq_map, BUS_DMASYNC_PREWRITE);

	/* QDMA transmit ring, a circular linked list. */
	error = mtketh_dma_alloc(sc, MTKETH_TX_RING * sizeof(struct mtketh_txd),
	    64, &sc->txd_tag, &sc->txd_map, (void **)&sc->txd, &sc->txd_pa);
	if (error != 0)
		return (error);
	error = bus_dma_tag_create(bus_get_dma_tag(sc->dev), 1, 0,
	    BUS_SPACE_MAXADDR_32BIT, BUS_SPACE_MAXADDR, NULL, NULL,
	    MTKETH_TX_MAXSIZE, MTKETH_TX_MAXSEGS, 0xffff, 0,
	    NULL, NULL, &sc->txbuf_tag);
	if (error != 0)
		return (error);
	for (i = 0; i < MTKETH_TX_RING; i++) {
		pa = sc->txd_pa + ((i + 1) % MTKETH_TX_RING) *
		    sizeof(struct mtketh_txd);
		sc->txd[i].txd2 = htole32(pa);
		sc->txd[i].txd3 = htole32(TXD3_LS0 | TXD3_OWNER_CPU);
		error = bus_dmamap_create(sc->txbuf_tag, 0, &sc->txbuf[i].map);
		if (error != 0)
			return (error);
	}
	bus_dmamap_sync(sc->txd_tag, sc->txd_map, BUS_DMASYNC_PREWRITE);
	sc->tx_next = 0;
	sc->tx_last = MTKETH_TX_RING - 1;
	sc->tx_free = MTKETH_TX_RING - 2;

	/* PDMA receive ring 0. */
	error = mtketh_dma_alloc(sc, MTKETH_RX_RING * sizeof(struct mtketh_rxd),
	    64, &sc->rxd_tag, &sc->rxd_map, (void **)&sc->rxd, &sc->rxd_pa);
	if (error != 0)
		return (error);
	error = bus_dma_tag_create(bus_get_dma_tag(sc->dev), 1, 0,
	    BUS_SPACE_MAXADDR_32BIT, BUS_SPACE_MAXADDR, NULL, NULL,
	    MTKETH_RX_BUF, 1, MTKETH_RX_BUF, 0, NULL, NULL, &sc->rxbuf_tag);
	if (error != 0)
		return (error);
	error = bus_dmamap_create(sc->rxbuf_tag, 0, &sc->rx_spare);
	if (error != 0)
		return (error);
	for (i = 0; i < MTKETH_RX_RING; i++) {
		error = bus_dmamap_create(sc->rxbuf_tag, 0, &sc->rxbuf[i].map);
		if (error != 0)
			return (error);
		if ((error = mtketh_newbuf(sc, i)) != 0)
			return (error);
		mtketh_rx_rearm(sc, i);
	}
	bus_dmamap_sync(sc->rxd_tag, sc->rxd_map, BUS_DMASYNC_PREWRITE);
	sc->rx_idx = MTKETH_RX_RING - 1;
	return (0);
}

static void
mtketh_dma_release(struct mtketh_softc *sc)
{
	struct mtketh_buf *b;
	int i;

	for (i = 0; i < MTKETH_TX_RING; i++) {
		b = &sc->txbuf[i];
		if (b->m != NULL) {
			bus_dmamap_sync(sc->txbuf_tag, b->map,
			    BUS_DMASYNC_POSTWRITE);
			bus_dmamap_unload(sc->txbuf_tag, b->map);
			m_freem(b->m);
		}
		if (b->map != NULL)
			bus_dmamap_destroy(sc->txbuf_tag, b->map);
	}
	for (i = 0; i < MTKETH_RX_RING; i++) {
		b = &sc->rxbuf[i];
		if (b->m != NULL) {
			bus_dmamap_sync(sc->rxbuf_tag, b->map,
			    BUS_DMASYNC_POSTREAD);
			bus_dmamap_unload(sc->rxbuf_tag, b->map);
			m_freem(b->m);
		}
		if (b->map != NULL)
			bus_dmamap_destroy(sc->rxbuf_tag, b->map);
	}
	if (sc->rx_spare != NULL)
		bus_dmamap_destroy(sc->rxbuf_tag, sc->rx_spare);
	if (sc->txbuf_tag != NULL)
		bus_dma_tag_destroy(sc->txbuf_tag);
	if (sc->rxbuf_tag != NULL)
		bus_dma_tag_destroy(sc->rxbuf_tag);
	mtketh_dma_free(sc->rxd_tag, sc->rxd_map, sc->rxd);
	mtketh_dma_free(sc->txd_tag, sc->txd_map, sc->txd);
	mtketh_dma_free(sc->fqbuf_tag, sc->fqbuf_map, sc->fqbuf);
	mtketh_dma_free(sc->fq_tag, sc->fq_map, sc->fq);
}

static void
mtketh_dma_start(struct mtketh_softc *sc)
{
	int q;

	/* Free queue. */
	WR4(sc, QDMA(sc, QDMA_FQ_HEAD), sc->fq_pa);
	WR4(sc, QDMA(sc, QDMA_FQ_TAIL), sc->fq_pa +
	    (MTKETH_FQ_CNT - 1) * sizeof(struct mtketh_txd));
	WR4(sc, QDMA(sc, QDMA_FQ_CNT), (MTKETH_FQ_CNT << 16) | MTKETH_FQ_CNT);
	WR4(sc, QDMA(sc, QDMA_FQ_BLEN), MTKETH_FQ_PAGE << 16);

	/* Transmit ring: everything up to the last descriptor is free. */
	WR4(sc, QDMA(sc, QTX_CTX_PTR), sc->txd_pa);
	WR4(sc, QDMA(sc, QTX_DTX_PTR), sc->txd_pa);
	WR4(sc, QDMA(sc, QTX_CRX_PTR), sc->txd_pa +
	    (MTKETH_TX_RING - 1) * sizeof(struct mtketh_txd));
	WR4(sc, QDMA(sc, QTX_DRX_PTR), sc->txd_pa +
	    (MTKETH_TX_RING - 1) * sizeof(struct mtketh_txd));
	for (q = 0; q < QDMA_NQUEUES; q++) {
		WR4(sc, QDMA(sc, QTX_CFG(q)), QTX_CFG_RES_THRES);
		WR4(sc, QDMA(sc, QTX_SCH(q)), QTX_SCH_DEFAULT);
	}
	WR4(sc, QDMA(sc, QDMA_TX_SCH_RATE(0)), QDMA_TX_SCH_MAX_WFQ);
	WR4(sc, QDMA(sc, QDMA_TX_SCH_RATE(1)), QDMA_TX_SCH_MAX_WFQ);
	WR4(sc, QDMA(sc, QDMA_FC_THRES), QDMA_FC_THRES_DEFAULT);
	WR4(sc, QDMA(sc, QDMA_HRED), 0);

	/* Receive ring 0: all descriptors belong to the hardware. */
	WR4(sc, PDMA(sc, PDMA_RX_BASE), sc->rxd_pa);
	WR4(sc, PDMA(sc, PDMA_RX_MAX_CNT), MTKETH_RX_RING);
	WR4(sc, PDMA(sc, PDMA_RST_IDX), PDMA_RST_DRX_IDX0);
	WR4(sc, PDMA(sc, PDMA_RX_CRX_IDX), sc->rx_idx);

	/* The GDMs forward to PDMA, so only QDMA transmit is used. */
	MD4(sc, QDMA(sc, QDMA_GLO_CFG), 0, GLO_TX_DMA_EN | GLO_TX_BT_32DW |
	    GLO_NDP_CO_PRO | GLO_RX_2B_OFFSET | GLO_TX_WB_DDONE |
	    GLO_MULTI_CNT | GLO_RESV_BUF | GLO_WCOMP_EN | GLO_DMAD_WR_WDONE |
	    GLO_CHK_DDONE_EN | GLO_LEAKY_BUCKET_EN);
	WR4(sc, PDMA(sc, PDMA_GLO_CFG), GLO_RX_DMA_EN | GLO_RX_BT_32DW |
	    GLO_MULTI_EN);
	sc->dma_running = true;
}

static void
mtketh_dma_stop(struct mtketh_softc *sc)
{
	const uint32_t en = GLO_TX_WB_DDONE | GLO_RX_DMA_EN | GLO_TX_DMA_EN;
	const uint32_t busy = GLO_RX_DMA_BUSY | GLO_TX_DMA_BUSY;
	int i;

	if (!sc->dma_running)
		return;
	WR4(sc, QDMA(sc, QDMA_INT_MASK), 0);
	WR4(sc, PDMA(sc, PDMA_INT_MASK), 0);
	MD4(sc, QDMA(sc, QDMA_GLO_CFG), en, 0);
	MD4(sc, PDMA(sc, PDMA_GLO_CFG), en, 0);
	for (i = 0; i < 1000; i++) {
		if ((RD4(sc, QDMA(sc, QDMA_GLO_CFG)) & busy) == 0 &&
		    (RD4(sc, PDMA(sc, PDMA_GLO_CFG)) & busy) == 0)
			break;
		DELAY(100);
	}
	if (i == 1000)
		device_printf(sc->dev, "DMA does not stop\n");
	sc->dma_running = false;
}

/* --------------------------------------------------------- Transmit */

/* Make the first len bytes contiguous and writable. */
static struct mbuf *
mtketh_pullup(struct mbuf *m, int len)
{
	if (!M_WRITABLE(m))
		return (m_copyup(m, len, 0));
	if (m->m_len < len)
		return (m_pullup(m, len));
	return (m);
}

/*
 * For TSO the GDM takes the MSS from the TCP checksum field, where the
 * stack left the pseudo-header sum; the hardware computes the checksums
 * of the segments itself.
 */
static int
mtketh_tso_setup(struct mbuf **mp)
{
	struct ether_header *eh;
	struct ip *ip;
	struct ip6_hdr *ip6;
	struct tcphdr *th;
	struct mbuf *m;
	int off;

	off = ETHER_HDR_LEN;
	m = mtketh_pullup(*mp, off + sizeof(struct ip6_hdr));
	if (m == NULL)
		goto fail;
	eh = mtod(m, struct ether_header *);
	switch (ntohs(eh->ether_type)) {
	case ETHERTYPE_IP:
		ip = mtodo(m, off);
		if (ip->ip_p != IPPROTO_TCP)
			goto bad;
		off += ip->ip_hl << 2;
		break;
	case ETHERTYPE_IPV6:
		ip6 = mtodo(m, off);
		if (ip6->ip6_nxt != IPPROTO_TCP)
			goto bad;
		off += sizeof(struct ip6_hdr);
		break;
	default:
		goto bad;
	}
	m = mtketh_pullup(m, off + sizeof(struct tcphdr));
	if (m == NULL)
		goto fail;
	th = mtodo(m, off);
	th->th_sum = htons(m->m_pkthdr.tso_segsz);
	*mp = m;
	return (0);
bad:
	m_freem(m);
fail:
	*mp = NULL;
	return (ENOBUFS);
}

/*
 * TX DMA must not be given a segment shorter than MTKETH_TX_MINSEG
 * bytes.  Of the clusters m_defrag() returns only the last one can be
 * short; top it up from the one before.
 */
static struct mbuf *
mtketh_tx_minseg(struct mbuf *m0)
{
	struct mbuf *m, *n, *prev;

	m = m_defrag(m0, M_NOWAIT);
	if (m == NULL) {
		m_freem(m0);
		return (NULL);
	}
	prev = NULL;
	for (n = m; n->m_next != NULL; n = n->m_next)
		prev = n;
	if (prev != NULL && n->m_len < MTKETH_TX_MINSEG &&
	    prev->m_len >= 2 * MTKETH_TX_MINSEG &&
	    M_TRAILINGSPACE(n) >= MTKETH_TX_MINSEG) {
		memmove(mtod(n, char *) + MTKETH_TX_MINSEG, mtod(n, char *),
		    n->m_len);
		memcpy(mtod(n, char *), mtod(prev, char *) + prev->m_len -
		    MTKETH_TX_MINSEG, MTKETH_TX_MINSEG);
		prev->m_len -= MTKETH_TX_MINSEG;
		n->m_len += MTKETH_TX_MINSEG;
	}
	return (m);
}

static int
mtketh_encap(struct mtketh_mac *mac, struct mbuf **mp)
{
	struct mtketh_softc *sc = mac->sc;
	bus_dma_segment_t segs[MTKETH_TX_MAXSEGS];
	bus_dmamap_t map;
	struct mbuf *m;
	uint32_t txd5, txd6;
	int error, first, i, last, nsegs, s;

	MTKETH_ASSERT_LOCKED(sc);
	if (((*mp)->m_pkthdr.csum_flags & CSUM_TSO) != 0 &&
	    (error = mtketh_tso_setup(mp)) != 0)
		return (error);
	first = sc->tx_next;
	map = sc->txbuf[first].map;
	error = bus_dmamap_load_mbuf_sg(sc->txbuf_tag, map, *mp, segs, &nsegs,
	    BUS_DMA_NOWAIT);
	if (error == EFBIG) {
		m = m_collapse(*mp, M_NOWAIT, MTKETH_TX_MAXSEGS);
		if (m == NULL) {
			m_freem(*mp);
			*mp = NULL;
			return (ENOBUFS);
		}
		*mp = m;
		sc->tx_defrag++;
		error = bus_dmamap_load_mbuf_sg(sc->txbuf_tag, map, *mp, segs,
		    &nsegs, BUS_DMA_NOWAIT);
	}
	if (error != 0) {
		m_freem(*mp);
		*mp = NULL;
		return (error);
	}
	for (s = 0; s < nsegs; s++) {
		if (segs[s].ds_len < MTKETH_TX_MINSEG)
			break;
	}
	if (s < nsegs && nsegs > 1) {
		bus_dmamap_unload(sc->txbuf_tag, map);
		*mp = mtketh_tx_minseg(*mp);
		if (*mp == NULL)
			return (ENOBUFS);
		sc->tx_minseg++;
		error = bus_dmamap_load_mbuf_sg(sc->txbuf_tag, map, *mp, segs,
		    &nsegs, BUS_DMA_NOWAIT);
		if (error != 0) {
			m_freem(*mp);
			*mp = NULL;
			return (error);
		}
	}
	if (nsegs > sc->tx_free) {
		bus_dmamap_unload(sc->txbuf_tag, map);
		return (ENOBUFS);
	}
	bus_dmamap_sync(sc->txbuf_tag, map, BUS_DMASYNC_PREWRITE);

	txd5 = 0;
	if (((*mp)->m_pkthdr.csum_flags & (MTKETH_CSUM_FEATURES |
	    CSUM_TSO)) != 0)
		txd5 = TXD5_CSUM;
	if (((*mp)->m_pkthdr.csum_flags & CSUM_TSO) != 0)
		txd5 |= TXD5_TSO;
	txd6 = 0;
	if (((*mp)->m_flags & M_VLANTAG) != 0)
		txd6 = TXD6_INS_VLAN | (*mp)->m_pkthdr.ether_vtag;
	i = first;
	last = first;
	for (s = 0; s < nsegs; s++) {
		struct mtketh_txd *d = &sc->txd[i];

		d->txd1 = htole32((uint32_t)segs[s].ds_addr);
		d->txd4 = htole32(TXD4_SWC | TXD4_QID(mac->id) |
		    TXD4_FPORT(mac->id + 1));
		/* Checksums, TSO and the VLAN tag apply to the whole frame. */
		d->txd5 = htole32(s == 0 ? txd5 : 0);
		d->txd6 = htole32(s == 0 ? txd6 : 0);
		d->txd7 = 0;
		d->txd8 = 0;
		/* QDMA sets the owner bit again once it is done. */
		d->txd3 = htole32(TXD3_PLEN0(segs[s].ds_len) |
		    (s == nsegs - 1 ? TXD3_LS0 : 0));
		last = i;
		i = (i + 1) % MTKETH_TX_RING;
	}
	/* The mbuf and its loaded map live with the last descriptor. */
	sc->txbuf[first].map = sc->txbuf[last].map;
	sc->txbuf[last].map = map;
	sc->txbuf[last].m = *mp;
	sc->tx_next = i;
	sc->tx_free -= nsegs;
	return (0);
}

static void
mtketh_start_locked(struct mtketh_mac *mac)
{
	struct mtketh_softc *sc = mac->sc;
	if_t ifp = mac->ifp;
	struct mbuf *m;
	int queued;

	MTKETH_ASSERT_LOCKED(sc);
	if ((if_getdrvflags(ifp) & (IFF_DRV_RUNNING | IFF_DRV_OACTIVE)) !=
	    IFF_DRV_RUNNING || !mac->link)
		return;
	if (sc->tx_free < MTKETH_TX_RING / 4)
		mtketh_tx_reclaim(sc);
	queued = 0;
	while (!if_sendq_empty(ifp)) {
		m = if_dequeue(ifp);
		if (m == NULL)
			break;
		if (mtketh_encap(mac, &m) != 0) {
			if (m != NULL) {
				if_sendq_prepend(ifp, m);
				if_setdrvflagbits(ifp, IFF_DRV_OACTIVE, 0);
				mac->oactive = true;
			} else
				if_inc_counter(ifp, IFCOUNTER_OERRORS, 1);
			break;
		}
		if_inc_counter(ifp, IFCOUNTER_OPACKETS, 1);
		ETHER_BPF_MTAP(ifp, m);
		queued++;
	}
	if (queued > 0) {
		/* Hand the new descriptors to QDMA. */
		bus_dmamap_sync(sc->txd_tag, sc->txd_map, BUS_DMASYNC_PREWRITE);
		WR4(sc, QDMA(sc, QTX_CTX_PTR), sc->txd_pa +
		    sc->tx_next * sizeof(struct mtketh_txd));
	}
}

static void
mtketh_start(if_t ifp)
{
	struct mtketh_mac *mac = if_getsoftc(ifp);

	MTKETH_LOCK(mac->sc);
	mtketh_start_locked(mac);
	MTKETH_UNLOCK(mac->sc);
}

/*
 * Release the descriptors QDMA is done with: from the TX done interrupt,
 * and from the transmit path when the ring runs low.  The QDMA delay
 * settings do not moderate this interrupt (measured), and taking it only
 * while the ring is full costs more CPU than it saves.
 */
static int
mtketh_tx_reclaim(struct mtketh_softc *sc)
{
	struct mtketh_buf *b;
	uint32_t dma;
	int cpu, freed, next;

	MTKETH_ASSERT_LOCKED(sc);
	bus_dmamap_sync(sc->txd_tag, sc->txd_map, BUS_DMASYNC_POSTREAD);
	dma = (RD4(sc, QDMA(sc, QTX_DRX_PTR)) - sc->txd_pa) /
	    sizeof(struct mtketh_txd);
	if (dma >= MTKETH_TX_RING)
		return (0);
	cpu = sc->tx_last;
	freed = 0;
	while (cpu != (int)dma) {
		next = (cpu + 1) % MTKETH_TX_RING;
		if ((le32toh(sc->txd[next].txd3) & TXD3_OWNER_CPU) == 0)
			break;
		b = &sc->txbuf[next];
		if (b->m != NULL) {
			bus_dmamap_sync(sc->txbuf_tag, b->map,
			    BUS_DMASYNC_POSTWRITE);
			bus_dmamap_unload(sc->txbuf_tag, b->map);
			m_freem(b->m);
			b->m = NULL;
		}
		sc->tx_free++;
		freed++;
		cpu = next;
	}
	if (freed == 0)
		return (0);
	sc->tx_last = cpu;
	WR4(sc, QDMA(sc, QTX_CRX_PTR), sc->txd_pa +
	    cpu * sizeof(struct mtketh_txd));
	return (freed);
}

static void
mtketh_txeof(struct mtketh_softc *sc)
{
	struct mtketh_mac *mac;
	int i;

	MTKETH_ASSERT_LOCKED(sc);
	if (mtketh_tx_reclaim(sc) == 0)
		return;
	for (i = 0; i < MTKETH_NMACS; i++) {
		mac = sc->mac[i];
		if (mac == NULL || !mac->running)
			continue;
		if (mac->oactive) {
			mac->oactive = false;
			if_setdrvflagbits(mac->ifp, 0, IFF_DRV_OACTIVE);
		}
		mtketh_start_locked(mac);
	}
}

static void
mtketh_intr_tx(void *arg)
{
	struct mtketh_softc *sc = arg;
	uint32_t status;

	MTKETH_LOCK(sc);
	status = RD4(sc, QDMA(sc, QDMA_INT_STATUS));
	WR4(sc, QDMA(sc, QDMA_INT_STATUS), status & INT_TX_DONE_DLY);
	if ((status & INT_TX_DONE_DLY) != 0)
		mtketh_txeof(sc);
	MTKETH_UNLOCK(sc);
}

/* ---------------------------------------------------------- Receive */

/*
 * Take up to MTKETH_RX_BUDGET frames off the ring.  The frames are handed
 * back per GMAC so that if_input() runs without the driver lock.
 */
static int
mtketh_rxeof(struct mtketh_softc *sc, struct mbuf **heads)
{
	struct mbuf *tails[MTKETH_NMACS];
	struct mtketh_mac *mac;
	struct mbuf *m;
	uint32_t rxd2, rxd3, rxd4;
	int done, i, len, port;

	MTKETH_ASSERT_LOCKED(sc);
	for (i = 0; i < MTKETH_NMACS; i++)
		heads[i] = tails[i] = NULL;
	done = 0;
	bus_dmamap_sync(sc->rxd_tag, sc->rxd_map, BUS_DMASYNC_POSTREAD);
	while (done < MTKETH_RX_BUDGET) {
		i = (sc->rx_idx + 1) % MTKETH_RX_RING;
		rxd2 = le32toh(sc->rxd[i].rxd2);
		if ((rxd2 & RXD2_DONE) == 0)
			break;
		rmb();
		rxd3 = le32toh(sc->rxd[i].rxd3);
		rxd4 = le32toh(sc->rxd[i].rxd4);
		len = RXD2_GET_PLEN0(rxd2);
		port = RXD4_SPORT(rxd4);
		mac = (port >= 1 && port <= MTKETH_NMACS) ?
		    sc->mac[port - 1] : NULL;
		if (mac == NULL || !mac->running ||
		    (rxd4 & RXD4_SPECIAL_TAG) != 0) {
			sc->rx_badport++;
		} else if (len < ETHER_HDR_LEN || len > MTKETH_RX_BUF ||
		    (rxd2 & RXD2_LS0) == 0) {
			sc->rx_badlen++;
			if_inc_counter(mac->ifp, IFCOUNTER_IERRORS, 1);
		} else {
			m = sc->rxbuf[i].m;
			if (mtketh_newbuf(sc, i) != 0) {
				sc->rx_nombuf++;
				if_inc_counter(mac->ifp, IFCOUNTER_IQDROPS, 1);
			} else {
				m->m_pkthdr.rcvif = mac->ifp;
				m->m_pkthdr.len = m->m_len = len;
				/* The GDM checked the TCP/UDP checksum. */
				if ((rxd4 & RXD4_L4_VALID) != 0 &&
				    (if_getcapenable(mac->ifp) &
				    IFCAP_RXCSUM) != 0) {
					m->m_pkthdr.csum_flags =
					    CSUM_DATA_VALID | CSUM_PSEUDO_HDR;
					m->m_pkthdr.csum_data = 0xffff;
				}
				if ((rxd2 & RXD2_VTAG) != 0) {
					m->m_pkthdr.ether_vtag = RXD3_TCI(rxd3);
					m->m_flags |= M_VLANTAG;
				}
				if_inc_counter(mac->ifp, IFCOUNTER_IPACKETS, 1);
				if (tails[mac->id] == NULL)
					heads[mac->id] = m;
				else
					tails[mac->id]->m_nextpkt = m;
				tails[mac->id] = m;
			}
		}
		mtketh_rx_rearm(sc, i);
		sc->rx_idx = i;
		done++;
	}
	if (done > 0) {
		bus_dmamap_sync(sc->rxd_tag, sc->rxd_map, BUS_DMASYNC_PREWRITE);
		WR4(sc, PDMA(sc, PDMA_RX_CRX_IDX), sc->rx_idx);
	}
	return (done);
}

static void
mtketh_intr_rx(void *arg)
{
	struct mtketh_softc *sc = arg;
	struct mbuf *heads[MTKETH_NMACS];
	int done, i;

	/* Loop until the ring is empty: the status bit does not re-arm. */
	do {
		MTKETH_LOCK(sc);
		WR4(sc, PDMA(sc, PDMA_INT_STATUS), INT_RX_DONE_DLY);
		done = mtketh_rxeof(sc, heads);
		MTKETH_UNLOCK(sc);
		for (i = 0; i < MTKETH_NMACS; i++) {
			if (heads[i] != NULL)
				if_input(sc->mac[i]->ifp, heads[i]);
		}
	} while (done == MTKETH_RX_BUDGET);
}

/* ------------------------------------------------- PCS, MAC, links */

/*
 * Configure an SGMII PCS for 2500base-x without in-band negotiation.  The
 * PHYA is powered down while the PCS is reset and reconfigured, then the
 * whole power register is cleared: clearing only the power-down bit can
 * leave the link up but passing no traffic.
 */
static void
mtketh_pcs_config(struct mtketh_mac *mac)
{
	struct syscon *pcs = mac->pcs;

	SYSCON_MODIFY_4(pcs, PCS_QPHY_PWR_STATE, 0, PCS_PHYA_PWD);
	SYSCON_MODIFY_4(pcs, PCS_RESERVED_0, 0, PCS_SW_RESET);
	SYSCON_MODIFY_4(pcs, PCS_ANA_RGC3, RGC3_SPEED_MASK, RGC3_SPEED_3125M);
	SYSCON_WRITE_4(pcs, PCS_LINK_TIMER, 10000000 / 16);	/* 10 ms */
	SYSCON_MODIFY_4(pcs, PCS_SGMII_MODE, SGMII_IF_MODE_SGMII |
	    SGMII_SPEED_DUPLEX_AN | SGMII_REMOTE_FAULT_DIS, 0);
	SYSCON_MODIFY_4(pcs, PCS_CONTROL_1, PCS_BMCR_ANENABLE, 0);
	DELAY(100);
	SYSCON_WRITE_4(pcs, PCS_QPHY_PWR_STATE, 0);
	/* Not documented to clear by itself. */
	SYSCON_MODIFY_4(pcs, PCS_RESERVED_0, PCS_SW_RESET, 0);
}

static uint32_t
mtketh_mcr(struct mtketh_mac *mac, bool up)
{
	uint32_t mcr;

	mcr = MCR_MAX_RX_2048 | MCR_IPG_CFG | MCR_FORCE_MODE |
	    MCR_RX_FIFO_CLR_DIS | MCR_BACKOFF_EN | MCR_BACKPR_EN |
	    MCR_SPEED_1000 | MCR_FORCE_DPX;
	if (mac->pause)
		mcr |= MCR_FORCE_TX_FC | MCR_FORCE_RX_FC;
	if (up)
		mcr |= MCR_TX_EN | MCR_RX_EN | MCR_FORCE_LINK;
	return (mcr);
}

static void
mtketh_mac_config(struct mtketh_mac *mac)
{
	struct mtketh_softc *sc = mac->sc;
	int id = mac->id;

	/* Detach the GMAC from its SGMII path while the PCS changes. */
	SYSCON_MODIFY_4(sc->ethsys, ETHSYS_SYSCFG0, SYSCFG0_SGMII_SEL(id) |
	    SYSCFG0_GE_MODE_MASK(id), 0);
	mtketh_pcs_config(mac);
	SYSCON_MODIFY_4(sc->ethsys, ETHSYS_SYSCFG0, 0, SYSCFG0_SGMII_SEL(id));
	WR4(sc, MAC_MCR(id), mtketh_mcr(mac, false));
	WR4(sc, GDM_MAC_MSB(id), mac->eaddr[0] << 8 | mac->eaddr[1]);
	WR4(sc, GDM_MAC_LSB(id), mac->eaddr[2] << 24 | mac->eaddr[3] << 16 |
	    mac->eaddr[4] << 8 | mac->eaddr[5]);
}

static void
mtketh_gdm_forward(struct mtketh_softc *sc, int id, bool on)
{
	struct mtketh_mac *mac = sc->mac[id];
	uint32_t csum;

	/*
	 * With the checks on, the GDM marks good TCP/UDP checksums in rxd4
	 * and drops frames with a bad IP, TCP or UDP checksum (MIB_RX_CSUM).
	 * Without them the stack sees and verifies every frame.
	 */
	csum = 0;
	if (mac != NULL && (if_getcapenable(mac->ifp) & IFCAP_RXCSUM) != 0)
		csum = GDM_ICS_EN | GDM_TCS_EN | GDM_UCS_EN;
	MD4(sc, GDM_FWD_CFG(id), GDM_DST_MASK | GDM_ICS_EN | GDM_TCS_EN |
	    GDM_UCS_EN, csum | GDM_STRP_CRC |
	    (on ? GDM_DST_PDMA : GDM_DST_DROP));
}

/*
 * Receive VLAN stripping is one switch for both GMACs; it is on while
 * either interface has VLAN_HWTAGGING enabled.  The stack takes stripped
 * tags (M_VLANTAG) on any interface.
 */
static void
mtketh_vlan_strip(struct mtketh_softc *sc)
{
	uint32_t val;
	int i;

	val = 0;
	for (i = 0; i < MTKETH_NMACS; i++) {
		if (sc->mac[i] != NULL && (if_getcapenable(sc->mac[i]->ifp) &
		    IFCAP_VLAN_HWTAGGING) != 0)
			val = CDMP_EG_VLAN_STRIP;
	}
	WR4(sc, CDMP_EG_CTRL, val);
}

static void
mtketh_mib_update(struct mtketh_mac *mac)
{
	struct mtketh_softc *sc = mac->sc;
	struct mtketh_mib *mib = &mac->mib;
	bus_size_t base = sc->conf->mib + mac->id * GDM_MIB_SIZE;

	MTKETH_ASSERT_LOCKED(sc);
	mib->rx_bytes += RD4(sc, base + MIB_RX_BYTES);
	mib->rx_bytes += (uint64_t)RD4(sc, base + MIB_RX_BYTES + 4) << 32;
	mib->rx_frames += RD4(sc, base + MIB_RX_FRAMES);
	mib->rx_overflow += RD4(sc, base + MIB_RX_OVERFLOW);
	mib->rx_fcs_errors += RD4(sc, base + MIB_RX_FCS);
	mib->rx_short += RD4(sc, base + MIB_RX_SHORT);
	mib->rx_long += RD4(sc, base + MIB_RX_LONG);
	mib->rx_csum_errors += RD4(sc, base + MIB_RX_CSUM);
	mib->rx_pause += RD4(sc, base + MIB_RX_PAUSE);
	mib->tx_skip += RD4(sc, base + MIB_TX_SKIP);
	mib->tx_collisions += RD4(sc, base + MIB_TX_COLL);
	mib->tx_bytes += RD4(sc, base + MIB_TX_BYTES);
	mib->tx_bytes += (uint64_t)RD4(sc, base + MIB_TX_BYTES + 4) << 32;
	mib->tx_frames += RD4(sc, base + MIB_TX_FRAMES);
}

static void
mtketh_update_link(struct mtketh_mac *mac)
{
	struct mtketh_softc *sc = mac->sc;
	bool link;

	MTKETH_ASSERT_LOCKED(sc);
	link = mac->running &&
	    (SYSCON_READ_4(mac->pcs, PCS_CONTROL_1) & PCS_BMSR_LINK) != 0 &&
	    (RD4(sc, MAC_MSR(mac->id)) & MSR_LINK) != 0;
	if (link == mac->link)
		return;
	mac->link = link;
	if_link_state_change(mac->ifp, link ? LINK_STATE_UP : LINK_STATE_DOWN);
	if (link)
		mtketh_start_locked(mac);
}

static void
mtketh_tick(void *arg)
{
	struct mtketh_softc *sc = arg;
	int i;

	MTKETH_ASSERT_LOCKED(sc);
	mtketh_txeof(sc);
	for (i = 0; i < MTKETH_NMACS; i++) {
		if (sc->mac[i] != NULL) {
			mtketh_mib_update(sc->mac[i]);
			mtketh_update_link(sc->mac[i]);
		}
	}
	callout_reset(&sc->tick, hz, mtketh_tick, sc);
}

/* ------------------------------------------------------------ ifnet */

static void
mtketh_init_locked(struct mtketh_mac *mac)
{
	struct mtketh_softc *sc = mac->sc;

	MTKETH_ASSERT_LOCKED(sc);
	if (mac->running)
		return;
	WR4(sc, MAC_MCR(mac->id), mtketh_mcr(mac, true));
	mtketh_gdm_forward(sc, mac->id, true);
	mac->running = true;
	if (sc->nrunning++ == 0)
		callout_reset(&sc->tick, hz, mtketh_tick, sc);
	if_setdrvflagbits(mac->ifp, IFF_DRV_RUNNING, IFF_DRV_OACTIVE);
	DELAY(1000);	/* forced links come up at once */
	mtketh_update_link(mac);
}

static void
mtketh_init(void *arg)
{
	struct mtketh_mac *mac = arg;

	MTKETH_LOCK(mac->sc);
	mtketh_init_locked(mac);
	MTKETH_UNLOCK(mac->sc);
}

static void
mtketh_stop_locked(struct mtketh_mac *mac)
{
	struct mtketh_softc *sc = mac->sc;

	MTKETH_ASSERT_LOCKED(sc);
	if (!mac->running)
		return;
	mtketh_gdm_forward(sc, mac->id, false);
	WR4(sc, MAC_MCR(mac->id), mtketh_mcr(mac, false));
	mtketh_mib_update(mac);		/* the tick may stop below */
	mac->running = false;
	if (mac->link) {
		mac->link = false;
		if_link_state_change(mac->ifp, LINK_STATE_DOWN);
	}
	if (--sc->nrunning == 0)
		callout_stop(&sc->tick);
	if_setdrvflagbits(mac->ifp, 0, IFF_DRV_RUNNING | IFF_DRV_OACTIVE);
}

static int
mtketh_media_change(if_t ifp)
{
	/* Fixed links. */
	return (0);
}

static void
mtketh_media_status(if_t ifp, struct ifmediareq *ifmr)
{
	struct mtketh_mac *mac = if_getsoftc(ifp);

	MTKETH_LOCK(mac->sc);
	ifmr->ifm_status = IFM_AVALID | (mac->link ? IFM_ACTIVE : 0);
	ifmr->ifm_active = mac->media.ifm_cur->ifm_media;
	MTKETH_UNLOCK(mac->sc);
}

static uint64_t
mtketh_get_counter(if_t ifp, ift_counter cnt)
{
	struct mtketh_mac *mac = if_getsoftc(ifp);
	struct mtketh_mib *mib = &mac->mib;
	uint64_t val;

	/* Add the frames the GDM handled without the host seeing them. */
	MTKETH_LOCK(mac->sc);
	switch (cnt) {
	case IFCOUNTER_IERRORS:
		val = mib->rx_fcs_errors + mib->rx_short + mib->rx_long +
		    mib->rx_csum_errors;
		break;
	case IFCOUNTER_IQDROPS:
		val = mib->rx_overflow;
		break;
	case IFCOUNTER_OERRORS:
		val = mib->tx_skip;
		break;
	case IFCOUNTER_COLLISIONS:
		val = mib->tx_collisions;
		break;
	default:
		val = 0;
		break;
	}
	MTKETH_UNLOCK(mac->sc);
	return (val + if_get_counter_default(ifp, cnt));
}

static int
mtketh_ioctl(if_t ifp, u_long cmd, caddr_t data)
{
	struct mtketh_mac *mac = if_getsoftc(ifp);
	struct mtketh_softc *sc = mac->sc;
	struct ifreq *ifr = (struct ifreq *)data;
	int error = 0, mask;

	switch (cmd) {
	case SIOCSIFFLAGS:
		MTKETH_LOCK(sc);
		if ((if_getflags(ifp) & IFF_UP) != 0)
			mtketh_init_locked(mac);
		else
			mtketh_stop_locked(mac);
		MTKETH_UNLOCK(sc);
		break;
	case SIOCADDMULTI:
	case SIOCDELMULTI:
		/* The GDM forwards every frame to the host. */
		break;
	case SIOCSIFMEDIA:
	case SIOCGIFMEDIA:
	case SIOCGIFXMEDIA:
		error = ifmedia_ioctl(ifp, ifr, &mac->media, cmd);
		break;
	case SIOCSIFCAP:
		mask = (ifr->ifr_reqcap ^ if_getcapenable(ifp)) &
		    (IFCAP_TXCSUM | IFCAP_TXCSUM_IPV6 | IFCAP_RXCSUM |
		    IFCAP_RXCSUM_IPV6 | IFCAP_TSO4 | IFCAP_TSO6 |
		    IFCAP_VLAN_HWTAGGING | IFCAP_VLAN_HWCSUM |
		    IFCAP_VLAN_HWTSO);
		/* One GDM setting checks both IPv4 and IPv6. */
		if ((mask & (IFCAP_RXCSUM | IFCAP_RXCSUM_IPV6)) != 0)
			mask |= IFCAP_RXCSUM | IFCAP_RXCSUM_IPV6;
		if_togglecapenable(ifp, mask);
		/* TSO relies on the checksum insertion. */
		if ((if_getcapenable(ifp) & IFCAP_TXCSUM) == 0)
			if_setcapenablebit(ifp, 0, IFCAP_TSO4);
		if ((if_getcapenable(ifp) & IFCAP_TXCSUM_IPV6) == 0)
			if_setcapenablebit(ifp, 0, IFCAP_TSO6);
		/*
		 * vlan(4) uses VLAN_HWTSO even without VLAN_HWTAGGING, which
		 * would hand us TSO frames with the tag in the data.
		 */
		if ((if_getcapenable(ifp) & IFCAP_VLAN_HWTAGGING) == 0)
			if_setcapenablebit(ifp, 0, IFCAP_VLAN_HWTSO);
		if_sethwassistbits(ifp, 0, MTKETH_CSUM_FEATURES | CSUM_TSO);
		if ((if_getcapenable(ifp) & IFCAP_TXCSUM) != 0)
			if_sethwassistbits(ifp,
			    CSUM_IP | CSUM_TCP | CSUM_UDP, 0);
		if ((if_getcapenable(ifp) & IFCAP_TXCSUM_IPV6) != 0)
			if_sethwassistbits(ifp,
			    CSUM_TCP_IPV6 | CSUM_UDP_IPV6, 0);
		if ((if_getcapenable(ifp) & IFCAP_TSO4) != 0)
			if_sethwassistbits(ifp, CSUM_IP_TSO, 0);
		if ((if_getcapenable(ifp) & IFCAP_TSO6) != 0)
			if_sethwassistbits(ifp, CSUM_IP6_TSO, 0);
		MTKETH_LOCK(sc);
		if ((mask & IFCAP_RXCSUM) != 0 && mac->running)
			mtketh_gdm_forward(sc, mac->id, true);
		if ((mask & IFCAP_VLAN_HWTAGGING) != 0)
			mtketh_vlan_strip(sc);
		MTKETH_UNLOCK(sc);
		VLAN_CAPABILITIES(ifp);
		break;
	default:
		error = ether_ioctl(ifp, cmd, data);
		break;
	}
	return (error);
}

/* ----------------------------------------------------------- Attach */

static int
mtketh_sgmiisys(struct mtketh_softc *sc, int id, struct syscon **pcs)
{
	pcell_t *cells;
	int n, rv;

	n = OF_getencprop_alloc_multi(ofw_bus_get_node(sc->dev),
	    "mediatek,sgmiisys", sizeof(*cells), (void **)&cells);
	if (n <= id) {
		OF_prop_free(cells);
		return (ENXIO);
	}
	rv = syscon_get_by_ofw_node(sc->dev, OF_node_from_xref(cells[id]),
	    pcs);
	OF_prop_free(cells);
	return (rv);
}

static int
mtketh_mac_attach(struct mtketh_softc *sc, phandle_t node, int id)
{
	struct mtketh_mac *mac;
	struct syscon *pcs;
	phandle_t fixed;
	uint32_t speed;
	if_t ifp;
	int media;

	fixed = ofw_bus_find_child(node, "fixed-link");
	speed = 0;
	if (fixed > 0)
		OF_getencprop(fixed, "speed", &speed, sizeof(speed));
	if (mii_fdt_get_contype(node) != MII_CONTYPE_2500BX ||
	    speed != 2500 || !OF_hasprop(fixed, "full-duplex")) {
		device_printf(sc->dev,
		    "GMAC%d: only 2500base-x fixed links are supported\n", id);
		return (ENXIO);
	}
	if (mtketh_sgmiisys(sc, id, &pcs) != 0) {
		device_printf(sc->dev, "GMAC%d: no SGMIISYS syscon\n", id);
		return (ENXIO);
	}

	mac = malloc(sizeof(*mac), M_DEVBUF, M_WAITOK | M_ZERO);
	mac->sc = sc;
	mac->id = id;
	mac->pcs = pcs;
	mac->pause = OF_hasprop(fixed, "pause");
	ifp = mac->ifp = if_alloc(IFT_ETHER);
	if_setsoftc(ifp, mac);
	if_initname(ifp, device_get_name(sc->dev), id);
	if_setflags(ifp, IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST);
	if_setioctlfn(ifp, mtketh_ioctl);
	if_setstartfn(ifp, mtketh_start);
	if_setinitfn(ifp, mtketh_init);
	if_setgetcounterfn(ifp, mtketh_get_counter);
	if_setsendqlen(ifp, MTKETH_TX_RING - 1);
	if_setsendqready(ifp);
	if_setcapabilities(ifp, IFCAP_VLAN_MTU | IFCAP_VLAN_HWTAGGING |
	    IFCAP_VLAN_HWCSUM | IFCAP_VLAN_HWTSO | IFCAP_TXCSUM |
	    IFCAP_TXCSUM_IPV6 | IFCAP_RXCSUM | IFCAP_RXCSUM_IPV6 |
	    IFCAP_TSO4 | IFCAP_TSO6);
	if_setcapenable(ifp, if_getcapabilities(ifp));
	if_sethwassist(ifp, MTKETH_CSUM_FEATURES | CSUM_TSO);
	if_sethwtsomax(ifp, IP_MAXPACKET);
	if_sethwtsomaxsegcount(ifp, MTKETH_TX_MAXSEGS);
	if_sethwtsomaxsegsize(ifp, 0xffff);	/* TXD3_PLEN0 */
	media = IFM_ETHER | IFM_FDX | IFM_2500_X;
	if (mac->pause)
		media |= IFM_ETH_RXPAUSE | IFM_ETH_TXPAUSE;
	ifmedia_init(&mac->media, 0, mtketh_media_change, mtketh_media_status);
	ifmedia_add(&mac->media, media, 0, NULL);
	ifmedia_set(&mac->media, media);
	fdt_ether_get_addr(node, ifp, mac->eaddr);
	sc->mac[id] = mac;
	return (0);
}

static int
mtketh_enable_clocks(struct mtketh_softc *sc, phandle_t node)
{
	const char *name;
	int error, i;

	error = clk_set_assigned(sc->dev, node);
	if (error != 0 && error != ENOENT) {
		device_printf(sc->dev, "cannot set assigned clocks\n");
		return (error);
	}
	sc->clks = malloc(sc->conf->nclks * sizeof(*sc->clks), M_DEVBUF,
	    M_WAITOK | M_ZERO);
	for (i = 0; i < sc->conf->nclks; i++) {
		name = sc->conf->clks[i];
		error = clk_get_by_ofw_name(sc->dev, node, name, &sc->clks[i]);
		if (error == 0) {
			error = clk_enable(sc->clks[i]);
			if (error != 0)
				clk_release(sc->clks[i]);
		}
		if (error != 0) {
			device_printf(sc->dev, "cannot enable clock %s\n",
			    name);
			return (error);
		}
		sc->nclks++;
	}
	return (0);
}

static void
mtketh_fe_reset(struct mtketh_softc *sc)
{
	const struct mtketh_conf *conf = sc->conf;

	if (conf->rst_idle != 0)
		SYSCON_WRITE_4(sc->ethsys, ETHSYS_FE_RST_CHK_IDLE_EN, 0);
	SYSCON_MODIFY_4(sc->ethsys, ETHSYS_RSTCTRL, 0, conf->rst);
	DELAY(1000);
	SYSCON_MODIFY_4(sc->ethsys, ETHSYS_RSTCTRL, conf->rst, 0);
	DELAY(10000);
	if (conf->rst_idle != 0)
		SYSCON_WRITE_4(sc->ethsys, ETHSYS_FE_RST_CHK_IDLE_EN,
		    conf->rst_idle);
}

static void
mtketh_sysctl_mib(struct mtketh_softc *sc, struct mtketh_mac *mac)
{
	struct sysctl_ctx_list *ctx = device_get_sysctl_ctx(sc->dev);
	struct sysctl_oid_list *list;
	struct sysctl_oid *node;
	struct mtketh_mib *mib = &mac->mib;
	char name[8];

	snprintf(name, sizeof(name), "mac%d", mac->id);
	node = SYSCTL_ADD_NODE(ctx,
	    SYSCTL_CHILDREN(device_get_sysctl_tree(sc->dev)), OID_AUTO, name,
	    CTLFLAG_RD | CTLFLAG_MPSAFE, NULL,
	    "GMAC counters, updated once a second");
	list = SYSCTL_CHILDREN(node);
#define	MTKETH_MIB(field, desc)						\
	SYSCTL_ADD_U64(ctx, list, OID_AUTO, #field, CTLFLAG_RD,		\
	    &mib->field, 0, desc)
	MTKETH_MIB(rx_bytes, "Bytes received");
	MTKETH_MIB(rx_frames, "Frames received");
	MTKETH_MIB(rx_overflow, "Receive overflows");
	MTKETH_MIB(rx_fcs_errors, "Receive FCS errors");
	MTKETH_MIB(rx_short, "Receive frames too short");
	MTKETH_MIB(rx_long, "Receive frames too long");
	MTKETH_MIB(rx_csum_errors, "Receive frames dropped, bad checksum");
	MTKETH_MIB(rx_pause, "Pause frames received");
	MTKETH_MIB(tx_skip, "Transmit frames skipped");
	MTKETH_MIB(tx_collisions, "Transmit collisions");
	MTKETH_MIB(tx_bytes, "Bytes transmitted");
	MTKETH_MIB(tx_frames, "Frames transmitted");
#undef MTKETH_MIB
}

static void
mtketh_sysctl(struct mtketh_softc *sc)
{
	struct sysctl_ctx_list *ctx = device_get_sysctl_ctx(sc->dev);
	struct sysctl_oid_list *list =
	    SYSCTL_CHILDREN(device_get_sysctl_tree(sc->dev));
	int i;

	for (i = 0; i < MTKETH_NMACS; i++) {
		if (sc->mac[i] != NULL)
			mtketh_sysctl_mib(sc, sc->mac[i]);
	}
	SYSCTL_ADD_U64(ctx, list, OID_AUTO, "rx_nombuf", CTLFLAG_RD,
	    &sc->rx_nombuf, 0, "Receive frames dropped for lack of mbufs");
	SYSCTL_ADD_U64(ctx, list, OID_AUTO, "rx_badport", CTLFLAG_RD,
	    &sc->rx_badport, 0, "Receive frames from an unknown port");
	SYSCTL_ADD_U64(ctx, list, OID_AUTO, "rx_badlen", CTLFLAG_RD,
	    &sc->rx_badlen, 0, "Receive frames with a bad length");
	SYSCTL_ADD_U64(ctx, list, OID_AUTO, "tx_defrag", CTLFLAG_RD,
	    &sc->tx_defrag, 0, "Transmit chains collapsed");
	SYSCTL_ADD_U64(ctx, list, OID_AUTO, "tx_minseg", CTLFLAG_RD,
	    &sc->tx_minseg, 0, "Transmit chains copied, short segments");
}

/*
 * MT7986, NETSYS v2: the legacy PDMA receive layout, and the PSE and CDM
 * thresholds as MediaTek sets them.
 */
static void
mt7986_eth_init(struct mtketh_softc *sc)
{
	static const uint32_t iq[8] = { 0x001a000e, 0x01ff001a, 0x000e01ff,
	    0x000e000e, 0x000e000e, 0x000e000e, 0x000e000e, 0x000e000e };
	static const uint32_t oq[8] = { 0x000f000a, 0x001a000f, 0x000f001a,
	    0x01ff000f, 0x000f000f, 0x0006000f, 0x00060006, 0x00060006 };
	int i;

	MD4(sc, FE_GLO_MISC, FE_GLO_MISC_PDMA_V2, 0);
	WR4(sc, PSE_DROP_CFG, 0x300);
	WR4(sc, PSE_PPE0_DROP, 0x300);
	WR4(sc, PSE_FQFC_CFG2, 0x01fa01f4);
	for (i = 0; i < 8; i++) {
		WR4(sc, PSE_IQ_REV(i + 1), iq[i]);
		WR4(sc, PSE_OQ_TH(i + 1), oq[i]);
	}
	WR4(sc, GDM2_THRES, 4);
	WR4(sc, CDMW0_THRES, 4);
	WR4(sc, CDMW1_THRES, 4);
	WR4(sc, CDME0_THRES, 4);
	WR4(sc, CDME1_THRES, 4);
	WR4(sc, CDMM_THRES, 4);
}

/*
 * The NETSYS bus clocks come first: if the frame engine's gate opens while
 * they are off, the next register access hangs the CPU.  The clocks of the
 * Wi-Fi offload CPUs are not used.
 */
static const char * const mt7986_eth_clks[] = {
	"netsys0", "netsys1", "fe", "gp2", "gp1",
	"sgmii_tx250m", "sgmii_rx250m", "sgmii_cdr_ref", "sgmii_cdr_fb",
	"sgmii2_tx250m", "sgmii2_rx250m", "sgmii2_cdr_ref", "sgmii2_cdr_fb"
};

static const struct mtketh_conf mt7986_eth_conf = {
	.pdma = 0x4000,
	.qdma = 0x4400,
	.mib = 0x1c00,
	.rst = RSTCTRL_FE | RSTCTRL_ETH | RSTCTRL_PPE0_V2 | RSTCTRL_PPE1,
	.rst_idle = 0x3ffffff,
	.clks = mt7986_eth_clks,
	.nclks = nitems(mt7986_eth_clks),
	.init = mt7986_eth_init,
};

static struct ofw_compat_data compat_data[] = {
	{ "mediatek,mt7986-eth",	(uintptr_t)&mt7986_eth_conf },
	{ NULL,				0 }
};

static int
mtketh_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);
	device_set_desc(dev, "MediaTek Ethernet");
	return (BUS_PROBE_DEFAULT);
}

static int
mtketh_detach(device_t dev)
{
	struct mtketh_softc *sc = device_get_softc(dev);
	struct mtketh_mac *mac;
	int error, i;

	error = bus_generic_detach(dev);
	if (error != 0)
		return (error);
	for (i = 0; i < 2; i++) {
		if (sc->irq_cookie[i] != NULL)
			bus_teardown_intr(dev, sc->irq_res[i],
			    sc->irq_cookie[i]);
	}
	MTKETH_LOCK(sc);
	for (i = 0; i < MTKETH_NMACS; i++) {
		if (sc->mac[i] != NULL)
			mtketh_stop_locked(sc->mac[i]);
	}
	mtketh_dma_stop(sc);
	MTKETH_UNLOCK(sc);
	callout_drain(&sc->tick);
	for (i = 0; i < MTKETH_NMACS; i++) {
		if ((mac = sc->mac[i]) == NULL)
			continue;
		if (mac->attached)
			ether_ifdetach(mac->ifp);
		if_free(mac->ifp);
		ifmedia_removeall(&mac->media);
		free(mac, M_DEVBUF);
		sc->mac[i] = NULL;
	}
	mtketh_dma_release(sc);
	for (i = sc->nclks; i > 0; i--) {
		clk_disable(sc->clks[i - 1]);
		clk_release(sc->clks[i - 1]);
	}
	free(sc->clks, M_DEVBUF);
	for (i = 0; i < 2; i++) {
		if (sc->irq_res[i] != NULL)
			bus_release_resource(dev, sc->irq_res[i]);
	}
	if (sc->res != NULL)
		bus_release_resource(dev, sc->res);
	mtx_destroy(&sc->mdio_mtx);
	mtx_destroy(&sc->mtx);
	return (0);
}

static int
mtketh_attach(device_t dev)
{
	static const char *irq_names[2] = { "fe1", "fe2" };
	static driver_intr_t *irq_handlers[2] = { mtketh_intr_tx,
	    mtketh_intr_rx };
	struct mtketh_softc *sc = device_get_softc(dev);
	struct mtketh_mac *mac;
	phandle_t node, child, mdio;
	pcell_t id;
	int error, i, rid;

	sc->dev = dev;
	sc->conf = (const struct mtketh_conf *)
	    ofw_bus_search_compatible(dev, compat_data)->ocd_data;
	node = ofw_bus_get_node(dev);
	mtx_init(&sc->mtx, device_get_nameunit(dev), NULL, MTX_DEF);
	mtx_init(&sc->mdio_mtx, "mtketh mdio", NULL, MTX_DEF);
	callout_init_mtx(&sc->tick, &sc->mtx, 0);

	rid = 0;
	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->res == NULL) {
		device_printf(dev, "cannot allocate registers\n");
		error = ENXIO;
		goto fail;
	}
	for (i = 0; i < 2; i++) {
		if (ofw_bus_find_string_index(node, "interrupt-names",
		    irq_names[i], &rid) == 0)
			sc->irq_res[i] = bus_alloc_resource_any(dev,
			    SYS_RES_IRQ, &rid, RF_ACTIVE);
		if (sc->irq_res[i] == NULL) {
			device_printf(dev, "cannot allocate %s interrupt\n",
			    irq_names[i]);
			error = ENXIO;
			goto fail;
		}
	}
	if (syscon_get_by_ofw_property(dev, node, "mediatek,ethsys",
	    &sc->ethsys) != 0) {
		device_printf(dev, "no ETHSYS syscon\n");
		error = ENXIO;
		goto fail;
	}
	if ((error = mtketh_enable_clocks(sc, node)) != 0)
		goto fail;

	/* Start from a known state, whatever the boot loader left running. */
	mtketh_fe_reset(sc);
	sc->conf->init(sc);
	mdio = ofw_bus_find_child(node, "mdio-bus");
	if (mdio > 0)
		mtketh_mdio_init(sc, mdio);
	/* As MediaTek sets it up; frames without the special tag pass. */
	MD4(sc, CDMQ_IG_CTRL, 0, CDMQ_STAG_EN);
	for (i = 0; i < MTKETH_NMACS; i++) {
		mtketh_gdm_forward(sc, i, false);
		WR4(sc, MAC_MCR(i), MCR_FORCE_MODE);	/* link forced down */
	}

	/* TX done on fe1 and RX done on fe2, moderated, masked for now. */
	WR4(sc, FE_INT_ENABLE, 0);
	WR4(sc, QDMA(sc, QDMA_INT_MASK), 0);
	WR4(sc, PDMA(sc, PDMA_INT_MASK), 0);
	WR4(sc, PDMA(sc, PDMA_DELAY_INT), MTKETH_DELAY_INT);
	WR4(sc, QDMA(sc, QDMA_DELAY_INT), MTKETH_DELAY_INT);
	WR4(sc, PDMA(sc, PDMA_INT_GRP(0)), INT_TX_DONE_DLY);
	WR4(sc, PDMA(sc, PDMA_INT_GRP(1)), INT_RX_DONE_DLY);
	WR4(sc, QDMA(sc, QDMA_INT_GRP(0)), INT_TX_DONE_DLY);
	WR4(sc, QDMA(sc, QDMA_INT_GRP(1)), INT_RX_DONE_DLY);
	/* MediaTek's value, not documented; fe1 and fe2 never fire without. */
	WR4(sc, FE_INT_GRP, FE_INT_GRP_DEFAULT);

	if ((error = mtketh_dma_init(sc)) != 0) {
		device_printf(dev, "cannot allocate DMA memory: %d\n", error);
		goto fail;
	}

	for (child = OF_child(node); child != 0; child = OF_peer(child)) {
		if (!ofw_bus_node_is_compatible(child, "mediatek,eth-mac") ||
		    !ofw_bus_node_status_okay(child))
			continue;
		if (OF_getencprop(child, "reg", &id, sizeof(id)) !=
		    sizeof(id) || id >= MTKETH_NMACS || sc->mac[id] != NULL)
			continue;
		if (mtketh_mac_attach(sc, child, id) == 0)
			mtketh_mac_config(sc->mac[id]);
	}
	if (sc->mac[0] == NULL && sc->mac[1] == NULL) {
		device_printf(dev, "no usable GMAC\n");
		error = ENXIO;
		goto fail;
	}
	mtketh_vlan_strip(sc);
	MD4(sc, FE_RST_GL, 0, FE_RST_GL_PSE);
	MD4(sc, FE_RST_GL, FE_RST_GL_PSE, 0);
	mtketh_dma_start(sc);
	mtketh_sysctl(sc);

	for (i = 0; i < 2; i++) {
		error = bus_setup_intr(dev, sc->irq_res[i],
		    INTR_TYPE_NET | INTR_MPSAFE, NULL, irq_handlers[i], sc,
		    &sc->irq_cookie[i]);
		if (error != 0) {
			device_printf(dev, "cannot set up %s interrupt\n",
			    irq_names[i]);
			goto fail;
		}
	}
	WR4(sc, QDMA(sc, QDMA_INT_MASK), INT_TX_DONE_DLY);
	WR4(sc, PDMA(sc, PDMA_INT_MASK), INT_RX_DONE_DLY);

	for (i = 0; i < MTKETH_NMACS; i++) {
		if ((mac = sc->mac[i]) == NULL)
			continue;
		ether_ifattach(mac->ifp, mac->eaddr);
		mac->attached = true;
		if (bootverbose)
			device_printf(dev, "GMAC%d: 2500base-x fixed link%s\n",
			    i, mac->pause ? ", pause" : "");
	}
	if (mdio > 0 && ofw_bus_node_status_okay(mdio))
		mtketh_mdio_add(sc, mdio);
	return (0);
fail:
	mtketh_detach(dev);
	return (error);
}

/* Leave no DMA running into memory the next boot stage will reuse. */
static int
mtketh_shutdown(device_t dev)
{
	struct mtketh_softc *sc = device_get_softc(dev);
	int i;

	MTKETH_LOCK(sc);
	for (i = 0; i < MTKETH_NMACS; i++) {
		if (sc->mac[i] != NULL)
			mtketh_stop_locked(sc->mac[i]);
	}
	mtketh_dma_stop(sc);
	MTKETH_UNLOCK(sc);
	return (0);
}

static device_method_t mtketh_methods[] = {
	DEVMETHOD(device_probe,		mtketh_probe),
	DEVMETHOD(device_attach,	mtketh_attach),
	DEVMETHOD(device_detach,	mtketh_detach),
	DEVMETHOD(device_shutdown,	mtketh_shutdown),

	DEVMETHOD(bus_child_deleted,	mtketh_child_deleted),

	DEVMETHOD(mdio_readreg,		mtketh_mdio_readreg),
	DEVMETHOD(mdio_writereg,	mtketh_mdio_writereg),

	DEVMETHOD(ofw_bus_get_devinfo,	mtketh_get_devinfo),
	DEVMETHOD(ofw_bus_get_compat,	ofw_bus_gen_get_compat),
	DEVMETHOD(ofw_bus_get_model,	ofw_bus_gen_get_model),
	DEVMETHOD(ofw_bus_get_name,	ofw_bus_gen_get_name),
	DEVMETHOD(ofw_bus_get_node,	ofw_bus_gen_get_node),
	DEVMETHOD(ofw_bus_get_type,	ofw_bus_gen_get_type),
	DEVMETHOD_END
};

static DEFINE_CLASS_0(mtketh, mtketh_driver, mtketh_methods,
    sizeof(struct mtketh_softc));

DRIVER_MODULE(mtketh, simplebus, mtketh_driver, NULL, NULL);
MODULE_DEPEND(mtketh, ether, 1, 1, 1);
SIMPLEBUS_PNP_INFO(compat_data);

/*
 * The "mdio-bus" child: a bus for the devices on the MDIO lines, found by
 * their device tree nodes.
 */
static int
mtketh_mdio_probe(device_t dev)
{
	device_set_desc(dev, "MediaTek Ethernet MDIO bus");
	return (BUS_PROBE_DEFAULT);
}

static int
mtketh_mdio_attach(device_t dev)
{
	phandle_t node, child;

	node = ofw_bus_get_node(dev);
	simplebus_init(dev, node);
	for (child = OF_child(node); child > 0; child = OF_peer(child)) {
		if (OF_hasprop(child, "reg"))
			simplebus_add_device(dev, child, 0, NULL,
			    DEVICE_UNIT_ANY, NULL);
	}
	bus_attach_children(dev);
	return (0);
}

static int
mtketh_mdio_bus_readreg(device_t dev, int phy, int reg)
{
	return (MDIO_READREG(device_get_parent(dev), phy, reg));
}

static int
mtketh_mdio_bus_writereg(device_t dev, int phy, int reg, int val)
{
	return (MDIO_WRITEREG(device_get_parent(dev), phy, reg, val));
}

static device_method_t mtketh_mdio_methods[] = {
	DEVMETHOD(device_probe,		mtketh_mdio_probe),
	DEVMETHOD(device_attach,	mtketh_mdio_attach),

	DEVMETHOD(mdio_readreg,		mtketh_mdio_bus_readreg),
	DEVMETHOD(mdio_writereg,	mtketh_mdio_bus_writereg),
	DEVMETHOD_END
};

DEFINE_CLASS_1(mdio, mtketh_mdio_driver, mtketh_mdio_methods, 0,
    simplebus_driver);

DRIVER_MODULE(mdio, mtketh, mtketh_mdio_driver, NULL, NULL);
