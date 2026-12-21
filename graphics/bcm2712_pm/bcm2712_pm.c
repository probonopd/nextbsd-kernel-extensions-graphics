/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * BCM2711 and BCM2712 power-management block: the V3D reset line
 * (nextbsd-kernel-extensions-graphics#66).
 *
 * WHY THIS EXISTS
 *
 * v3d's device-tree node takes a reset from this block:
 *
 *	resets        = <&pm 0>;        // BCM2835_RESET_V3D
 *	power-domains = <&pm 1>;
 *
 * and nothing claimed the node, so the reset never resolved:
 *
 *	simplebus0: <watchdog@7d200000> mem 0x7d200000-0x7d200307
 *	    compat brcm,bcm2712-pm (no driver attached)
 *
 * That is not a cosmetic gap. v3d_platform_drm_probe() does:
 *
 *	v3d->reset = devm_reset_control_get_exclusive(dev, NULL);
 *	if (IS_ERR(v3d->reset)) {
 *		...
 *		ret = map_regs(v3d, &v3d->bridge_regs, "bridge");
 *		if (ret) { "Failed to get reset control or bridge regs"; }
 *	}
 *
 * -- it falls back to a "bridge" register bank, and a 2712 device tree has no
 * such bank: reg-names is "hub", "core0", "sms". So a missing reset does not
 * degrade the driver, it fails the probe outright. v3d_reset_v3d() then needs
 * the same reset at runtime to recover from a GPU hang.
 *
 * ONLY THE RESET, DELIBERATELY
 *
 * The node also advertises #power-domain-cells, and this driver does not
 * implement power domains. That is not an omission: v3d makes no pm_runtime or
 * genpd calls anywhere, and sequences its own power through v3d_idle_sms() and
 * v3d_reset_sms() against the SMS register bank it maps itself. Implementing a
 * power-domain provider nothing asks for would be code with no caller.
 *
 * WHAT THE HARDWARE WANTS
 *
 * Derived from Linux drivers/pmdomain/bcm/bcm2835-power.c. On 2712 the V3D
 * domain reduces to one bit in one register, because the ASB (async AXI bridge)
 * handshake that earlier parts need is skipped entirely -- bcm2835_asb_control()
 * begins "case 0: return 0" and the 2712 call sites pass 0 for both ASB
 * registers:
 *
 *	bcm2835_asb_power_on(pd, PM_GRAFX_2712, 0, 0, PM_V3DRSTN)
 *
 * so all that remains of power_on/power_off is the reset bit, and reset is
 * power_off followed by power_on.
 *
 * NOTE THE POLARITY. PM_V3DRSTN is reset-NOT: the bit SET means the block is
 * running, and clearing it holds the block in reset. That is the opposite of
 * bcm_dvp's SW_INIT, where a set bit means held. Both polarities are now
 * represented in this tree, so neither can be assumed from the other.
 *
 * Every write carries PM_PASSWORD in the top byte; without it the write is
 * silently discarded by the hardware.
 *
 * BCM2711 (Pi 4, 400, CM4)
 *
 * The same node shape, "resets = <&pm 0>" and "power-domains = <&pm 1>" on
 * v3d@7ec04000, with compatible "brcm,bcm2711-pm" and
 * reg-names "pm", "asb", "rpivid_asb". Same bcm2835-power.c, different
 * branches of it:
 *
 *  - The reset bit is in PM_GRAFX at 0x10c, not 0x304. Same bit 6, same
 *    reset-NOT polarity.
 *  - The ASB handshake is NOT skipped. The V3D bridge registers (S at 0x08,
 *    M at 0x0c) live in the "rpivid_asb" bank, 0x7ec11000, because
 *    bcm2835_asb_control() redirects exactly those two registers there when
 *    that bank is present. The plain "asb" bank is for the image domains and
 *    is not mapped here.
 *  - The power switches are NOT touched. bcm2835_power_power_on()/off() start
 *    with "We don't run this on BCM2711: if (power->rpivid_asb) return 0", so
 *    the firmware owns GRAFX power and the only thing Linux does for the V3D
 *    domain is reset-deassert followed by enabling both ASB halves, master
 *    then slave (bcm2835_asb_power_on(pd, PM_GRAFX, ASB_V3D_M_CTRL,
 *    ASB_V3D_S_CTRL, PM_V3DRSTN)); power-off is the reverse, slave then
 *    master, then reset-assert.
 *  - Linux performs that sequence when v3d is attached to its power domain
 *    (genpd powers the domain on at dev_pm_domain_attach() in platform
 *    probe), not from v3d: the vendored v3d makes no pm_runtime call on
 *    either part. The equivalent here is doing it once at attach, so the
 *    register banks are usable before v3d probes, and again on every
 *    deassert, which is what v3d_reset_v3d() uses to recover a hung GPU.
 *  - The ASB request is "stop": setting ASB_REQ_STOP asks the bridge to
 *    drain and ASB_ACK says it did. So enabling waits for ACK to CLEAR and
 *    disabling waits for ACK to SET.
 *  - Linux also gates the "v3d" cprman clock around the reset (a clock is
 *    needed for the reset to propagate: "wait 32 clocks"). No cprman driver
 *    exists in this tree and the firmware clock provider has no gate, so that
 *    step is absent. The V3D clock is whatever the firmware left running.
 *    If V3D registers read back as a bus hang after the reset is released,
 *    this is the first suspect.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <dev/hwreset/hwreset.h>

#include "hwreset_if.h"

/*
 * Register offsets, from bcm2835-power.c. PM_GRAFX_2712 is the 2712 spelling;
 * 2711 and earlier use PM_GRAFX at 0x10c, a different register.
 */
#define	PM_GRAFX_2712		0x304
#define	PM_GRAFX_2711		0x10c
#define	PM_V3DRSTN		(1u << 6)
#define	PM_PASSWORD		0x5a000000u

/* ASB bridge registers, BCM2711 only. */
#define	ASB_V3D_S_CTRL		0x08
#define	ASB_V3D_M_CTRL		0x0c
#define	ASB_REQ_STOP		(1u << 0)
#define	ASB_ACK			(1u << 1)
#define	ASB_AXI_BRDG_ID		0x20
#define	BCM2835_BRDG_ID		0x62726467u	/* "brdg" */
#define	ASB_POLL_US		1000

/* Reset ids, from dt-bindings/reset/raspberrypi,bcm2835-pm.h. */
#define	BCM2835_RESET_V3D	0
#define	PM_NRESETS		1

struct bcm2712_pm_softc {
	device_t		dev;
	struct resource		*mem;
	int			mem_rid;
	struct resource		*asb;		/* rpivid_asb, 2711 only */
	int			asb_rid;
	bus_size_t		grafx;		/* PM_GRAFX register */
	bool			has_asb;
	struct mtx		mtx;
};

#define	PM_RD4(sc, off)		bus_read_4((sc)->mem, (off))
/* Every write needs the password, so it lives in the accessor. */
#define	PM_WR4(sc, off, val)	\
	bus_write_4((sc)->mem, (off), PM_PASSWORD | (val))

static const struct ofw_compat_data compat_data[] = {
	{ "brcm,bcm2712-pm",	2712 },
	{ "brcm,bcm2711-pm",	2711 },
	{ NULL,			0 }
};

/*
 * Enable (clear REQ_STOP, wait for ACK to clear) or disable (set REQ_STOP,
 * wait for ACK to set) one ASB half. The password is required here too.
 */
static int
bcm2712_pm_asb_control(struct bcm2712_pm_softc *sc, bus_size_t reg, bool enable)
{
	uint32_t val;
	int i;

	val = bus_read_4(sc->asb, reg);
	if (enable)
		val &= ~ASB_REQ_STOP;
	else
		val |= ASB_REQ_STOP;
	bus_write_4(sc->asb, reg, PM_PASSWORD | val);

	for (i = 0; i < ASB_POLL_US; i++) {
		val = bus_read_4(sc->asb, reg);
		if (((val & ASB_ACK) != 0) != enable)
			return (0);
		DELAY(1);
	}
	return (ETIMEDOUT);
}

/*
 * Linux order (bcm2835_asb_power_on): release reset, then master, then slave.
 */
static int
bcm2712_pm_v3d_on(struct bcm2712_pm_softc *sc)
{
	int error;

	PM_WR4(sc, sc->grafx, PM_RD4(sc, sc->grafx) | PM_V3DRSTN);
	if (!sc->has_asb)
		return (0);

	error = bcm2712_pm_asb_control(sc, ASB_V3D_M_CTRL, true);
	if (error != 0) {
		device_printf(sc->dev, "V3D ASB master did not enable\n");
		return (error);
	}
	error = bcm2712_pm_asb_control(sc, ASB_V3D_S_CTRL, true);
	if (error != 0) {
		device_printf(sc->dev, "V3D ASB slave did not enable\n");
		(void)bcm2712_pm_asb_control(sc, ASB_V3D_M_CTRL, false);
		return (error);
	}
	return (0);
}

/* Reverse of the above: slave, master, then hold the block in reset. */
static int
bcm2712_pm_v3d_off(struct bcm2712_pm_softc *sc)
{
	int error;

	if (sc->has_asb) {
		error = bcm2712_pm_asb_control(sc, ASB_V3D_S_CTRL, false);
		if (error != 0) {
			device_printf(sc->dev,
			    "V3D ASB slave did not disable\n");
			return (error);
		}
		error = bcm2712_pm_asb_control(sc, ASB_V3D_M_CTRL, false);
		if (error != 0) {
			device_printf(sc->dev,
			    "V3D ASB master did not disable\n");
			(void)bcm2712_pm_asb_control(sc, ASB_V3D_S_CTRL, true);
			return (error);
		}
	}
	PM_WR4(sc, sc->grafx, PM_RD4(sc, sc->grafx) & ~PM_V3DRSTN);
	return (0);
}

/* True when the reset is released and, if there is an ASB, both halves are open. */
static bool
bcm2712_pm_v3d_is_on(struct bcm2712_pm_softc *sc)
{

	if ((PM_RD4(sc, sc->grafx) & PM_V3DRSTN) == 0)
		return (false);
	if (!sc->has_asb)
		return (true);
	return ((bus_read_4(sc->asb, ASB_V3D_M_CTRL) & ASB_ACK) == 0 &&
	    (bus_read_4(sc->asb, ASB_V3D_S_CTRL) & ASB_ACK) == 0);
}

static int
bcm2712_pm_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);

	device_set_desc(dev, "BCM2711/BCM2712 power management (V3D reset)");
	return (BUS_PROBE_DEFAULT);
}

static int
bcm2712_pm_attach(device_t dev)
{
	struct bcm2712_pm_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	uintptr_t gen;
	uint32_t id;
	int idx;

	sc->dev = dev;
	gen = ofw_bus_search_compatible(dev, compat_data)->ocd_data;
	mtx_init(&sc->mtx, "bcm2712_pm", NULL, MTX_DEF);

	if (gen == 2711) {
		sc->grafx = PM_GRAFX_2711;
		sc->has_asb = true;
		/*
		 * Indexed by name: reg-names is "pm", "asb", "rpivid_asb" but
		 * nothing guarantees the order, and a wrong bank here would
		 * write the password-protected ASB registers of another block.
		 */
		if (ofw_bus_find_string_index(node, "reg-names", "pm",
		    &sc->mem_rid) != 0 ||
		    ofw_bus_find_string_index(node, "reg-names", "rpivid_asb",
		    &sc->asb_rid) != 0) {
			device_printf(dev,
			    "reg-names lacks \"pm\" or \"rpivid_asb\"\n");
			goto fail;
		}
	} else {
		sc->grafx = PM_GRAFX_2712;
		sc->mem_rid = 0;
	}

	idx = sc->mem_rid;
	sc->mem = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &idx,
	    RF_ACTIVE);
	if (sc->mem == NULL) {
		device_printf(dev, "cannot allocate the pm register bank\n");
		goto fail;
	}
	if (sc->has_asb) {
		idx = sc->asb_rid;
		sc->asb = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &idx,
		    RF_ACTIVE);
		if (sc->asb == NULL) {
			device_printf(dev,
			    "cannot allocate the rpivid_asb register bank\n");
			goto fail;
		}
		/*
		 * Linux makes the same check before trusting the bank. A
		 * mismatch means the address is not the bridge, and the writes
		 * below would land somewhere else.
		 */
		id = bus_read_4(sc->asb, ASB_AXI_BRDG_ID);
		if (id != BCM2835_BRDG_ID) {
			device_printf(dev, "ASB register ID is %#x, not brdg\n",
			    id);
			goto fail;
		}
	}

	/*
	 * What Linux's genpd does when v3d attaches to its domain. Done only
	 * when something is actually off, so a firmware that already left V3D
	 * running is not disturbed.
	 */
	if (sc->has_asb) {
		if (bcm2712_pm_v3d_is_on(sc)) {
			if (bootverbose)
				device_printf(dev,
				    "V3D already on, left as is\n");
		} else {
			device_printf(dev, "V3D off, powering on\n");
			if (bcm2712_pm_v3d_on(sc) != 0)
				goto fail;
		}
	}

	/*
	 * hwreset_register_ofw_provider() returns void -- it cannot fail and
	 * must not be tested. (It was tested against 0 once here, which does
	 * not compile.)
	 */
	hwreset_register_ofw_provider(dev);

	if (bootverbose)
		device_printf(dev, "V3D reset %s\n",
		    (PM_RD4(sc, sc->grafx) & PM_V3DRSTN) != 0 ?
		    "deasserted (block running)" : "asserted (block held)");

	return (0);

fail:
	if (sc->asb != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, sc->asb_rid,
		    sc->asb);
	if (sc->mem != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, sc->mem_rid,
		    sc->mem);
	mtx_destroy(&sc->mtx);
	return (ENXIO);
}

static int
bcm2712_pm_detach(device_t dev)
{
	struct bcm2712_pm_softc *sc = device_get_softc(dev);

	/*
	 * The reset line is deliberately left as it is. Asserting it on detach
	 * would hold the GPU in reset under a v3d that is still attached, and
	 * this driver has no way to know whether anything is using it.
	 */
	if (sc->asb != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, sc->asb_rid,
		    sc->asb);
	if (sc->mem != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, sc->mem_rid,
		    sc->mem);
	mtx_destroy(&sc->mtx);
	return (0);
}

static int
bcm2712_pm_reset_assert(device_t dev, intptr_t id, bool reset)
{
	struct bcm2712_pm_softc *sc = device_get_softc(dev);
	int error;

	if (id != BCM2835_RESET_V3D)
		return (EINVAL);

	/*
	 * Inverted, see the polarity note at the top: asserting reset CLEARS
	 * PM_V3DRSTN. On 2711 each direction also walks the ASB bridges.
	 */
	mtx_lock(&sc->mtx);
	error = reset ? bcm2712_pm_v3d_off(sc) : bcm2712_pm_v3d_on(sc);
	mtx_unlock(&sc->mtx);
	return (error);
}

static int
bcm2712_pm_reset_is_asserted(device_t dev, intptr_t id, bool *reset)
{
	struct bcm2712_pm_softc *sc = device_get_softc(dev);

	if (id != BCM2835_RESET_V3D)
		return (EINVAL);

	mtx_lock(&sc->mtx);
	*reset = (PM_RD4(sc, sc->grafx) & PM_V3DRSTN) == 0;
	mtx_unlock(&sc->mtx);
	return (0);
}

static int
bcm2712_pm_reset_map(device_t dev, phandle_t xref, int ncells,
    pcell_t *cells, intptr_t *id)
{

	if (ncells != 1 || cells == NULL)
		return (EINVAL);
	if (cells[0] >= PM_NRESETS)
		return (EINVAL);
	*id = cells[0];
	return (0);
}

static device_method_t bcm2712_pm_methods[] = {
	DEVMETHOD(device_probe,		bcm2712_pm_probe),
	DEVMETHOD(device_attach,	bcm2712_pm_attach),
	DEVMETHOD(device_detach,	bcm2712_pm_detach),

	DEVMETHOD(hwreset_assert,	bcm2712_pm_reset_assert),
	DEVMETHOD(hwreset_is_asserted,	bcm2712_pm_reset_is_asserted),
	DEVMETHOD(hwreset_map,		bcm2712_pm_reset_map),

	DEVMETHOD_END
};

static driver_t bcm2712_pm_driver = {
	"bcm2712_pm",
	bcm2712_pm_methods,
	sizeof(struct bcm2712_pm_softc),
};

/*
 * BUS_PASS_BUS, like bcm_dvp: compiled in this would have to precede the
 * consumer that takes its reset. Loaded as a kext the pass no longer orders
 * anything, so V3D.kext names this bundle in OSBundleLibraries and kextd's
 * loader attaches it first.
 */
EARLY_DRIVER_MODULE(bcm2712_pm, simplebus, bcm2712_pm_driver, 0, 0,
    BUS_PASS_BUS + BUS_PASS_ORDER_MIDDLE);
MODULE_VERSION(bcm2712_pm, 1);
