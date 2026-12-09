# SPDX-License-Identifier: GPL-2.0-only
"""Host source rules: a hardware SPI is pended on the CPU GICD_IROUTER names.

AIC2/3 have no per-line CPU target, so the CPU that takes the AIC event is not the CPU the
guest routed the line to.  Both software GIC CPU interfaces (trap-all and the T8142 carrier
one) must choose the target with the same helper, kick a remote target, and keep SGIs and PPIs
on the local CPU.  vdev_spi_route() itself is run by tests/e2e/windows_ahci_host.c.
"""

from pathlib import Path

WIN = Path(__file__).resolve().parents[2] / "src/hv/windows"


def function_body(source, signature):
    start = source.index(signature)
    depth = 0
    for i in range(source.index("{", start), len(source)):
        depth += {"{": 1, "}": -1}.get(source[i], 0)
        if depth == 0:
            return source[start:i + 1]
    raise AssertionError(signature)


def test_both_software_interfaces_route_spis():
    gic = (WIN / "hv_exc_gic.c").read_text()
    for signature in ("static void hv_t8152_gic_set_pending(u32 intid)\n{",
                      "void hv_gic_cpuif_set_pending(u32 intid)\n{"):
        body = function_body(gic, signature)
        spi = body.index("if (intid >= 32)")
        route = body.index("hv_gic_spi_target(intid, self)")
        assert spi < route < body.index("hv_kick_cpu(target);"), signature


def test_carrier_interface_checks_the_remote_cpu_like_an_sgi():
    gic = (WIN / "hv_exc_gic.c").read_text()
    body = function_body(gic, "void hv_gic_cpuif_set_pending(u32 intid)\n{")
    guard = body.index("target != self && (target == boot_cpu_idx || smp_is_alive(target)) &&")
    valid = body.index("gic_cpuif[target].valid", guard)
    remote = body.index("hv_gic_pending_set(&gic_cpuif[target], intid);", valid)
    local = body.index("hv_gic_pending_set(s, intid);", remote)
    # A target that cannot take it falls through to the local interface: never dropped.
    assert "return;" in body[remote:local]


def test_device_irq_handler_uses_the_routing_entry_point():
    exc = (WIN / "hv_exc.c").read_text()
    body = function_body(exc, "void hv_exc_irq(struct exc_info *ctx)\n{")
    carrier = body[body.index("if (hv_soft_gic_cpuif()) {"):]
    assert "hv_gic_cpuif_set_pending(guest_irq);" in carrier[:carrier.index("return;")]
