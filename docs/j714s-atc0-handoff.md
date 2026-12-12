# ATC0 ownership handoff on J714s

The Linux tree describes the left-back USB-C port as a disabled group.
The `apple,atc-handoff` node at `/firmware/atc0-handoff` lists its members
in `apple,devices`. The `apple,phy` phandle must identify the group's combo
PHY with `apple,port-index` zero. Aura also accepts the original
`apple,j714s-atc0-handoff` binding, which identified the PHY through the
device list alone. Trees without the handoff node retain their usual behavior.

The J714s group contains 27 power, PHY, USB, HPM, router, tunnel and crossbar
nodes. The AUSS, CIO reset and AOP GPIO providers remain shared. The router's
`lstx-gpios` property identifies the GPIO controller and the one line the
handoff may release.

## Admission

The ordinary PHY export skips the disabled ATC0 PHY. Before CDC cleanup, Aura
records debug and console ownership. An attempted USB0 bring-up reserves the
port even if the gadget fails to register. After display shutdown, Aura checks
ownership again and requires successful USB shutdown, no retained DMA ranges
and no overflow.

Only the kernel DT buffer or its registered hibernation copy is eligible.
Every group phandle must resolve to a distinct, disabled node. The group must
include the ATC0 PHY and router, and exactly one GPIO reservation must cover
the router's LSTX line. A malformed group or a second handoff of an activated
tree stops the boot before the controller probe.

The probe validates the ADT layout and port association for the PHY, DRD
and DART. It reads controller registers only when PMGR reports the PHY and
DRD domains active. A clock-gated controller can retain state, so it stays
reserved. The probe requires held DWC3 reset or the same retired-device state
as the T6050 CDC path. It never powers, resets or stops a device.

## Publication

Aura exports all 14 PHY tables from the machine's ADT to a private DT copy,
checking parent links, register banks, sizes and alignment. It sets
`apple,guest-port-reserved`, removes the LSTX line from `gpio-reserved-ranges`
and enables the group. Allocation, export or property-space failure discards
the copy and leaves the original group disabled.

## Verification

Use an external ADT and matching Linux DTB. Set `out` to a fresh directory
outside the source tree for the test artifacts.

```sh
python3 tests/atc0_handoff_policy.py "$out/policy"
python3 tests/atc0_idle_probe.py "$out/probe"
sh tests/run-atc0-handoff.sh J714s.adt fixed-linux.dtb "$out/evidence"
```

The DT harness aborts on MMIO. It records the input and output DTBs, failure
logs, case results and SHA256 manifests. Qualifying the physical port requires
both normal-boot and debug-host runs on hardware.
