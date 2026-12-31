# PMP device performance requests

Stage 2 derives media-engine PMP performance requests from the ADT that was
used to boot the machine. It does not carry a SoC/model table of request entry
numbers or levels.

For each Linux PMP report entry that carries the boolean `apple,adt-dvfs` and
whose `label` identifies VENC, AVD, JPEG, the scaler (MSR0) or the ProRes codec
(SCODEC), Stage 2 uses the report `reg` as the PMP soc-device ID minus one. It then:

1. reads the `SOC-DEV-DVFS` base and count from
   `/arm-io/pmp/iop-pmp-nub/ptd-range`;
2. counts the DVFS-present selectors in
   `/arm-io/pmp/iop-pmp-nub/soc-device` up to that device;
3. selects the named PMGR virtual performance sources in
   `/arm-io/pmgr/devices` (`VMAX` for VENC, AVD, MSR0 and SCODEC, `VNOM` for
   JPEG); and
4. writes the derived entry, main level and all derived request-class levels
   as `apple,dvfs` and `apple,dvfs-request-levels` on the report entry.

VENC selects the named `VENC-SOC-VMAX` or `VENC-AVE-VMAX` source; unrelated
fabric sources are left to their owner. The default lane is populated for VENC
and AVD when the ADT names their legacy `VENC-SOC-VMAX` or `AVD-SOC-VMAX`
source. All other lanes and levels come directly from the selected records.
Missing, malformed, duplicate or out-of-range ADT records leave the existing
device-tree properties unchanged. Device trees that opt into neither handoff
retain their power domains and report properties.

An encoder with `apple,pmp-perf-domain` names a separate, initially disabled
report entry. Stage 2 derives a main-field SOC vote from the matching PMGR
`VENC-SOC-VMAX` or `VENC1-SOC-VMAX` source and checks it against the live SOC
state count. It uses only unacknowledged requests where the record index and
device ID agree on the request bit. After validation it enables the report and
substitutes it for the encoder's `perf` domain. The report must retain the
original `perf` domain as a parent. If the data or graph does not match, neither
is changed. This handoff does not request a fabric level.

Two encoders may name the same report entry. The first enables it; each takes it
in place of its own `perf` domain, so the request is held while either encoder
is active. T6021's second encoder shares the first's entry: it is limited by the
same SOC level, and its own request, device ID 34 in record 31 of 33, is not one
this handoff accepts. Enabling that entry by its ID (request bit 33, past the
last record) crashed the PMP firmware on J414c.

Run

```sh
pytest -q tests/python/test_pmp_device_dvfs.py
```

for synthetic ADT and real-libfdt coverage of the slot allocation, both PMGR
class encodings, multi-class VENC words, named AVD/JPEG policy and fail-soft
handoff.
