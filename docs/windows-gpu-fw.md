# Windows GPU Firmware Measurement (`/chosen/aura,windows-gpu-fw-v1`)

Aura measures the GPU firmware `__TEXT` regions loaded by iBoot for dual-ASC
Apple Silicon GPUs (T8142 `gfx-asc` + `gfx1-asc`) and publishes the result to
Project Mu in the guest Apple Device Tree at `/chosen/aura,windows-gpu-fw-v1`.

Both the tethered launcher (`proxyclient/aura/hv/__init__.py`) and the
standalone launcher (`src/hv/windows/hv.c`) use the same measurement rules and
wire layout so Mu (`AcpiPlatformDxe/AuraG17GpuDevice.c`) sees an identical
contract regardless of how Aura booted.

## Wire Format (`v1`)

The property value is a packed 48-byte little-endian binary record
(`struct windows_gpu_fw` in `src/hv/windows/windows_gpu_fw.h`, Python
`struct.pack("<IIQ32s", build, text_size, text_phys, digest)`):

| Offset | Size | Type | Field | Meaning |
| --- | --- | --- | --- | --- |
| `0x00` | 4 | `u32` LE | `build` | Matched build identifier (e.g. `0x0026B123` for `26B123`), or `0` if unrecognized |
| `0x04` | 4 | `u32` LE | `text_size` | Combined size in bytes of contiguous `gfx-asc` + `gfx1-asc` `__TEXT` |
| `0x08` | 8 | `u64` LE | `text_phys` | Physical base address of `gfx-asc` `__TEXT` (16 KiB aligned) |
| `0x10` | 32 | `u8[32]` | `digest` | SHA-256 digest (see semantics below) |

## Normalization and Digest Semantics

1. Aura reads `/arm-io/gfx-asc` and `/arm-io/gfx1-asc` first `segment-ranges`
   entry (`__TEXT`) and requires both to be non-zero, 16 KiB aligned, and
   physically contiguous (`gfx1.phys == gfx.phys + gfx.size`). If not, the
   property is omitted.
2. Aura copies the combined raw `__TEXT` bytes once and computes `raw_digest =
   SHA256(raw)`.
3. For each known build entry in the T8142 table (`T8142_GPU_FW_BUILDS` /
   `t8142_gpu_fw_builds[]`), Aura checks `text_size` and the `GKTS`/`ECAP`
   per-boot entropy record headers (`<4sI` with length `8`) against the
   **pristine** `raw` copy, zeroes the entropy payloads and iBoot-filled ranges
   in a **separate** working buffer, and hashes the working buffer.
4. **Digest guarantee**:
   - When `build != 0`: `digest` is the matched normalized SHA-256 for that
     build.
   - When `build == 0`: `digest` is always `raw_digest` (the unmodified
     `__TEXT` SHA-256), never a partially-zeroed intermediate hash.

## Versioning

`aura,windows-gpu-fw-v1` is fixed at 48 bytes with the layout above. Any
incompatible change to field sizes, offsets, endianness, or `build` / `digest`
semantics must bump the suffix (`aura,windows-gpu-fw-v2`) rather than altering
`v1` in place.
