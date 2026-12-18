# GL2 fTPM storage boundary

Use TPM2_GetCapability over SUBMIT_TPM2 to discover commands. The v1
mailbox and RO view stay unchanged. The private state ends before the
page-table monitor at STATE + 0x2800. Neither monitor borrows the other's
stack or state.

The loader consumes boot entropy before handing the OS replacement seeds.
It derives a fresh SK, DRBG and attestation key on each boot. Object and
context keys must stay inside GL2, separate from each other, the existing
seal protocol and the attestation key. This assumes trusted pre-OS code,
fresh entropy and effective isolation of the resident state, including
against remapping and DMA. The mailbox is public. A compromised OS sees
data submitted for sealing and any successful unseal response. A PCR
policy cannot detect a compromise that leaves its measurements unchanged.

There is no durable owner seed. Aura's SEP interface provides randomness.
The OS trusted-key interface can return an unwrapped key to the kernel,
so it cannot protect this state from the kernel. Do not accept a mailbox
wrap key or expose import, export, NV indices or persistent handles. A
reboot, reinstall or loader update loses all objects and invalidates all
blobs. Do not use this TPM for disk enrollment.

Durable storage needs a device-bound secret released only into protected
memory by trusted boot code or an authenticated GL2-only SEP channel.
It also needs rollback-resistant storage for an authenticated generation
and snapshot digest, with atomic commit and recovery across power loss.
A disk file and a MAC alone cannot detect replay of an older valid file.
Specify enrollment, update and recovery policy before enabling persistence.
