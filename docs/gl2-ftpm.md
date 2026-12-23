# GL2 fTPM storage boundary

Use TPM2_GetCapability over SUBMIT_TPM2 to discover commands. The v1
mailbox and RO view stay unchanged. The private state ends before the
page-table monitor at STATE + 0x3000. Neither monitor borrows the other's
stack or state.

The loader consumes boot entropy before handing the OS replacement seeds
and unconditionally latches the SoC AES engine's one-way hardware UID1
disable register before OS handoff. In `off`, `regs` and fallback modes it
derives a fresh per-boot SK, DRBG and attestation key and holds no durable
root key. When `full` GL2 page-table and DMA isolation is active and the
UID1 disable readback succeeded (`GL2_FTPM_HW_FLAG_UID1_LOCKED`), the
loader derives mode-separated `sk` and `hib_key` values from UID1 inside
GL2 `STATE`, while still deriving a fresh DRBG and attestation key per
boot. Object and context keys stay inside GL2, separate from each other,
the existing seal protocol and the attestation key. This assumes trusted
pre-OS code, fresh entropy and effective isolation of the resident state,
including against remapping and DMA. The mailbox is public. A compromised
OS sees data submitted for sealing and any successful unseal response. A
PCR policy cannot detect a compromise that leaves its measurements
unchanged.

Four persistent handle slots (`0x81000000..0x81000003`) are supported via
`TPM2_EvictControl` (`TPM2_RH_OWNER`). Across GL2-mediated S4 hibernation
(`GL2_PT_OP_HIBERNATE_BEGIN` / `RESTORE`) they are encrypted and
authenticated inside the GL2 hibernation extension payload (while volatile
TPM sessions are scrubbed on restore because resuming boots carry fresh PCR
measurements). Across cold boots in `full` mode with locked UID1,
`GL2_FTPM_OP_EXPORT_NV` exports an encrypted, HMAC-authenticated
`aurora/gl2-ftpm-nv.bin` snapshot bound to the monotonic `nv_seq` counter,
the Stage 2 SEP xART revision floor, and the OS identity UUID; Stage 2
verifies and reloads the four persistent slots before OS handoff, and both
`nv_seq_floor` and `sep_rev_floor` are enforced across S4 hibernation
restore. Arbitrary TPM NV indices and object import remain unexposed.

## Supported templates and test

The storage primary uses the owner hierarchy, SHA-256 and P-256 with
AES-128-CFB parameters and a null scheme. Set fixedTPM, fixedParent,
sensitiveDataOrigin, userWithAuth, restricted and decrypt. A signing
child replaces restricted and decrypt with sign, uses a null symmetric
algorithm and specifies ECDSA with SHA-256 (or a null scheme). An ECDH
child uses decrypt with an ECDH-SHA256 (or null) scheme and supports
ECDH_KeyGen and ECDH_ZGen. A KEYEDHASH child supports either sealed data
(1 to 48 bytes, null scheme) or an HMAC-SHA256 signing key (TPM2_ALG_HMAC
with SHA-256).

Objects accept a 0 to 32-byte userAuth (rotatable via ObjectChangeAuth)
and an optional 32-byte authPolicy. The GL2 fTPM has no persistent
dictionary-attack lockout counter, so objects with `noDA` clear are
accepted for TSS compatibility without rate-limiting failed password
attempts; callers relying on `userAuth` must use high-entropy secrets
rather than short PINs. Authorization accepts password
sessions, unsalted unbound SHA-256 HMAC sessions (TPM2_SE_HMAC), and
policy sessions combining PolicyPCR, PolicyAuthValue, PolicyPassword,
PolicyCommandCode and PolicyOR (2 to 8 branches); policy-authorized
`ObjectChangeAuth` and `Certify` (on the certified `objectHandle`) require
`PolicyCommandCode` in the evaluated policy session, and `Certify` refuses
reusing the same policy session on both handles. Certify signs a
TPM2_ST_ATTEST_CERTIFY structure over any loaded SSO object under either
the resident AK (0x80000000) or a loaded signing key; VerifySignature,
Hash, HMAC and GetTestResult are also supported. The four transient
object slots exclude the resident AK, and four sessions include saved
sessions. Extending any PCR invalidates PCR-bound sessions. A successful
policy-authorized command consumes the policy, so a continued session
needs fresh policy evaluation. GetCapability lists loaded sessions in the
0x02 range, saved ones in the 0x03 range, supported algorithms and the
NIST P-256 curve. Only saved sessions are one-use. Object contexts and
private blobs can be reloaded within a boot and always require fresh
authorization to access their contents.

Run the host suite with `sh tests/run-gl2-ftpm.sh`. With TPM2-TSS development
files installed it also runs an ESAPI client. On a test system with the
GL2 device at /dev/tpmrm0 the same client can exercise the kernel resource
manager. It uses PCR 0 and 7 and a dummy value. It makes no PCR changes.

```sh
cc -O2 -Wall -Wextra -Werror -DGL2_TEST_DEVICE tests/gl2-ftpm/test_esys.c \
    $(pkg-config --cflags --libs tss2-esys tss2-tctildr) -o /tmp/gl2-esys
/tmp/gl2-esys
rm /tmp/gl2-esys
```
