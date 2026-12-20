# GL2 fTPM storage boundary

Use TPM2_GetCapability over SUBMIT_TPM2 to discover commands. The v1
mailbox and RO view stay unchanged. The private state ends before the
page-table monitor at STATE + 0x3400. Neither monitor borrows the other's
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
and an optional 32-byte authPolicy. Authorization accepts password
sessions, unsalted unbound SHA-256 HMAC sessions (TPM2_SE_HMAC), and
policy sessions combining PolicyPCR, PolicyAuthValue, PolicyPassword,
PolicyCommandCode and PolicyOR (2 to 8 branches). Certify signs a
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
