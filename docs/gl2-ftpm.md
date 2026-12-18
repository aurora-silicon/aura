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

## Supported templates and test

The storage primary uses the owner hierarchy, SHA-256 and P-256 with
AES-128-CFB parameters and a null scheme. Set fixedTPM, fixedParent,
sensitiveDataOrigin, userWithAuth, restricted and decrypt. A signing
child replaces restricted and decrypt with sign, uses a null symmetric
algorithm and specifies ECDSA with SHA-256. The owner, primary and sign
commands require one empty password authorization. Sign accepts only a
32-byte digest and a null hash-check ticket.

A sealed child uses KEYEDHASH, SHA-256, fixedTPM and fixedParent, a null
scheme and a nonzero 32-byte policy. The sensitive data is 1 to 48 bytes.
All templates permit noDA, require empty unique input, empty userAuth,
empty outsideInfo and an empty creation PCR selection. The three transient
slots exclude the resident AK. The three unsalted, unbound SHA-256 trial
or policy sessions include saved sessions. Use a null symmetric definition
and one SHA-256 PCR selection with a three-byte nonempty mask. A real
PolicyPCR must match live PCRs. Extending any PCR invalidates existing
PCR authorizations. A successful Unseal consumes the policy, so a continued
session needs a new PolicyPCR. GetCapability lists loaded sessions in the
0x02 range and saved ones in the 0x03 range. Only saved sessions are one-use. Object contexts and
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
