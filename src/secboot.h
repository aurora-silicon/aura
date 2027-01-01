/* SPDX-License-Identifier: MIT */

#ifndef SECBOOT_H
#define SECBOOT_H

#include "../build/build_cfg.h"

#include "types.h"

/* Verdicts, as aura_secboot_verify() returns them */
enum secboot_verdict {
    SECBOOT_VERIFIED = 0,
    SECBOOT_BAD_FORMAT = 1,
    SECBOOT_UNKNOWN_KEY = 2,
    SECBOOT_BAD_SIGNATURE = 3,
    SECBOOT_ROLLBACK = 4,
    SECBOOT_UNSIGNED = 5,
    SECBOOT_MEASURED = 6, /* hashed only: covered by a signature checked elsewhere, or none */
    SECBOOT_TEST_KEY = 7, /* a good signature, but by the published test key: proves nothing */
};

/* Record a measurement (SHA-256 of data) for the hand-off record this stage builds. */
void secboot_measure(const char *component, const void *data, size_t size,
                     enum secboot_verdict verdict);

/*
 * Check an aura_sig record at the start of this stage's payloads. Returns 0 to go on (always,
 * unless the build enforces and the payloads are not verified) and sets *next past the record.
 */
int secboot_check_payloads(u8 *p, u8 **next);

/*
 * Where the payload scan goes on from p (p itself, or past refused lines), or NULL to stop. After
 * the bytes a verified record covers, an enforcing stage reads only the lines an earlier aura
 * stage appends (/chosen strings, NVMe hand-over) and skips other text lines.
 */
u8 *secboot_payload_next(u8 *p);

/*
 * Verdict for a payload whose source bytes [src, src + len) were parsed from this stage's
 * payloads: SECBOOT_VERIFIED when wholly within a verified aura_sig record, SECBOOT_TEST_KEY when
 * covered by the published test key, and SECBOOT_MEASURED otherwise.
 */
enum secboot_verdict secboot_payload_verdict(const void *src, size_t len);

/* Whether a payload kind this stage cannot verify (ESP boot= files) may still run. */
bool secboot_allow_unverified(const char *what);

/*
 * A chosen. line from the payloads. An earlier stage that enforced passes that on in its
 * chosen.aurora,measure-N line; this stage then runs no ESP boot= files, chainloads nothing it
 * has not verified and gives no USB host the proxy, whatever it was built with. A forged line
 * can only make a stage stricter.
 */
void secboot_note_chosen(const char *line);

/*
 * Check the trailer signature of an image this stage chainloads. Returns 0 to go on, with *size
 * cut to the covered bytes when a trailer is present. Adds the measurement var for the next stage;
 * a stage that enforces refuses the image when the var list has no room for it, because the next
 * stage takes the policy from that var.
 */
int secboot_check_chainload(void *image, size_t *size, char **vars, size_t *var_cnt,
                            size_t var_capacity);

/*
 * Whether this stage refuses what it cannot verify: an enforce build, or a Stage 1 whose filled
 * key block asks for enforce (secboot_sign.py fill-keys --enforce).
 */
bool secboot_enforcing(void);

/*
 * Whether a USB host may get the proxy (any window, or the no-payload / failed hand-off
 * fallbacks): never in the secure flavour, and not while enforcing. The secure flavour answers
 * at compile time, so the windows, the proxy and what only the proxy reaches (the hypervisor)
 * are left out of its image.
 */
#ifdef SECBOOT_SECURE_FLAVOUR
static inline bool secboot_host_proxy_allowed(void)
{
    return false;
}
#else
bool secboot_host_proxy_allowed(void);
#endif

/*
 * Whether a USB host nobody asked for may get the proxy: the Stage 1 recovery window after a
 * failed boot, and the fallbacks when no payload starts or a hand-off fails. Nobody asked for
 * those, so a Stage 1 offers them only when built for a lab (LAB_PROXY=1). Windows the
 * owner asks for (the configured window, aura-proxy) go by secboot_host_proxy_allowed() alone.
 */
#ifdef SECBOOT_SECURE_FLAVOUR
static inline bool secboot_unrequested_proxy_allowed(void)
{
    return false;
}
#else
bool secboot_unrequested_proxy_allowed(void);
#endif

/* "dev" or "secure" (SECBOOT_FLAVOUR). */

/* Build /chosen/aurora,boot-security in the FDT handed to the next stage. */
void secboot_export_fdt(void *dt);

#ifdef AURA_WINDOWS
/*
 * Verify an optional AURSIGT1 Ed25519 trailer on a Windows Mu FD image, strip the trailer
 * when present, enforce policy, and measure into both mlog and sep_csr as "u-boot".
 */
int secboot_check_windows_image(void *image, size_t *size, enum secboot_verdict *out_verdict);

/*
 * Consume the SHA-384 computed by secboot_check_windows_image() for the exact same (image, size).
 * One-shot: clears the cached digest on hit so a reused allocation can never alias a prior image.
 */
bool secboot_get_windows_mu_sha384(const void *image, size_t size, u8 out[48]);

/* Invalidate any cached Windows Mu SHA-384 before freeing or discarding the image buffer. */
void secboot_clear_windows_mu_sha384(void);

/* Summarize Aura Stage 1/2 policy, state, and flavour for the Windows secboot handoff. */
void secboot_get_windows_summary(u8 *policy, u8 *state, u8 *s1_flav, u8 *s2_flav,
                                 bool *enforcing);
#endif

#endif
