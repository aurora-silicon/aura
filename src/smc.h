/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef SMC_H
#define SMC_H

#include "asc.h"
#include "rtkit.h"
#include "types.h"

typedef struct smc_dev smc_dev_t;

/* SMC GPIO key command: the output latch (as a read-write query), or a level to drive it to */
#define SMC_GPIO_CMD_OUTPUT 0x01000000

int smc_rw_u32(smc_dev_t *smc, u32 key, u32 wvalue, u32 *value);
int smc_read_key(smc_dev_t *smc, u32 key, void *buf, u32 size);
int smc_key_size(smc_dev_t *smc, u32 key, u8 *size);
int smc_write_u8(smc_dev_t *smc, u32 key, u8 value);
int smc_write_u32(smc_dev_t *smc, u32 key, u32 value);
int smc_write_u64(smc_dev_t *smc, u32 key, u64 value);

smc_dev_t *smc_init(void);

/* An ADT SMC function: pKW4(key, lo) writes four bytes of lo | level, pKW8(key, lo, hi) eight
 * bytes of (hi << 32) | lo | level. */
struct smc_adt_function {
    u32 key;
    u32 lo;
    u32 hi;
    bool wide;
};

/* Read the SMC function in property prop of the ADT node at path: 0 when it is one, 1 when the
 * node or property is missing or is not a pKW4/pKW8 (a GPIO, say), negative (and logged) when it
 * is a pKW4/pKW8 whose phandle is not that of /arm-io/smc or a node below it. */
int smc_adt_function_get(const char *path, const char *prop, struct smc_adt_function *fn);
int smc_adt_function_write(smc_dev_t *smc, const struct smc_adt_function *fn, u32 level);

/*
 * Release the reset an ADT node's "function-reset" names through the SMC: pKW4(key, lo) is a
 * four-byte write of lo | level, pKW8(key, lo, hi) an eight-byte write of (hi << 32) | lo | level,
 * level 0 then 1, settle_ms after each. 1 when the node has no SMC function-reset, 0 once released,
 * negative on failure or when the function names a controller other than the SMC.
 */
int smc_adt_function_reset(const char *path, u32 settle_ms);
int smc_adt_function_reset_keep_awake(const char *path, u32 settle_ms);
int smc_adt_function_set(const char *path, const char *name, u32 level, u32 settle_ms);
/* smc_init() with every wait bounded (0: as smc_init()). */
smc_dev_t *smc_init_timed(u32 timeout_usec);
/* Adopt an already-running SMC session with bounded init and command waits (timeout_usec != 0). */
smc_dev_t *smc_init_adopt_timed(u32 timeout_usec);
void smc_shutdown(smc_dev_t *smc);
void smc_shutdown_timed(smc_dev_t *smc, u32 timeout_usec);
/* Release host SMC handle without quiescing RTKit (keeps a guest's SMC session awake). */
void smc_detach(smc_dev_t *smc);
/* Whether the handle took over a running session (release it with smc_detach()), rather than
 * opening one with the handshake. */
bool smc_is_adopted(const smc_dev_t *smc);
/* Bound every later command's wait for its answer (0: wait as long as it takes, the default). */
void smc_set_timeout(smc_dev_t *smc, u32 usec);

#endif
