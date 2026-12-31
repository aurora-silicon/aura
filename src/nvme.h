/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#ifndef NVME_H
#define NVME_H

#include "types.h"

struct sart_entry;

bool nvme_init(void);
extern bool nvme_keep_running_for_linux;
/* nvme_shutdown(): quiesce RTKit for an OS that wakes ANS as iBoot hands it over */
extern bool nvme_quiesce_for_next;
/* nvme_shutdown(), T8152: the next image takes over a running session (CHAINLOAD_HDR_F_LIVE_ANS) */
extern bool nvme_next_takes_over;
/* and iBoot counted no failed boot since an OS ran last (t8152_run_proxy()) */
extern bool nvme_previous_boot_ok;
bool nvme_shutdown(void);
int nvme_cold_handoff(bool idle, bool no_probe);
/* Post-M4: how a stage that powered ANS off tells the next one to start it again. */
bool nvme_post_m4(void);
bool nvme_post_m4_passed_off(void);
/* A proxy kboot: hand Linux this stage's live post-M4 ANS session, as boot= does. */
bool nvme_keep_for_kboot(bool keep);
bool nvme_keeping_for_linux(void);
int nvme_sart_entries(struct sart_entry *entries, int max, bool *off);
char *nvme_sart_var(void);
bool nvme_set_sart_var(const char *val);

bool nvme_flush(u32 nsid);
/* A command of this session failed or timed out: later ones fail until a restart. */
bool nvme_io_failed(void);
/* True once an I/O queue command was lost: callers keep their read buffers. */
bool nvme_dma_uncertain(void);
bool nvme_read(u32 nsid, u64 lba, void *buffer);
#define NVME_MAX_READ_BLOCKS 256
bool nvme_read_blocks(u32 nsid, u64 lba, void *buffer, u32 count);
/* One 4 KiB block from a 4 KiB aligned buffer: only the aura-try marker is written (trial.rs) */
bool nvme_write(u32 nsid, u64 lba, const void *buffer);

#endif
