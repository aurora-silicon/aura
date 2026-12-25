/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "proxy.h"
#include "dart.h"
#include "display.h"
#include "exception.h"
#include "fb.h"
#include "gxf.h"
#include "heapblock.h"
#include "iodev.h"
#include "malloc.h"
#include "mcc.h"
#include "memory.h"
#include "nvme.h"
#include "payload.h"
#include "pmgr.h"
#include "smp.h"
#include "string.h"
#include "tunables.h"
#include "types.h"
#include "uart.h"
#include "uartproxy.h"
#include "usb.h"
#include "usb_cdc.h"
#include "utils.h"
#include "wdt.h"
#include "xnuboot.h"

#include "tinf/tinf.h"

#ifndef STAGE1
#include "cpufreq.h"
#include "dapf.h"
#include "hv.h"
#include "hv_sprr.h"
#include "kboot.h"
#include "pcie.h"

#include "minilzlib/minlzma.h"
#endif

#ifdef AURA_WINDOWS
#include "hv/windows/hv_ahci_nvme.h"
#include "hv/windows/hv_secboot.h"
#include "hv/windows/hv_xfer.h"
#include "hv/windows/windows_n1.h"
#endif

void *rust_read_gigalocker(size_t *);
void rust_free_gigalocker(void *, size_t);

_Static_assert(sizeof(struct midr_part_features) == 20, "proxy CPU features ABI changed");

int proxy_process(ProxyRequest *request, ProxyReply *reply)
{
    enum exc_guard_t guard_save = exc_guard;

    reply->opcode = request->opcode;
    reply->status = S_OK;
    reply->retval = 0;
    switch (request->opcode) {
        case P_NOP:
            break;
        case P_EXIT:
            if (request->args[0])
                return request->args[0];
            return 1;
        case P_CALL: {
            generic_func *f = (generic_func *)request->args[0];
            reply->retval = f(request->args[1], request->args[2], request->args[3],
                              request->args[4], request->args[5]);
            break;
        }
        case P_GET_BOOTARGS:
            reply->retval = boot_args_addr;
            break;
        case P_GET_CPU_FEATURES:
            if (request->args[0] == sizeof(struct midr_part_features))
                reply->retval = (u64)cpu_features;
            else {
                printf("size mismatch: sizeof(struct midr_part_features) = %ld != %ld\n",
                       sizeof(struct midr_part_features), request->args[0]);
                reply->retval = 0;
            }
            break;
        case P_GET_BASE:
            reply->retval = (u64)_base;
            break;
        case P_SET_BAUD: {
            int cnt = request->args[1];
            printf("Changing baud rate to %lu...\n", request->args[0]);
            uart_setbaud(request->args[0]);
            while (cnt--) {
                uart_putbyte(request->args[2]);
                uart_putbyte(request->args[2] >> 8);
                uart_putbyte(request->args[2] >> 16);
                uart_putbyte(request->args[2] >> 24);
            }
            break;
        }
        case P_UDELAY:
            udelay(request->args[0]);
            break;
        case P_SET_EXC_GUARD:
            exc_count = 0;
            guard_save = request->args[0];
            break;
        case P_GET_EXC_COUNT:
            reply->retval = exc_count;
            exc_count = 0;
            break;
        case P_EL0_CALL:
            reply->retval = el0_call((void *)request->args[0], request->args[1], request->args[2],
                                     request->args[3], request->args[4]);
            break;
        case P_EL1_CALL:
            reply->retval = el1_call((void *)request->args[0], request->args[1], request->args[2],
                                     request->args[3], request->args[4]);
            break;
        case P_VECTOR:
            if (display_needs_live_receiver()) {
                printf("proxy: raw vector cannot hand over the running DCP\n");
                reply->status = S_ERROR;
                break;
            }
            /* A chainload is not a Linux kboot; clear any stale prepare_dt request. */
            nvme_keep_for_kboot(false);
            // forcefully restore tps6598x IRQs
            usb_hpm_restore_irqs(1);
            iodev_console_flush();
            next_stage.entry = (generic_func *)request->args[0];
            memcpy(next_stage.args, &request->args[1], 5 * sizeof(u64));
            next_stage.restore_logo = true;
            return 1;
#ifndef STAGE1
        case P_GL1_CALL:
            reply->retval = gl1_call((void *)request->args[0], request->args[1], request->args[2],
                                     request->args[3], request->args[4]);
            break;
        case P_GL2_CALL:
            reply->retval = gl2_call((void *)request->args[0], request->args[1], request->args[2],
                                     request->args[3], request->args[4]);
            break;
#endif
        case P_GET_SIMD_STATE:
            get_simd_state((void *)request->args[0]);
            break;
        case P_PUT_SIMD_STATE:
            put_simd_state((void *)request->args[0]);
            break;
        case P_WDT_ARM:
            reply->retval = request->args[0] < 1 || request->args[0] > 178
                                ? -1
                                : wdt_arm_seconds(request->args[0]);
            break;
        case P_WDT_DISABLE:
            wdt_disable();
            break;
        case P_REBOOT:
#ifdef AURA_WINDOWS
            /*
             * D5: the Windows personality resets only through flush_and_reboot(), which closes
             * an NVMe-backed AHCI disk with the controller shutdown first.  Refused while a guest
             * session owns the disk, or after a close that was not confirmed (FAILED) unless
             * args[0] is P_REBOOT_FORCE: then one more shutdown attempt, and the reset even
             * without its confirmation (never a park with no proxy left).
             */
            if (!hv_ahci_nvme_reboot_allowed(request->args[0] == P_REBOOT_FORCE)) {
                reply->status = S_ERROR;
                break;
            }
            if (request->args[0] == P_REBOOT_FORCE)
                hv_ahci_nvme_force_reset();
            flush_and_reboot();
#else
            reboot();
#endif
            break;
        case P_SLEEP:
            cpu_sleep(request->args[0]);
            break;
        case P_EL3_CALL:
            reply->retval = el3_call((void *)request->args[0], request->args[1], request->args[2],
                                     request->args[3], request->args[4]);
            break;
        case P_GET_CHIPID:
            reply->retval = chip_id;
            break;

        case P_WRITE64:
            exc_guard = GUARD_SKIP;
            write64(request->args[0], request->args[1]);
            break;
        case P_WRITE32:
            exc_guard = GUARD_SKIP;
            write32(request->args[0], request->args[1]);
            break;
        case P_WRITE16:
            exc_guard = GUARD_SKIP;
            write16(request->args[0], request->args[1]);
            break;
        case P_WRITE8:
            exc_guard = GUARD_SKIP;
            write8(request->args[0], request->args[1]);
            break;

        case P_READ64:
            exc_guard = GUARD_MARK;
            reply->retval = read64(request->args[0]);
            break;
        case P_READ32:
            exc_guard = GUARD_MARK;
            reply->retval = read32(request->args[0]);
            break;
        case P_READ16:
            exc_guard = GUARD_MARK;
            reply->retval = read16(request->args[0]);
            break;
        case P_READ8:
            exc_guard = GUARD_MARK;
            reply->retval = read8(request->args[0]);
            break;

        case P_SET64:
            exc_guard = GUARD_MARK;
            reply->retval = set64(request->args[0], request->args[1]);
            break;
        case P_SET32:
            exc_guard = GUARD_MARK;
            reply->retval = set32(request->args[0], request->args[1]);
            break;
        case P_SET16:
            exc_guard = GUARD_MARK;
            reply->retval = set16(request->args[0], request->args[1]);
            break;
        case P_SET8:
            exc_guard = GUARD_MARK;
            reply->retval = set8(request->args[0], request->args[1]);
            break;

        case P_CLEAR64:
            exc_guard = GUARD_MARK;
            reply->retval = clear64(request->args[0], request->args[1]);
            break;
        case P_CLEAR32:
            exc_guard = GUARD_MARK;
            reply->retval = clear32(request->args[0], request->args[1]);
            break;
        case P_CLEAR16:
            exc_guard = GUARD_MARK;
            reply->retval = clear16(request->args[0], request->args[1]);
            break;
        case P_CLEAR8:
            exc_guard = GUARD_MARK;
            reply->retval = clear8(request->args[0], request->args[1]);
            break;

        case P_MASK64:
            exc_guard = GUARD_MARK;
            reply->retval = mask64(request->args[0], request->args[1], request->args[2]);
            break;
        case P_MASK32:
            exc_guard = GUARD_MARK;
            reply->retval = mask32(request->args[0], request->args[1], request->args[2]);
            break;
        case P_MASK16:
            exc_guard = GUARD_MARK;
            reply->retval = mask16(request->args[0], request->args[1], request->args[2]);
            break;
        case P_MASK8:
            exc_guard = GUARD_MARK;
            reply->retval = mask8(request->args[0], request->args[1], request->args[2]);
            break;

        case P_WRITEREAD64:
            exc_guard = GUARD_MARK;
            reply->retval = writeread64(request->args[0], request->args[1]);
            break;
        case P_WRITEREAD32:
            exc_guard = GUARD_MARK;
            reply->retval = writeread32(request->args[0], request->args[1]);
            break;
        case P_WRITEREAD16:
            exc_guard = GUARD_MARK;
            reply->retval = writeread16(request->args[0], request->args[1]);
            break;
        case P_WRITEREAD8:
            exc_guard = GUARD_MARK;
            reply->retval = writeread8(request->args[0], request->args[1]);
            break;

        case P_MEMCPY64:
            exc_guard = GUARD_RETURN;
            memcpy64((void *)request->args[0], (void *)request->args[1], request->args[2]);
            break;
        case P_MEMCPY32:
            exc_guard = GUARD_RETURN;
            memcpy32((void *)request->args[0], (void *)request->args[1], request->args[2]);
            break;
        case P_MEMCPY16:
            exc_guard = GUARD_RETURN;
            memcpy16((void *)request->args[0], (void *)request->args[1], request->args[2]);
            break;
        case P_MEMCPY8:
            exc_guard = GUARD_RETURN;
            memcpy8((void *)request->args[0], (void *)request->args[1], request->args[2]);
            break;

        case P_MEMSET64:
            exc_guard = GUARD_RETURN;
            memset64((void *)request->args[0], request->args[1], request->args[2]);
            break;
        case P_MEMSET32:
            exc_guard = GUARD_RETURN;
            memset32((void *)request->args[0], request->args[1], request->args[2]);
            break;
        case P_MEMSET16:
            exc_guard = GUARD_RETURN;
            memset16((void *)request->args[0], request->args[1], request->args[2]);
            break;
        case P_MEMSET8:
            exc_guard = GUARD_RETURN;
            memset8((void *)request->args[0], request->args[1], request->args[2]);
            break;

        case P_IC_IALLUIS:
            ic_ialluis();
            break;
        case P_IC_IALLU:
            ic_iallu();
            break;
        case P_IC_IVAU:
            ic_ivau_range((void *)request->args[0], request->args[1]);
            sysop("dsb sy");
            sysop("isb");
            break;
        case P_DC_IVAC:
            dc_ivac_range((void *)request->args[0], request->args[1]);
            break;
        case P_DC_ISW:
            dc_isw((void *)request->args[0]);
            break;
        case P_DC_CSW:
            dc_csw((void *)request->args[0]);
            break;
        case P_DC_CISW:
            dc_cisw((void *)request->args[0]);
            break;
        case P_DC_ZVA:
            dc_zva_range((void *)request->args[0], request->args[1]);
            break;
        case P_DC_CVAC:
            dc_cvac_range((void *)request->args[0], request->args[1]);
            sysop("dsb sy");
            break;
        case P_DC_CVAU:
            dc_cvau_range((void *)request->args[0], request->args[1]);
            break;
        case P_DC_CIVAC:
            dc_civac_range((void *)request->args[0], request->args[1]);
            break;
        case P_MMU_SHUTDOWN:
        case P_MMU_DISABLE:
            /* With the MMU off, ADT proxy counters use plain loads and stores. That is
             * exclusive only while no secondary (e.g. the HV watchdog) can enter the proxy. */
            if (smp_has_pending_calls()) {
                reply->status = S_ERROR;
                break;
            }
            if (request->opcode == P_MMU_DISABLE)
                reply->retval = mmu_disable();
            else
                mmu_shutdown();
            break;
        case P_MMU_INIT:
            mmu_init();
            break;
        case P_MMU_RESTORE:
            /* Same exclusion as P_MMU_DISABLE for any state without both M and C,
             * and reject transitions out of M+C: callers must use P_MMU_DISABLE so
             * dirty cache lines (e.g. ADT proxy reservations) are cleaned first. */
            if (!sctlr_coherent(request->args[0]) && (smp_has_pending_calls() || mmu_coherent())) {
                reply->status = S_ERROR;
                break;
            }
            mmu_restore(request->args[0]);
            break;
        case P_MMU_INIT_SECONDARY:
            if (mmu_init_secondary(request->args[0]))
                reply->status = S_ERROR;
            break;

#ifndef STAGE1
        case P_XZDEC: {
            uint32_t destlen, srclen;
            destlen = request->args[3];
            srclen = request->args[1];
            if (XzDecode((void *)request->args[0], &srclen, (void *)request->args[2], &destlen))
                reply->retval = destlen;
            else
                reply->retval = ~0L;
            break;
        }
#endif
        case P_GZDEC: {
            unsigned int destlen, srclen;
            destlen = request->args[3];
            srclen = request->args[1];
            size_t ret = tinf_gzip_uncompress((void *)request->args[2], &destlen,
                                              (void *)request->args[0], &srclen);
            if (ret != TINF_OK)
                reply->retval = ret;
            else
                reply->retval = destlen;
            break;
        }

        case P_SMP_START_SECONDARIES:
            if (smp_start_secondaries())
                reply->status = S_ERROR;
            break;
        case P_SMP_STOP_SECONDARIES:
            if (smp_stop_secondaries(request->args[0]))
                reply->status = S_ERROR;
            break;
        case P_SMP_CALL:
            if (smp_call4(request->args[0], (void *)request->args[1], request->args[2],
                          request->args[3], request->args[4], request->args[5]))
                reply->status = S_ERROR;
            break;
        case P_SMP_CALL_SYNC:
            if (smp_call4(request->args[0], (void *)request->args[1], request->args[2],
                          request->args[3], request->args[4], request->args[5]) ||
                smp_wait_timed(request->args[0], &reply->retval, 300000))
                reply->status = S_ERROR;
            break;
        case P_SMP_WAIT:
            if (smp_wait_timed(request->args[0], &reply->retval, 300000))
                reply->status = S_ERROR;
            break;
        case P_SMP_SET_WFE_MODE:
            smp_set_wfe_mode(request->args[0]);
            break;
        case P_SMP_IS_ALIVE:
            reply->retval = smp_is_alive(request->args[0]);
            break;
        case P_SMP_CALL_EL1:
            if (smp_call4(request->args[0], el1_call, request->args[1], request->args[2],
                          request->args[3], request->args[4]))
                reply->status = S_ERROR;
            break;
        case P_SMP_CALL_EL1_SYNC:
            if (smp_call4(request->args[0], el1_call, request->args[1], request->args[2],
                          request->args[3], request->args[4]) ||
                smp_wait_timed(request->args[0], &reply->retval, 300000))
                reply->status = S_ERROR;
            break;
        case P_SMP_CALL_EL0:
            if (smp_call4(request->args[0], el0_call, request->args[1], request->args[2],
                          request->args[3], request->args[4]))
                reply->status = S_ERROR;
            break;
        case P_SMP_CALL_EL0_SYNC:
            if (smp_call4(request->args[0], el0_call, request->args[1], request->args[2],
                          request->args[3], request->args[4]) ||
                smp_wait_timed(request->args[0], &reply->retval, 300000))
                reply->status = S_ERROR;
            break;

        case P_HEAPBLOCK_ALLOC:
            reply->retval = (u64)heapblock_alloc(request->args[0]);
            break;
        case P_HEAPBLOCK_SET_LIMIT:
            heapblock_set_limit((void *)request->args[0]);
            break;
        case P_MALLOC:
            reply->retval = (u64)malloc(request->args[0]);
            break;
        case P_MEMALIGN:
            reply->retval = (u64)memalign(request->args[0], request->args[1]);
            break;
        case P_FREE:
            free((void *)request->args[0]);
            break;

#ifndef STAGE1
        case P_KBOOT_BOOT:
#ifdef SPTM_VIRT
            /* The Linux kboot/DT/GPU/PCIe tree is gated out of SPTM_VIRT builds (see
             * payload.c); an SPTM-virt image never services this proxy command. */
            panic("proxy: P_KBOOT_BOOT is gated out of SPTM_VIRT builds\n");
#else
            if (kboot_boot((void *)request->args[0]) == 0)
                return 1;
            reply->status = S_ERROR; /* refused: the caller sees it */
            nvme_keep_for_kboot(false);
#endif
            break;
        case P_KBOOT_SET_CHOSEN:
            reply->retval = kboot_set_chosen((void *)request->args[0], (void *)request->args[1]);
            break;
        case P_KBOOT_SET_INITRD:
            kboot_set_initrd((void *)request->args[0], request->args[1]);
            break;
        case P_KBOOT_PREPARE_DT:
#ifdef SPTM_VIRT
            panic("proxy: P_KBOOT_PREPARE_DT is gated out of SPTM_VIRT builds\n");
#else
            /* Decided before the tree is built: it describes ANS as running or as powered off. */
            if (nvme_keep_for_kboot(true))
                printf("kboot: keeping this stage's ANS session running for Linux to adopt\n");
            reply->retval = kboot_prepare_dt((void *)request->args[0]);
            if (reply->retval)
                nvme_keep_for_kboot(false);
#endif
            break;
        case P_KBOOT_SET_UBOOT:
            reply->retval = kboot_set_uboot((void *)request->args[0], (void *)request->args[1]);
            break;
        case P_KBOOT_BOOT_STORAGE:
            nvme_keep_for_kboot(false);
            if (payload_boot_storage((const char *)request->args[0]) == 0)
                return 1;
            reply->status = S_ERROR;
            break;
#endif

        case P_PMGR_POWER_ENABLE:
            reply->retval = pmgr_power_enable(request->args[0]);
            break;
        case P_PMGR_POWER_DISABLE:
            reply->retval = pmgr_power_disable(request->args[0]);
            break;
        case P_PMGR_ADT_POWER_ENABLE:
            reply->retval = pmgr_adt_power_enable((const char *)request->args[0]);
            break;
        case P_PMGR_ADT_POWER_DISABLE:
            reply->retval = pmgr_adt_power_disable((const char *)request->args[0]);
            break;
        case P_PMGR_RESET:
            reply->retval = pmgr_reset(request->args[0], (const char *)request->args[1]);
            break;

        case P_IODEV_SET_USAGE:
            iodev_set_usage(request->args[0], request->args[1]);
            break;
        case P_IODEV_CAN_READ:
            reply->retval = iodev_can_read(request->args[0]);
            break;
        case P_IODEV_CAN_WRITE:
            reply->retval = iodev_can_write(request->args[0]);
            break;
        case P_IODEV_READ:
            reply->retval =
                iodev_read(request->args[0], (void *)request->args[1], request->args[2]);
            break;
        case P_IODEV_WRITE:
            reply->retval =
                iodev_write(request->args[0], (void *)request->args[1], request->args[2]);
            break;
        case P_IODEV_WHOAMI:
            reply->retval = uartproxy_iodev;
            break;

        case P_USB_IODEV_VUART_SETUP:
            usb_iodev_vuart_setup(request->args[0]);
            break;

        case P_CDC_SCHEDULE:
            if (request->args[0] > 15000 || request->args[1] || request->args[2] > 0xf ||
                usb_cdc_schedule(request->args[0], request->args[1], request->args[2]))
                reply->status = S_ERROR;
            break;
        case P_CDC_STATUS:
            reply->retval = usb_cdc_status();
            break;

        case P_TUNABLES_APPLY_GLOBAL:
            reply->retval = tunables_apply_global((const char *)request->args[0],
                                                  (const char *)request->args[1]);
            break;
        case P_TUNABLES_APPLY_LOCAL:
            reply->retval = tunables_apply_local((const char *)request->args[0],
                                                 (const char *)request->args[1], request->args[2]);
            break;
        case P_TUNABLES_APPLY_LOCAL_ADDR:
            reply->retval = tunables_apply_local_addr(
                (const char *)request->args[0], (const char *)request->args[1], request->args[2]);
            break;

        case P_DART_INIT:
            reply->retval = (u64)dart_init(request->args[0], request->args[1], request->args[2],
                                           request->args[3]);
            if (dart_has_failed((dart_dev_t *)reply->retval))
                reply->status = S_ERROR;
            break;
        case P_DART_SHUTDOWN:
            /* A failed shutdown keeps the domain: the client must keep its memory too. */
            if (!dart_shutdown_checked((dart_dev_t *)request->args[0]))
                reply->status = S_ERROR;
            break;
        case P_DART_MAP:
            reply->retval = dart_map((dart_dev_t *)request->args[0], request->args[1],
                                     (void *)request->args[2], request->args[3]);
            if (reply->retval)
                reply->status = S_ERROR;
            break;
        case P_DART_UNMAP:
            if (!dart_unmap_checked((dart_dev_t *)request->args[0], request->args[1],
                                    request->args[2]))
                reply->status = S_ERROR;
            break;

#ifndef STAGE1
        case P_HV_INIT:
            if (hv_init())
                reply->status = S_ERROR;
            break;
        case P_HV_MAP:
#ifdef AURA_WINDOWS
            /* A refused mapping (T8152 stage-2 policy) must not look like success to the host. */
            if (hv_map(request->args[0], request->args[1], request->args[2], request->args[3]) < 0)
                reply->status = S_ERROR;
#else
            hv_map(request->args[0], request->args[1], request->args[2], request->args[3]);
#endif
            break;
        case P_HV_START:
#ifdef AURA_WINDOWS
        {
            int result = hv_start((void *)request->args[0], &request->args[1]);
            if (result < 0)
                reply->status = S_ERROR;
            else
                reply->retval = result;
        }
#else
            if (hv_start((void *)request->args[0], &request->args[1]))
                reply->status = S_ERROR;
#endif
        break;
        case P_HV_TRANSLATE:
            reply->retval = hv_translate(request->args[0], request->args[1], request->args[2],
                                         (void *)request->args[3]);
            break;
        case P_HV_PT_WALK:
            reply->retval = hv_pt_walk(request->args[0]);
            break;
        case P_HV_MAP_VUART:
            hv_map_vuart(request->args[0], request->args[1], request->args[2]);
            break;
        case P_HV_MAP_VIRTIO:
            hv_map_virtio(request->args[0], (void *)request->args[1]);
            break;
        case P_VIRTIO_PUT_BUFFER:
            virtio_put_buffer(request->args[0], request->args[1], request->args[2],
                              request->args[3]);
            break;
        case P_HV_TRACE_IRQ:
            reply->retval = hv_trace_irq(request->args[0], request->args[1], request->args[2],
                                         request->args[3]);
            break;
        case P_HV_WDT_START:
            if (hv_wdt_start(request->args[0]))
                reply->status = S_ERROR;
            break;
        case P_HV_START_SECONDARY:
            if (hv_start_secondary(request->args[0], (void *)request->args[1], &request->args[2]))
                reply->status = S_ERROR;
            break;
        case P_HV_SWITCH_CPU:
            reply->retval = hv_switch_cpu(request->args[0]);
            break;
        case P_HV_SET_TIME_STEALING:
            hv_set_time_stealing(request->args[0], request->args[1]);
            break;
        case P_HV_PIN_CPU:
            hv_pin_cpu(request->args[0]);
            break;
        case P_HV_WRITE_HCR:
            hv_write_hcr(request->args[0]);
            break;
        case P_HV_EXIT_CPU:
            hv_exit_cpu(request->args[0]);
            break;
        case P_HV_ADD_TIME:
            hv_add_time(request->args[0]);
            break;
        case P_HV_SPRR_SET_ACTIVE:
            hv_sprr_set_active(request->args[0]);
            break;
#endif
        case P_HV_WINDOWS_CAPS:
            /* Read-only personality/ABI probe; never initializes hardware. */
#ifdef AURA_WINDOWS
            /* Bit 13 (0x2000): HvXfer bulk channel, P_HV_MAP_XFER.
             * Bit 14 (0x4000): explicit J813 E boot state, P_HV_WINDOWS_ECPU_BOOT_STATE.
             * Bit 15 (0x8000): hardware TSO enable via HV_WINDOWS_TSO.
             * The T8152 carrier rules are P_HV_WINDOWS_CAPS2 bits 8-12. */
            reply->retval = 0x4157494e0001ffffULL;
#else
            reply->retval = 0;
#endif
            break;
        case P_HV_WINDOWS_CONFIG:
#ifdef AURA_WINDOWS
            reply->retval = hv_windows_configure(request->args[0]);
#else
            reply->retval = -1;
#endif
            break;
#ifdef AURA_WINDOWS
        /* Not handled by the default image: hosts only send it after capability bit 14. */
        case P_HV_WINDOWS_ECPU_BOOT_STATE:
            reply->retval = hv_windows_configure_ecpu(request->args[0], request->args[1]);
            break;
#endif
        case P_HV_WINDOWS_HEAP_HIGH_WATER:
#ifdef AURA_WINDOWS
            /* Unlike heapblock_alloc(0), this query does not align or advance the heap. */
            reply->retval = heapblock_high_water();
#else
            reply->retval = -1;
#endif
            break;
        case P_HV_WINDOWS_GUEST_RAM:
#ifdef AURA_WINDOWS
            reply->retval =
                hv_t8152_set_guest_ram(request->args[0], request->args[1], request->args[2]);
#else
            reply->retval = -1;
#endif
            break;
        case P_HV_WINDOWS_GPU_T6000_HANDOFF:
#ifdef AURA_WINDOWS
        {
            extern int kboot_gpu_windows_t6000(void);
            reply->retval = (u64)(s64)kboot_gpu_windows_t6000();
        }
#else
            reply->retval = -1;
#endif
            break;
        case P_HV_WINDOWS_CAPS2:
            /*
             * Read-only.  'AWI2' and feature bits, so P_HV_WINDOWS_CAPS keeps its ABI 1 value
             * (its free bit 5 means the N1 handoff to every older launcher).  Bit 0: the D1
             * AHCI RAM-store disk (hv_ahci.c, P_HV_WINDOWS_AHCI, configure flag BIT(19)).
             * Bit 1: D4 USB passthrough v1 (hv_usb.c, P_HV_WINDOWS_USB, configure BIT(20)).
             * Bit 2: G0 GPU admission and logging hooks (hv_gpu.c, P_HV_WINDOWS_GPU).
             * Bit 3: I0 input v1 (hv_input.c, P_HV_WINDOWS_INPUT, configure BIT(21)).
             * Bit 4: G1 GPU power-on, boot marker and mediated forwarding (hv_gpu.c POWER,
             * PROBE, STOP); the recipe itself may be absent (STATUS HV_GPU_S_POWER_RECIPE).
             * Bit 5: D5 AHCI disk on an NVMe partition (hv_ahci_nvme.c; P_HV_WINDOWS_AHCI ops
             * 5-8, NVMe closed on every exit).
             * Bit 6: G2 guards, grants and the UAT audit (hv_gpu.c G2); the private G2 recipe may
             * be absent (STATUS HV_GPU_S_G2_RECIPE).  An earlier build had G2 on bit 5.
             * Bit 7: G6-S scanout service v1 (hv_scanout.c, P_HV_WINDOWS_SCANOUT, configure
             * BIT(22)).
             * Bits 8-12: the T8152 carrier rules (hv_ahci.h HV_WINDOWS_CAPS2_T8152_*): stage-2
             * policy, 12 live CPUs, guest WFE and code placement, ACTLR_EL12, trapped ICC_*.
             * Every bit has one meaning: tests/python/test_windows_t8152_caps2.py.
             */
#ifdef AURA_WINDOWS
            reply->retval = HV_WINDOWS_CAPS2_MAGIC | HV_WINDOWS_CAPS2_AHCI | HV_WINDOWS_CAPS2_USB |
                            HV_WINDOWS_CAPS2_GPU | HV_WINDOWS_CAPS2_INPUT |
                            HV_WINDOWS_CAPS2_GPU_PROBE | HV_WINDOWS_CAPS2_AHCI_NVME |
                            HV_WINDOWS_CAPS2_GPU_G2 | HV_WINDOWS_CAPS2_SCANOUT |
                            HV_WINDOWS_CAPS2_T8152_POLICY | HV_WINDOWS_CAPS2_T8152_LIVE_CPUS |
                            HV_WINDOWS_CAPS2_T8152_WFE_PLACEMENT |
                            HV_WINDOWS_CAPS2_T8152_ACTLR_ARCH | HV_WINDOWS_CAPS2_T8152_GIC_TRAPALL |
                            HV_WINDOWS_CAPS2_NESTED_EL2;
#else
            reply->retval = 0;
#endif
            break;
        case P_HV_WINDOWS_AHCI:
#ifdef AURA_WINDOWS
            reply->retval = hv_ahci_proxy(request->args[0], request->args[1], request->args[2],
                                          request->args[3], request->args[4]);
#else
            reply->retval = -1;
#endif
            break;
        case P_HV_WINDOWS_USB:
#ifdef AURA_WINDOWS
            reply->retval = hv_usb_proxy(request->args[0], request->args[1], request->args[2]);
#else
            reply->retval = -1;
#endif
            break;
        case P_HV_WINDOWS_GPU:
#ifdef AURA_WINDOWS
            reply->retval = hv_gpu_proxy(request->args[0], request->args[1], request->args[2]);
#else
            reply->retval = -1;
#endif
            break;
        case P_HV_WINDOWS_INPUT:
#ifdef AURA_WINDOWS
            reply->retval = hv_input_proxy(request->args[0], request->args[1], request->args[2],
                                           request->args[3]);
#else
            reply->retval = -1;
#endif
            break;
        case P_HV_WINDOWS_SCANOUT:
#ifdef AURA_WINDOWS
            reply->retval = hv_scanout_proxy(request->args[0], request->args[1], request->args[2],
                                             request->args[3]);
#else
            reply->retval = -1;
#endif
            break;
        case P_HV_WINDOWS_TICK_CPU:
            /*
             * SError A/B (windows-m6/SERROR-INVESTIGATION.md): the CPU that runs hv_tick() once
             * it is in the guest; -1 = the boot CPU (the default).  Before entry only.
             */
#ifdef AURA_WINDOWS
            reply->retval = hv_windows_set_tick_cpu(request->args[0]);
#else
            reply->retval = -1;
#endif
            break;
        case P_HV_WINDOWS_N1_ACQUIRE:
        case P_HV_WINDOWS_N1_PREPARE:
#ifdef AURA_WINDOWS
        {
            int result = request->opcode == P_HV_WINDOWS_N1_ACQUIRE
                             ? hv_windows_n1_acquire((void *)request->args[0], request->args[1])
                             : hv_windows_n1_prepare((void *)request->args[0], request->args[1]);
            /* On J804 (T8152), -1 means N1 failed cleanly with PERST held so Windows can
             * continue booting without N1; only -2 (unproved drain) quarantines T8152.
             * J813 (T8142) preserves strict quarantine on any failure. */
            if (result && (chip_id != T8152 || result == -2))
                hv_windows_quarantine();
            reply->retval = result;
        }
#else
            reply->retval = -1;
#endif
            break;

        case P_FB_INIT:
            fb_init(request->args[0]);
            break;
        case P_FB_SHUTDOWN:
            fb_shutdown(request->args[0]);
            break;
        case P_FB_BLIT:
            // HACK: Running out of args, stash pix fmt in high bits of stride...
            fb_blit(request->args[0], request->args[1], request->args[2], request->args[3],
                    (void *)request->args[4], (u32)request->args[5], request->args[5] >> 32);
            break;
        case P_FB_UNBLIT:
            fb_unblit(request->args[0], request->args[1], request->args[2], request->args[3],
                      (void *)request->args[4], request->args[5]);
            break;
        case P_FB_FILL:
            fb_fill(request->args[0], request->args[1], request->args[2], request->args[3],
                    int2rgb(request->args[4]));
            break;
        case P_FB_CLEAR:
            fb_clear(int2rgb(request->args[0]));
            break;
        case P_FB_DISPLAY_LOGO:
            fb_display_logo();
            break;
        case P_FB_RESTORE_LOGO:
            fb_restore_logo();
            break;
        case P_FB_IMPROVE_LOGO:
            fb_improve_logo();
            break;

#ifndef STAGE1
        case P_PCIE_INIT:
            reply->retval = pcie_init();
            break;
        case P_PCIE_SHUTDOWN:
            reply->retval = pcie_shutdown();
            break;
#endif

        case P_NVME_INIT:
        case P_NVME_SHUTDOWN:
        case P_NVME_READ:
        case P_NVME_FLUSH:
#ifdef AURA_WINDOWS
            /* D5: while the AHCI backend owns the controller, the proxy may not drive it. */
            if (hv_ahci_nvme_owns_controller()) {
                printf("NVMe proxy op refused: the Windows AHCI disk owns the controller (DETACH "
                       "it first)\n");
                reply->status = S_ERROR;
                break;
            }
#endif
            if (request->opcode == P_NVME_INIT) {
                nvme_keep_for_kboot(false);
                reply->retval = nvme_init();
            } else if (request->opcode == P_NVME_SHUTDOWN) {
                nvme_keep_for_kboot(false);
                if (!nvme_shutdown())
                    reply->status = S_ERROR;
            } else if (request->opcode == P_NVME_READ) {
                reply->retval =
                    nvme_read(request->args[0], request->args[1], (void *)request->args[2]);
            } else {
                reply->retval = nvme_flush(request->args[0]);
            }
            break;

        case P_MCC_GET_CARVEOUTS:
            reply->retval = (u64)mcc_carveouts;
            break;

        case P_DISPLAY_INIT:
            reply->retval = display_init();
            break;
        case P_DISPLAY_CONFIGURE:
            reply->retval = display_configure((char *)request->args[0]);
            break;
        case P_DISPLAY_SHUTDOWN:
            reply->retval = display_shutdown(request->args[0]);
            break;
        case P_DISPLAY_START_DCP:
            display_start_dcp();
            break;
        case P_DISPLAY_IS_EXTERNAL:
            reply->retval = display_is_external;
            break;

#ifndef STAGE1
        case P_DAPF_INIT_ALL:
            reply->retval = dapf_init_all();
            break;
        case P_DAPF_INIT:
            reply->retval = dapf_init((const char *)request->args[0], request->args[1]);
            break;

        case P_CPUFREQ_INIT:
#ifdef AURA_WINDOWS
            if (hv_windows_cpufreq_owned()) {
                reply->retval = -1;
                break;
            }
#endif
            reply->retval = cpufreq_init();
            break;
        case P_CPUFREQ_GET_CLUSTER_HZ:
            reply->retval =
                request->args[0] > UINT32_MAX ? 0 : cpufreq_get_cluster_hz(request->args[0]);
            break;
        case P_CPUFREQ_SET_CLUSTER_PSTATE:
#ifdef AURA_WINDOWS
            if (hv_windows_cpufreq_owned()) {
                reply->retval = -1;
                break;
            }
#endif
            reply->retval = request->args[0] > UINT32_MAX || request->args[1] > UINT32_MAX
                                ? -1
                                : cpufreq_set_cluster_pstate(request->args[0], request->args[1]);
            break;
#endif

        case P_READ_GIGALOCKER: {
            size_t size = 0;
            void *data = rust_read_gigalocker(&size);
            size_t *cmd_buf = (size_t *)request->args[0];
            cmd_buf[0] = (size_t)data;
            cmd_buf[1] = size;
            reply->retval = size == 0 ? -1 : 0;
            break;
        }
        case P_FREE_GIGALOCKER: {
            size_t *cmd_buf = (size_t *)request->args[0];
            rust_free_gigalocker((void *)cmd_buf[0], cmd_buf[1]);
            break;
        }

#ifdef AURA_WINDOWS
        case P_HV_MAP_XFER:
            /* Doorbell base, Aura-owned window base and size. The window comes
             * from the proxy heap, which the guest's memory map never covers;
             * hv_map_xfer() refuses anything it would have to replace. */
            reply->retval = hv_map_xfer(request->args[0], request->args[1], request->args[2]);
            break;
        case P_HV_WINDOWS_SECBOOT_PREPARE:
            reply->retval = hv_windows_secboot_proxy_prepare(request->args[0], request->args[1],
                                                             request->args[2], request->args[3]);
            break;
#endif

        default:
            reply->status = S_BADCMD;
            break;
    }
    sysop("dsb sy");
    sysop("isb");
    exc_guard = guard_save;
    return 0;
}
