/* SPDX-License-Identifier: MIT */
/* Host ASan/UBSan regression test for src/rtkit.c handshake, map, buffer, and free bounds. */

#include <assert.h>
#include <stdarg.h>
#include <stdio.h>

#include "rtkit.c"

/* Mock globals required by stubs.h */
void *adt;
u32 chip_id = 0x8103;
uint64_t ram_base = 0;
u64 mem_size_actual = 0;

struct asc_dev {
    int dummy;
};
struct sart_dev {
    int dummy;
};

static struct asc_message rx_msgs[32];
static size_t rx_head, rx_tail;
static int rx_reads;
static bool fail_asc_send;
static int sart_add_calls;
static int sart_remove_calls;
static int sart_live_entries;
static void *sart_fail_remove_ptr;
static bool expire_timeouts;

static void reset_mocks(void)
{
    rx_head = rx_tail = 0;
    rx_reads = 0;
    fail_asc_send = false;
    sart_add_calls = 0;
    sart_remove_calls = 0;
    sart_live_entries = 0;
    sart_fail_remove_ptr = NULL;
    expire_timeouts = false;
}

static void push_asc_rx(u32 ep, u64 msg0)
{
    assert(rx_tail < ARRAY_SIZE(rx_msgs));
    rx_msgs[rx_tail].msg1 = ep;
    rx_msgs[rx_tail].msg0 = msg0;
    rx_tail++;
}

int debug_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int r = vfprintf(stderr, fmt, ap);
    va_end(ap);
    return r;
}

void udelay(u32 usec)
{
    (void)usec;
}

u64 timeout_calculate(u32 usec)
{
    return usec;
}

bool timeout_expired(u64 timeout)
{
    return expire_timeouts && timeout != 0;
}

int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    (void)path;
    return -1;
}

bool adt_is_compatible(const void *a, int node, const char *compat)
{
    (void)a;
    (void)node;
    (void)compat;
    return false;
}

void *memalign(size_t align, size_t size)
{
    void *p = NULL;
    if (!size)
        return NULL;
    if (posix_memalign(&p, align, size) != 0)
        return NULL;
    return p;
}

int asc_get_iop_node(asc_dev_t *asc)
{
    (void)asc;
    return -1;
}

bool asc_is_v8(asc_dev_t *asc)
{
    (void)asc;
    return false;
}

void asc_cpu_start(asc_dev_t *asc)
{
    (void)asc;
}

void asc_cpu_stop(asc_dev_t *asc)
{
    (void)asc;
}

bool asc_cpu_running(asc_dev_t *asc)
{
    (void)asc;
    return true;
}

bool asc_cpu_idle(asc_dev_t *asc)
{
    (void)asc;
    return true;
}

void asc_i2a_enable(asc_dev_t *asc, bool on)
{
    (void)asc;
    (void)on;
}

bool asc_can_recv(asc_dev_t *asc)
{
    (void)asc;
    return rx_head < rx_tail;
}

bool asc_recv(asc_dev_t *asc, struct asc_message *msg)
{
    (void)asc;
    if (rx_head >= rx_tail)
        return false;
    *msg = rx_msgs[rx_head++];
    rx_reads++;
    return true;
}

bool asc_recv_timeout(asc_dev_t *asc, struct asc_message *msg, u32 delay_usec)
{
    (void)delay_usec;
    return asc_recv(asc, msg);
}

bool asc_send(asc_dev_t *asc, const struct asc_message *msg)
{
    (void)asc;
    (void)msg;
    return !fail_asc_send;
}

bool dart_has_failed(dart_dev_t *dart)
{
    (void)dart;
    return false;
}

int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len)
{
    (void)dart;
    (void)iova;
    (void)bfr;
    (void)len;
    return -1;
}

bool dart_unmap_checked(dart_dev_t *dart, uintptr_t iova, size_t len)
{
    (void)dart;
    (void)iova;
    (void)len;
    return false;
}

void *dart_translate_range(dart_dev_t *dart, uintptr_t iova, size_t len)
{
    (void)dart;
    (void)iova;
    (void)len;
    return NULL;
}

void *dart_translate_silent(dart_dev_t *dart, uintptr_t iova)
{
    (void)dart;
    (void)iova;
    return NULL;
}

u64 dart_iova_mask(dart_dev_t *dart)
{
    (void)dart;
    return ~0UL;
}

void dc_civac_range(void *addr, size_t length)
{
    (void)addr;
    (void)length;
}

void dc_cvac_range(void *addr, size_t length)
{
    (void)addr;
    (void)length;
}

u64 iova_alloc(iova_domain_t *iovad, size_t sz)
{
    (void)iovad;
    (void)sz;
    return 0;
}

void iova_free(iova_domain_t *iovad, u64 addr, size_t sz)
{
    (void)iovad;
    (void)addr;
    (void)sz;
}

bool sart_add_allowed_region(sart_dev_t *sart, void *paddr, size_t sz)
{
    (void)sart;
    (void)paddr;
    sart_add_calls++;
    if (!sz || (sz & 0xfff))
        return false;
    sart_live_entries++;
    return true;
}

bool sart_remove_allowed_region(sart_dev_t *sart, void *paddr, size_t sz)
{
    (void)sart;
    (void)sz;
    sart_remove_calls++;
    if (sart_fail_remove_ptr && paddr == sart_fail_remove_ptr)
        return false;
    sart_live_entries--;
    return true;
}

bool sart_covers(sart_dev_t *sart, u64 paddr, size_t sz)
{
    (void)sart;
    (void)paddr;
    (void)sz;
    return false;
}

static void test_hello_inverted_version_range(void)
{
    struct asc_dev asc = {0};
    struct sart_dev sart = {0};

    reset_mocks();
    rtkit_dev_t *rtk = rtkit_init("test", &asc, NULL, NULL, &sart, false);
    assert(rtk);

    /* min_ver=12, max_ver=11 is an inverted/empty range and must be rejected. */
    u64 hello = FIELD_PREP(MGMT_TYPE, MGMT_MSG_HELLO) |
                FIELD_PREP(MGMT_MSG_HELLO_MINVER, 12) |
                FIELD_PREP(MGMT_MSG_HELLO_MAXVER, 11);
    push_asc_rx(RTKIT_EP_MGMT, hello);

    if (rtkit_boot(rtk)) {
        fprintf(stderr, "FAIL: rtkit_boot accepted inverted HELLO range [12, 11]\n");
        exit(1);
    }
    if (rtk->version != 0) {
        fprintf(stderr, "FAIL: rtkit_boot negotiated version %d from inverted HELLO [12, 11]\n",
                rtk->version);
        exit(1);
    }

    rtkit_free(rtk);
}

static void test_unbounded_epmap_loop(void)
{
    struct asc_dev asc = {0};
    struct sart_dev sart = {0};

    reset_mocks();
    rtkit_dev_t *rtk = rtkit_init("test", &asc, NULL, NULL, &sart, false);
    assert(rtk);

    u64 hello = FIELD_PREP(MGMT_TYPE, MGMT_MSG_HELLO) |
                FIELD_PREP(MGMT_MSG_HELLO_MINVER, 11) |
                FIELD_PREP(MGMT_MSG_HELLO_MAXVER, 12);
    push_asc_rx(RTKIT_EP_MGMT, hello);

    /* Push 16 EPMAP chunks without MGMT_MSG_EPMAP_DONE; must abort after 8 chunks. */
    for (int i = 0; i < 16; i++) {
        u64 epmap = FIELD_PREP(MGMT_TYPE, MGMT_MSG_EPMAP) |
                    FIELD_PREP(MGMT_MSG_EPMAP_BASE, i & 7) |
                    FIELD_PREP(MGMT_MSG_EPMAP_BITMAP, 1);
        push_asc_rx(RTKIT_EP_MGMT, epmap);
    }

    if (rtkit_boot(rtk)) {
        fprintf(stderr, "FAIL: rtkit_boot succeeded without EPMAP_DONE\n");
        exit(1);
    }
    /* 1 HELLO + at most 8 EPMAP reads = 9 total reads. */
    if (rx_reads > 9) {
        fprintf(stderr, "FAIL: EPMAP loop read %d messages without bounding to 8 chunks\n",
                rx_reads - 1);
        exit(1);
    }

    rtkit_free(rtk);
}

static void test_buffer_request_duplicate_zero_and_send_fail(void)
{
    struct asc_dev asc = {0};
    struct sart_dev sart = {0};
    struct rtkit_message msg;

    /* 1. Zero-size buffer request on non-window IOP logs and continues without allocating */
    reset_mocks();
    rtkit_dev_t *rtk = rtkit_init("test", &asc, NULL, NULL, &sart, false);
    assert(rtk);
    msg.ep = RTKIT_EP_SYSLOG;
    msg.msg = FIELD_PREP(MGMT_TYPE, MSG_BUFFER_REQUEST) |
              FIELD_PREP(MSG_BUFFER_REQUEST_SIZE, 0);
    if (!rtkit_handle_buffer_request(rtk, &msg, &rtk->syslog_bfr) || rtk->syslog_bfr.bfr != NULL ||
        sart_add_calls != 0) {
        fprintf(stderr, "FAIL: non-window zero-size request mishandled\n");
        exit(1);
    }

    /* 2. Valid request followed by duplicate on non-window IOP preserves existing buffer */
    msg.msg = FIELD_PREP(MGMT_TYPE, MSG_BUFFER_REQUEST) |
              FIELD_PREP(MSG_BUFFER_REQUEST_SIZE, 4);
    assert(rtkit_handle_buffer_request(rtk, &msg, &rtk->syslog_bfr));
    void *first_bfr = rtk->syslog_bfr.bfr;
    assert(first_bfr != NULL && sart_live_entries == 1 && sart_add_calls == 1);

    if (!rtkit_handle_buffer_request(rtk, &msg, &rtk->syslog_bfr)) {
        fprintf(stderr, "FAIL: non-window duplicate request aborted session\n");
        exit(1);
    }
    if (rtk->syslog_bfr.bfr != first_bfr || sart_live_entries != 1 || sart_add_calls != 1) {
        fprintf(stderr, "FAIL: duplicate buffer request clobbered or reallocated existing buffer\n");
        exit(1);
    }

    /* 3. Window IOPs (phys_window_size != 0) still reject zero-size and duplicate requests */
    rtk->phys_window_size = 0x100000;
    msg.msg = FIELD_PREP(MGMT_TYPE, MSG_BUFFER_REQUEST) |
              FIELD_PREP(MSG_BUFFER_REQUEST_SIZE, 0);
    if (rtkit_handle_buffer_request(rtk, &msg, &rtk->crashlog_bfr)) {
        fprintf(stderr, "FAIL: phys_window_size IOP accepted zero-size request\n");
        exit(1);
    }
    msg.msg = FIELD_PREP(MGMT_TYPE, MSG_BUFFER_REQUEST) |
              FIELD_PREP(MSG_BUFFER_REQUEST_SIZE, 4);
    if (rtkit_handle_buffer_request(rtk, &msg, &rtk->syslog_bfr)) {
        fprintf(stderr, "FAIL: phys_window_size IOP accepted duplicate request\n");
        exit(1);
    }
    rtk->phys_window_size = 0;

    /* 4. Failed asc_send must free and unmap the newly allocated buffer */
    fail_asc_send = true;
    msg.ep = RTKIT_EP_IOREPORT;
    msg.msg = FIELD_PREP(MGMT_TYPE, MSG_BUFFER_REQUEST) |
              FIELD_PREP(MSG_BUFFER_REQUEST_SIZE, 4);
    if (rtkit_handle_buffer_request(rtk, &msg, &rtk->ioreport_bfr)) {
        fprintf(stderr, "FAIL: rtkit_handle_buffer_request succeeded when asc_send failed\n");
        exit(1);
    }
    if (rtk->ioreport_bfr.bfr != NULL || sart_live_entries != 1 || sart_remove_calls != 1) {
        fprintf(stderr, "FAIL: failed asc_send leaked ioreport buffer (bfr=%p live=%d rem=%d)\n",
                rtk->ioreport_bfr.bfr, sart_live_entries, sart_remove_calls);
        exit(1);
    }

    rtkit_free(rtk);
    assert(sart_live_entries == 0 && sart_remove_calls == 2);
}

static void test_rtkit_map_zero_and_overflow(void)
{
    struct asc_dev asc = {0};
    struct sart_dev sart = {0};
    u64 dva = 0;
    u8 dummy_buf[64];

    reset_mocks();
    rtkit_dev_t *rtk = rtkit_init("test", &asc, NULL, NULL, &sart, false);
    assert(rtk);

    if (rtkit_map(rtk, dummy_buf, 0, &dva) || sart_add_calls != 0) {
        fprintf(stderr, "FAIL: rtkit_map did not reject sz == 0 upfront\n");
        exit(1);
    }
    if (rtkit_map(rtk, dummy_buf, SIZE_MAX - 100, &dva) || sart_add_calls != 0) {
        fprintf(stderr, "FAIL: rtkit_map did not reject overflow sz upfront\n");
        exit(1);
    }

    rtkit_free(rtk);
}

static void test_rtkit_free_null_and_partial_unmap(void)
{
    struct asc_dev asc = {0};
    struct sart_dev sart = {0};

    reset_mocks();

    /* 1. rtkit_free(NULL) must be a safe no-op */
    rtkit_free(NULL);

    /* 2. Failure to unmap syslog_bfr must still unmap & free ioreport_bfr */
    rtkit_dev_t *rtk = rtkit_init("test", &asc, NULL, NULL, &sart, false);
    assert(rtk);
    assert(rtkit_alloc_buffer(rtk, &rtk->syslog_bfr, SZ_16K));
    assert(rtkit_alloc_buffer(rtk, &rtk->ioreport_bfr, SZ_16K));
    assert(sart_live_entries == 2);

    sart_fail_remove_ptr = rtk->syslog_bfr.bfr;
    rtkit_free(rtk);

    if (rtk->ioreport_bfr.bfr != NULL || sart_live_entries != 1 || sart_remove_calls != 2) {
        fprintf(stderr,
                "FAIL: rtkit_free short-circuited and skipped freeing ioreport_bfr (live=%d rem=%d)\n",
                sart_live_entries, sart_remove_calls);
        exit(1);
    }
    /* syslog_bfr and rtk are kept until syslog_bfr can be unmapped */
    assert(rtk->syslog_bfr.bfr != NULL);

    /* Now allow syslog_bfr unmap and finish freeing cleanly for LSan. */
    sart_fail_remove_ptr = NULL;
    rtkit_free(rtk);
    assert(sart_live_entries == 0);
}

static void test_rtkit_boot_times_out_on_silent_power(void)
{
    struct asc_dev asc = {0};

    reset_mocks();
    expire_timeouts = true;

    rtkit_dev_t *rtk = rtkit_init("test", &asc, NULL, NULL, NULL, false);
    assert(rtk);

    u64 hello = FIELD_PREP(MGMT_TYPE, MGMT_MSG_HELLO) |
                FIELD_PREP(MGMT_MSG_HELLO_MINVER, 11) |
                FIELD_PREP(MGMT_MSG_HELLO_MAXVER, 12);
    u64 epmap = FIELD_PREP(MGMT_TYPE, MGMT_MSG_EPMAP) |
                FIELD_PREP(MGMT_MSG_EPMAP_BASE, 0) |
                FIELD_PREP(MGMT_MSG_EPMAP_BITMAP, 1) | MGMT_MSG_EPMAP_DONE;
    push_asc_rx(RTKIT_EP_MGMT, hello);
    push_asc_rx(RTKIT_EP_MGMT, epmap);

    /* IOP never reports power-on: rtkit_boot() must time out instead of hanging forever. */
    if (rtkit_boot(rtk)) {
        fprintf(stderr, "FAIL: rtkit_boot succeeded without IOP power report\n");
        exit(1);
    }

    rtkit_free(rtk);
}

int main(void)
{
    test_hello_inverted_version_range();
    test_unbounded_epmap_loop();
    test_buffer_request_duplicate_zero_and_send_fail();
    test_rtkit_map_zero_and_overflow();
    test_rtkit_free_null_and_partial_unmap();
    test_rtkit_boot_times_out_on_silent_power();
    printf("rtkit_bounds_host: all checks passed\n");
    return 0;
}
