/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "fb.h"
#include "assert.h"
#include "iodev.h"
#include "malloc.h"
#include "memory.h"
#include "payload.h"
#include "string.h"
#include "types.h"
#include "utils.h"
#include "xnuboot.h"

#include "tinf/tinf.h"

#define FB_DEPTH_MASK 0xff

fb_t fb;

struct image {
    u32 *ptr;
    u32 width;
    u32 height;
};

static struct {
    struct {
        u8 *ptr;
        u32 width;
        u32 height;
    } font;

    struct {
        u32 row;
        u32 col;

        u32 max_row;
        u32 max_col;
    } cursor;

    struct {
        u32 rows;
        u32 cols;
    } margin;

    bool initialized;
    bool active;
    bool cleared;
    bool dirty;
    bool logo_displayed;
    u32 used_rows;
} console;

/* The built-in logos come from data/$(BUILTIN_LOGO)_*.bin, see the Makefile */
#define LOGO_GZ_START_(name, size) _binary_build_##name##_##size##_bin_gz_start
#define LOGO_GZ_START(name, size)  LOGO_GZ_START_(name, size)
#define LOGO_GZ_END_(name, size)   _binary_build_##name##_##size##_bin_gz_end
#define LOGO_GZ_END(name, size)    LOGO_GZ_END_(name, size)

extern u8 LOGO_GZ_START(BUILTIN_LOGO, 48)[], LOGO_GZ_END(BUILTIN_LOGO, 48)[];
extern u8 LOGO_GZ_START(BUILTIN_LOGO, 128)[], LOGO_GZ_END(BUILTIN_LOGO, 128)[];
extern u8 LOGO_GZ_START(BUILTIN_LOGO, 256)[], LOGO_GZ_END(BUILTIN_LOGO, 256)[];

extern u8 _binary_build_font_bin_start[];
extern u8 _binary_build_font_retina_bin_start[];

/*
 * The built-in boot logos are linked gzip-compressed (see the Makefile) and inflated the first
 * time one is used. The 128 and 256 px logos inflate into the heap: a raw Stage 1 carries its
 * .bss in the file, and T6000 iBoot (13.5 stub firmware) refuses a Stage 1 of 4.39 MB. The
 * 48 px logo stays in .bss as the fallback when the heap cannot hold a larger one.
 */
struct builtin_logo {
    struct image img;
    const u8 *gz, *gz_end;
    bool inflated;
};

static u32 logo_48_px[48 * 48] ALIGNED(64);

static struct builtin_logo logo_48 = {
    {logo_48_px, 48, 48},
    LOGO_GZ_START(BUILTIN_LOGO, 48),
    LOGO_GZ_END(BUILTIN_LOGO, 48),
    false,
};

static struct builtin_logo logo_128 = {
    {NULL, 128, 128},
    LOGO_GZ_START(BUILTIN_LOGO, 128),
    LOGO_GZ_END(BUILTIN_LOGO, 128),
    false,
};

static struct builtin_logo logo_256 = {
    {NULL, 256, 256},
    LOGO_GZ_START(BUILTIN_LOGO, 256),
    LOGO_GZ_END(BUILTIN_LOGO, 256),
    false,
};

/* The logo's pixels, inflated once. A logo that does not inflate to its exact size stays blank. */
static const struct image *builtin_logo(struct builtin_logo *l)
{
    unsigned int size = l->img.width * l->img.height * 4;
    unsigned int len = size;
    unsigned int gz_len = l->gz_end - l->gz;

    if (l->inflated)
        return &l->img;
    if (!l->img.ptr) {
        l->img.ptr = memalign(64, size);
        if (!l->img.ptr) {
            printf("fb: no memory for the %ux%u logo, using the 48x48 one\n", l->img.width,
                   l->img.height);
            return builtin_logo(&logo_48);
        }
    }
    l->inflated = true;
    if (tinf_gzip_uncompress(l->img.ptr, &len, l->gz, &gz_len) != TINF_OK || len != size) {
        printf("fb: built-in %ux%u logo did not inflate, left blank\n", l->img.width,
               l->img.height);
        memset(l->img.ptr, 0, size);
    }
    return &l->img;
}

struct image custom_logo = {};

const struct image *logo;
struct image orig_logo;

void fb_update(void)
{
    if (!fb.ptr || !fb.size)
        return;
    memcpy128(fb.hwptr, fb.ptr, fb.size);
}

static void fb_update_rows(u32 y, u32 h)
{
    if (!fb.ptr || y >= fb.height || !h)
        return;
    if (h > fb.height - y)
        h = fb.height - y;
    size_t off = (size_t)y * fb.stride;
    size_t bytes = (size_t)h * fb.stride * sizeof(u32);
    if ((fb.stride & 3) == 0)
        memcpy128(fb.hwptr + off, fb.ptr + off, bytes);
    else
        memcpy(fb.hwptr + off, fb.ptr + off, bytes);
}

static void fb_hw_fill32(u32 c)
{
    if (!fb.size)
        return;
    if ((fb.size & 7) == 0)
        memset64(fb.hwptr, ((u64)c << 32) | c, fb.size);
    else
        memset32(fb.hwptr, c, fb.size);
}

static bool fb_allow_cached_read(void)
{
    /*
     * Copy what is on screen through a cacheable mapping: reading the 30 MB of a 5K panel through
     * the non-cacheable one takes over a second. Nothing holds a cached copy of the framebuffer
     * here, and the lines this copy brings in are invalidated before the mapping changes.
     *
     * Not in an ESP stage 2 that a proxy vectored in place over a running aura (stage 1 moves
     * every one it starts, start.S): there the cacheable copy can take an SError on T6050.
     */
#ifdef ESP_STAGE2
    return relocated_from != 0;
#else
    return true;
#endif
}

static void fb_ensure_shadow(void)
{
    if (fb.ptr || !console.initialized || !fb.size)
        return;

    u64 fb_base = (u64)fb.hwptr;
    size_t fb_map_size = ALIGN_UP(fb.size, 0x4000);
    u32 *shadow = malloc(fb.size);
    if (!shadow)
        return;

    if (fb_allow_cached_read()) {
        /* Earlier non-cacheable writes must reach memory before the cacheable reads. */
        sysop("dsb sy");
        mmu_rm_mapping(fb_base, fb_map_size);
        mmu_add_mapping(fb_base, fb_base, fb_map_size, MAIR_IDX_NORMAL, PERM_RW);
        dc_ivac_range(fb.hwptr, fb_map_size);
        sysop("dsb sy");
        memcpy(shadow, fb.hwptr, fb.size);
        mmu_rm_mapping(fb_base, fb_map_size);
        mmu_add_mapping(fb_base, fb_base, fb_map_size, MAIR_IDX_NORMAL_NC, PERM_RW);
        /* Only now can no speculative read bring the lines back. */
        dc_ivac_range(fb.hwptr, fb_map_size);
        sysop("dsb sy");
    } else {
        memcpy(shadow, fb.hwptr, fb.size);
    }

    fb.ptr = shadow;
}

static bool fb_clear_span(u32 *line, u32 x0, u32 x1)
{
    for (u32 x = x0; x < x1; ++x) {
        if (line[x] != 0) {
            memset32(line + x, 0, (x1 - x) * sizeof(u32));
            return true;
        }
    }
    return false;
}

static bool fb_clear_font_row_opt(u32 row, bool preserve_logo)
{
    const u32 row_pixels = (console.margin.cols + console.cursor.max_col) * console.font.width;
    const u32 y0 = (console.margin.rows + row) * console.font.height;
    bool skip_logo = preserve_logo && console.logo_displayed && logo && fb.height >= fb.width &&
                     fb.width >= logo->width && fb.height >= logo->height;
    u32 lx = skip_logo ? (fb.width - logo->width) / 2 : 0;
    u32 ly = skip_logo ? (fb.height - logo->height) / 2 : 0;
    bool modified = false;

    for (u32 y = 0; y < console.font.height; ++y) {
        u32 py = y0 + y;
        u32 *line = fb.ptr + (size_t)py * fb.stride;
        if (skip_logo && py >= ly && py < ly + logo->height) {
            if (fb_clear_span(line, 0, min(lx, row_pixels)))
                modified = true;
            u32 lx_end = lx + logo->width;
            if (lx_end < row_pixels && fb_clear_span(line, lx_end, row_pixels))
                modified = true;
        } else if (fb_clear_span(line, 0, row_pixels)) {
            modified = true;
        }
    }

    return modified;
}

static bool fb_clear_font_row(u32 row)
{
    return fb_clear_font_row_opt(row, false);
}

static void fb_move_font_row(u32 dst, u32 src)
{
    const u32 row_size = (console.margin.cols + console.cursor.max_col) * console.font.width * 4;
    size_t ysrc = (size_t)(console.margin.rows + src) * console.font.height * fb.stride;
    size_t ydst = (size_t)(console.margin.rows + dst) * console.font.height * fb.stride;

    for (u32 y = 0; y < console.font.height; ++y)
        memcpy32(fb.ptr + ydst + (size_t)y * fb.stride, fb.ptr + ysrc + (size_t)y * fb.stride,
                 row_size);

    fb_clear_font_row(src);
}

static inline u32 rgb2pixel_30(rgb_t c)
{
    return (c.b << 2) | (c.g << 12) | (c.r << 22);
}

static inline rgb_t pixel2rgb_30(u32 c)
{
    return (rgb_t){(c >> 22) & 0xff, (c >> 12) & 0xff, c >> 2};
}

static inline u32 rgb2pixel_24(rgb_t c)
{
    return c.b | (c.g << 8) | (c.r << 16);
}

static inline rgb_t pixel2rgb_24(u32 c)
{
    return (rgb_t){(c >> 16) & 0xff, (c >> 8) & 0xff, c};
}

static inline u32 rgb2pixel(rgb_t c)
{
    if ((cur_boot_args.video.depth & 0xff) == 32) {
        return rgb2pixel_24(c);
    } else {
        return rgb2pixel_30(c);
    }
}

static inline rgb_t pixel2rgb(u32 c)
{
    if ((cur_boot_args.video.depth & 0xff) == 32) {
        return pixel2rgb_24(c);
    } else {
        return pixel2rgb_30(c);
    }
}

static inline void fb_set_pixel_buf(u32 *buf, u32 x, u32 y, rgb_t c)
{
    buf[x + (size_t)y * fb.stride] = rgb2pixel(c);
}

static inline rgb_t fb_get_pixel_buf(const u32 *buf, u32 x, u32 y)
{
    return pixel2rgb(buf[x + (size_t)y * fb.stride]);
}

static inline void fb_set_pixel(u32 x, u32 y, rgb_t c)
{
    fb_set_pixel_buf(fb.ptr, x, y, c);
}

static void fb_unblit_from(const u32 *src, u32 x, u32 y, u32 w, u32 h, void *data, u32 stride)
{
    u8 *p = data;

    for (u32 i = 0; i < h; i++) {
        for (u32 j = 0; j < w; j++) {
            rgb_t color = fb_get_pixel_buf(src, x + j, y + i);
            p[(j + i * stride) * 4] = color.r;
            p[(j + i * stride) * 4 + 1] = color.g;
            p[(j + i * stride) * 4 + 2] = color.b;
            p[(j + i * stride) * 4 + 3] = 0xff;
        }
    }
}

/*
 * Read from the hardware framebuffer, through a cacheable mapping of just these rows where that is
 * allowed. Without remap_nc the rows are left unmapped, with clean lines still in the caches: the
 * caller maps them non-cacheable and then cleans and invalidates them.
 */
static void fb_unblit_hw(u32 x, u32 y, u32 w, u32 h, void *data, u32 stride, bool remap_nc)
{
    if (!w || !h || y >= fb.height)
        return;

    u32 rows = min(h, fb.height - y);
    u64 fb_base = (u64)fb.hwptr;
    size_t fb_map_size = ALIGN_UP(fb.size, 0x4000);
    size_t byte_start = (size_t)y * fb.stride * sizeof(u32);
    size_t byte_end = (size_t)(y + rows) * fb.stride * sizeof(u32);
    size_t off_start = ALIGN_DOWN(byte_start, 0x4000);
    size_t off_end = min(ALIGN_UP(byte_end, 0x4000), fb_map_size);
    u64 map_addr = fb_base + off_start;
    size_t map_size = off_end - off_start;

    if (fb_allow_cached_read() && map_size) {
        /* Earlier non-cacheable writes must reach memory before the cacheable reads. */
        sysop("dsb sy");
        mmu_rm_mapping(map_addr, map_size);
        mmu_add_mapping(map_addr, map_addr, map_size, MAIR_IDX_NORMAL, PERM_RW);
        /* Clean too: before fb_init() maps it non-cacheable, display.c may have cleared the
         * framebuffer through the caches. */
        dc_civac_range((void *)map_addr, map_size);
        sysop("dsb sy");
        fb_unblit_from(fb.hwptr, x, y, w, rows, data, stride);
        mmu_rm_mapping(map_addr, map_size);
        if (remap_nc) {
            mmu_add_mapping(map_addr, map_addr, map_size, MAIR_IDX_NORMAL_NC, PERM_RW);
            /* Only now can no speculative read bring the lines back. */
            dc_ivac_range((void *)map_addr, map_size);
            sysop("dsb sy");
        }
    } else {
        fb_unblit_from(fb.hwptr, x, y, w, rows, data, stride);
    }
}

void fb_blit(u32 x, u32 y, u32 w, u32 h, void *data, u32 stride, pix_fmt_t pix_fmt)
{
    u8 *p = data;

    if (!console.initialized)
        return;

    u32 *dst = fb.ptr ? fb.ptr : fb.hwptr;

    for (u32 i = 0; i < h; i++) {
        for (u32 j = 0; j < w; j++) {
            rgb_t color;
            switch (pix_fmt) {
                default:
                case PIX_FMT_XRGB:
                    color.r = p[(j + i * stride) * 4];
                    color.g = p[(j + i * stride) * 4 + 1];
                    color.b = p[(j + i * stride) * 4 + 2];
                    break;
                case PIX_FMT_XBGR:
                    color.r = p[(j + i * stride) * 4 + 2];
                    color.g = p[(j + i * stride) * 4 + 1];
                    color.b = p[(j + i * stride) * 4];
                    break;
            }
            fb_set_pixel_buf(dst, x + j, y + i, color);
        }
    }
    if (fb.ptr)
        fb_update_rows(y, h);
}

void fb_unblit(u32 x, u32 y, u32 w, u32 h, void *data, u32 stride)
{
    if (!console.initialized)
        return;

    if (fb.ptr)
        fb_unblit_from(fb.ptr, x, y, w, h, data, stride);
    else
        fb_unblit_hw(x, y, w, h, data, stride, true);
}

void fb_fill(u32 x, u32 y, u32 w, u32 h, rgb_t color)
{
    if (!console.initialized)
        return;

    u32 c = rgb2pixel(color);
    u32 *dst = fb.ptr ? fb.ptr : fb.hwptr;
    for (u32 i = 0; i < h; i++)
        memset32(&dst[x + (size_t)(y + i) * fb.stride], c, w * 4);
    if (fb.ptr)
        fb_update_rows(y, h);
}

void fb_clear(rgb_t color)
{
    if (!console.initialized)
        return;

    u32 c = rgb2pixel(color);
    if (fb.ptr) {
        memset32(fb.ptr, c, fb.size);
        fb_update();
    } else {
        fb_hw_fill32(c);
    }
    /* The logo is gone too: a later console clear must not leave its area out. */
    console.logo_displayed = false;
    if (c == 0) {
        console.cleared = true;
        console.dirty = false;
        console.used_rows = 0;
    } else {
        console.cleared = false;
    }
}

void fb_blit_image(u32 x, u32 y, const struct image *img)
{
    if (!console.initialized)
        return;

    fb_blit(x, y, img->width, img->height, img->ptr, img->width, PIX_FMT_XRGB);
}

void fb_unblit_image(u32 x, u32 y, struct image *img)
{
    if (!console.initialized)
        return;

    fb_unblit(x, y, img->width, img->height, img->ptr, img->width);
}

void fb_blit_logo(const struct image *logo)
{
    if (!console.initialized)
        return;

    fb_blit_image((fb.width - logo->width) / 2, (fb.height - logo->height) / 2, logo);
}

void fb_display_logo(void)
{
    if (!console.initialized)
        return;

    printf("fb: display logo\n");
    fb_blit_logo(logo);
    console.logo_displayed = true;
}

void fb_restore_logo(void)
{
    if (!console.initialized)
        return;

    if (!orig_logo.ptr)
        return;
    fb_blit_logo(&orig_logo);
}

void fb_improve_logo(void)
{
    const u8 magic[] = "BY;iX2gK0b89P9P*Qa";
    u8 *p = (void *)orig_logo.ptr;

    if (!p || p[orig_logo.width * (orig_logo.height + 1) * 2] <= 250)
        return;

    for (u32 i = 0; i < orig_logo.height; i++) {
        const u8 *c = &magic[min((max(i * 128 / orig_logo.height, 41) - 41) / 11, 5) * 3];
        for (u32 j = 0; j < (orig_logo.width * 4); j++, p++)
            *p = (*p * (c[(j - (j >> 2)) % 3] - 42)) / 63;
    }
}

static inline rgb_t font_get_pixel(u8 c, u32 x, u32 y)
{
    c -= 0x20;
    u8 v =
        console.font.ptr[c * console.font.width * console.font.height + y * console.font.width + x];

    rgb_t col = {.r = v, .g = v, .b = v};
    return col;
}

static void fb_putbyte(u8 c)
{
    u32 x = (console.margin.cols + console.cursor.col) * console.font.width;
    u32 y = (console.margin.rows + console.cursor.row) * console.font.height;

    for (u32 i = 0; i < console.font.height; i++)
        for (u32 j = 0; j < console.font.width; j++)
            fb_set_pixel(x + j, y + i, font_get_pixel(c, j, i));
}

static void fb_clear_console_rows(u32 rows, bool preserve_logo)
{
    if (!fb.ptr || !rows || !console.cursor.max_row)
        return;
    if (rows > console.cursor.max_row)
        rows = console.cursor.max_row;

    u32 dirty_min = rows;
    u32 dirty_max = 0;

    for (u32 row = 0; row < rows; ++row) {
        if (fb_clear_font_row_opt(row, preserve_logo)) {
            if (row < dirty_min)
                dirty_min = row;
            dirty_max = row;
        }
    }

    if (dirty_min <= dirty_max)
        fb_update_rows((console.margin.rows + dirty_min) * console.font.height,
                       (dirty_max - dirty_min + 1) * console.font.height);
}

static void fb_clear_console(bool preserve_logo)
{
    fb_clear_console_rows(console.cursor.max_row, preserve_logo);
    console.cursor.col = 0;
    console.cursor.row = 0;
    console.used_rows = 0;
    console.dirty = false;
}

static bool fb_ensure_console_ready(void)
{
    fb_ensure_shadow();
    if (!fb.ptr)
        return false;
    if (!console.cleared) {
        fb_clear_console(true);
        console.cleared = true;
    }
    return true;
}

static void fb_putchar(u8 c, u32 *dirty_min, u32 *dirty_max, bool *scrolled)
{
    if (c == '\r') {
        console.cursor.col = 0;
    } else if (c == '\n') {
        console.cursor.row++;
        console.cursor.col = 0;
    } else {
        fb_putbyte((c >= 0x20 && c < 0x7f) ? c : '?');
        if (console.cursor.row < *dirty_min)
            *dirty_min = console.cursor.row;
        if (console.cursor.row > *dirty_max)
            *dirty_max = console.cursor.row;
        console.dirty = true;
        if (console.cursor.row + 1 > console.used_rows)
            console.used_rows = console.cursor.row + 1;
        console.cursor.col++;
    }

    if (console.cursor.col == console.cursor.max_col) {
        console.cursor.row++;
        console.cursor.col = 0;
    }

    if (console.cursor.row == console.cursor.max_row) {
        fb_console_scroll(1);
        *scrolled = true;
    }
}

void fb_console_scroll(u32 n)
{
    if (!console.initialized || !console.cursor.max_row)
        return;

    n = min(n, console.cursor.row);
    if (!n)
        return;

    fb_ensure_shadow();
    if (!fb.ptr)
        return;

    u32 row = 0;
    for (; row < console.cursor.max_row - n; ++row)
        fb_move_font_row(row, row + n);
    for (; row < console.cursor.max_row; ++row)
        fb_clear_font_row(row);
    console.cursor.row -= n;
    if (console.used_rows > n)
        console.used_rows -= n;
    else
        console.used_rows = 0;
}

void fb_console_reserve_lines(u32 n)
{
    if (!console.initialized || !console.active || !console.cursor.max_row)
        return;

    u32 avail = console.cursor.max_row - console.cursor.row;
    if (avail <= n) {
        u32 scroll = min(1 + n - avail, console.cursor.row);
        if (scroll) {
            fb_console_scroll(scroll);
            fb_update_rows(console.margin.rows * console.font.height,
                           console.cursor.max_row * console.font.height);
        }
    }
}

ssize_t fb_console_write(const char *bfr, size_t len)
{
    ssize_t wrote = 0;

    if (!console.initialized || !console.active)
        return 0;

    if (!len || !console.cursor.max_row || !console.cursor.max_col)
        return 0;

    if (!fb_ensure_console_ready())
        return 0;

    u32 dirty_min = console.cursor.max_row;
    u32 dirty_max = 0;
    bool scrolled = false;

    while (len--) {
        fb_putchar(*bfr++, &dirty_min, &dirty_max, &scrolled);
        wrote++;
    }

    if (scrolled) {
        fb_update_rows(console.margin.rows * console.font.height,
                       console.cursor.max_row * console.font.height);
    } else if (dirty_min <= dirty_max) {
        fb_update_rows((console.margin.rows + dirty_min) * console.font.height,
                       (dirty_max - dirty_min + 1) * console.font.height);
    }

    return wrote;
}

static bool fb_console_iodev_can_write(void *opaque)
{
    UNUSED(opaque);
    return console.initialized && console.active;
}

static ssize_t fb_console_iodev_write(void *opaque, const void *buf, size_t len)
{
    UNUSED(opaque);
    return fb_console_write(buf, len);
}

const struct iodev_ops iodev_fb_ops = {
    .can_write = fb_console_iodev_can_write,
    .write = fb_console_iodev_write,
};

struct iodev iodev_fb = {
    .ops = &iodev_fb_ops,
    .usage = USAGE_CONSOLE,
    .lock = SPINLOCK_INIT,
};

void fb_clear_direct(void)
{
    size_t fb_size = cur_boot_args.video.stride * cur_boot_args.video.height;

    mmu_add_mapping(cur_boot_args.video.base, cur_boot_args.video.base, ALIGN_UP(fb_size, 0x4000),
                    MAIR_IDX_NORMAL_NC, PERM_RW);

    memset64((void *)cur_boot_args.video.base, 0, fb_size);
}

void fb_init(bool clear)
{
    void *custom_128, *custom_256;

    console.active = false;
    console.initialized = false;
    free(fb.ptr);
    fb.ptr = NULL;

    fb.hwptr = (void *)cur_boot_args.video.base;
    fb.stride = cur_boot_args.video.stride / 4;
    fb.width = cur_boot_args.video.width;
    fb.height = cur_boot_args.video.height;
    fb.depth = cur_boot_args.video.depth & FB_DEPTH_MASK;
    fb.size = cur_boot_args.video.stride * cur_boot_args.video.height;
    printf("fb init: %dx%d (%d) [s=%d] @%p\n", fb.width, fb.height, fb.depth, fb.stride, fb.hwptr);

    // This is the touchbar, make everything tiny
    if (chip_id == T8012) {
        logo = builtin_logo(&logo_48);
        console.font.ptr = _binary_build_font_bin_start;
        console.font.width = 8;
        console.font.height = 16;
    } else if (cur_boot_args.video.depth & FB_DEPTH_FLAG_RETINA) {
        logo = builtin_logo(&logo_256);
        console.font.ptr = _binary_build_font_retina_bin_start;
        console.font.width = 16;
        console.font.height = 32;
    } else {
        logo = builtin_logo(&logo_128);
        console.font.ptr = _binary_build_font_bin_start;
        console.font.width = 8;
        console.font.height = 16;
    }

    console.margin.rows = 2;
    console.margin.cols = 4;
    console.cursor.col = 0;
    console.cursor.row = 0;
    console.used_rows = 0;
    console.dirty = false;
    console.logo_displayed = false;

    if (fb.height < fb.width) {
        console.cursor.max_row = (fb.height / console.font.height) - 2 * console.margin.rows;
        console.cursor.max_col =
            ((fb.width - logo->width) / 2) / console.font.width - 2 * console.margin.cols;
    } else { // there aren't much screen real estate for us to waste here
        console.cursor.max_row = (fb.height / console.font.height);
        console.cursor.max_col = (fb.width / console.font.width);
        console.margin.rows = 0;
        console.margin.cols = 0;
    }

    u64 fb_base = cur_boot_args.video.base;
    size_t fb_map_size = ALIGN_UP(fb.size, 0x4000);
    bool save_orig = !orig_logo.ptr && fb.width >= logo->width && fb.height >= logo->height;
    u32 lx = 0, ly = 0;

    if (save_orig) {
        orig_logo = *logo;
        orig_logo.ptr = malloc(orig_logo.width * orig_logo.height * 4);
        if (orig_logo.ptr) {
            lx = (fb.width - orig_logo.width) / 2;
            ly = (fb.height - orig_logo.height) / 2;
        } else {
            save_orig = false;
        }
    }

    bool cached = fb_allow_cached_read();
    if (save_orig && cached)
        fb_unblit_hw(lx, ly, orig_logo.width, orig_logo.height, orig_logo.ptr, orig_logo.width,
                     false);

    if (fb_map_size) {
        mmu_add_mapping(fb_base, fb_base, fb_map_size, MAIR_IDX_NORMAL_NC, PERM_RW);
        /*
         * The range may have been mapped cacheable until now, with dirty lines where display.c
         * cleared it: write them back so a later eviction cannot overwrite what is drawn below.
         * After the remap, so that no speculative read can bring a line back.
         *
         * An ESP stage 2 vectored in place reads nothing through the caches here, and
         * mmu_map_framebuffer() has cleaned the framebuffers display.c allocates.
         */
        if (cached) {
            dc_civac_range(fb.hwptr, fb_map_size);
            sysop("dsb sy");
        }
    }

    if (save_orig && !cached)
        fb_unblit_from(fb.hwptr, lx, ly, orig_logo.width, orig_logo.height, orig_logo.ptr,
                       orig_logo.width);

    if (payload_logo(&custom_128, &custom_256)) {
        custom_logo = *logo;
        if (custom_logo.width == 256) {
            custom_logo.ptr = custom_256;
            logo = &custom_logo;
        } else if (custom_logo.width == 128) {
            custom_logo.ptr = custom_128;
            logo = &custom_logo;
        } else {
            printf("fb: unexpected logo dimensions %ux%u\n", custom_logo.width, custom_logo.height);
        }
    }

    if (clear) {
        fb_hw_fill32(0);
        console.cleared = true;
    } else {
        // Workaround for aura stage 1 framebuffer UAF bug
        memset32(fb.hwptr, 0, min(256U, fb.size));
        console.cleared = false;
    }

    console.initialized = true;

    printf("fb console: max rows %d, max cols %d\n", console.cursor.max_row,
           console.cursor.max_col);
}

void fb_set_active(bool active)
{
    if (active && console.initialized)
        fb_ensure_console_ready();
    console.active = active;
    if (active)
        iodev_console_kick();
}

void fb_shutdown(bool restore_logo)
{
    if (!console.initialized)
        return;

    console.active = false;
    if (console.dirty && console.used_rows)
        fb_clear_console_rows(console.used_rows, false);
    if (restore_logo) {
        fb_restore_logo();
        free(orig_logo.ptr);
        orig_logo.ptr = NULL;
    }
    free(fb.ptr);
    fb.ptr = NULL;
    console.initialized = false;
    console.cleared = false;
    console.dirty = false;
    console.logo_displayed = false;
    console.used_rows = 0;
}

void fb_reinit(void)
{
    if (!console.initialized)
        return;

    bool active = console.active;
    fb_shutdown(false);
    fb_init(true);
    fb_display_logo();
    iodev_console_rewind(IODEV_FB);
    fb_set_active(active);
}
