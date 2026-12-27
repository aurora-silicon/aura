// SPDX-License-Identifier: MIT

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "devicetree.h"

int debug_printf(const char *fmt, ...)
{
    (void)fmt;
    return 0;
}

static void *dt, *adt;
static int present;
#define ARRAY_SIZE(s) (sizeof(s) / sizeof((s)[0]))
#define bail_cleanup(...)                                                                          \
    do {                                                                                           \
        fprintf(stderr, __VA_ARGS__);                                                              \
        goto err;                                                                                  \
    } while (0)
#define bail(...)                                                                                  \
    do {                                                                                           \
        fprintf(stderr, __VA_ARGS__);                                                              \
        return -1;                                                                                 \
    } while (0)
#define ADT_GETPROP(a, b, c, d) (-1)
#define ADT_FOREACH_CHILD(a, n) for ((n) = 1; (n) <= present; (n)++)
static int adt_path_offset_trace(void *a, const char *s, int *p)
{
    p[0] = 1;
    p[1] = 0;
    return 0;
}
static const char *adt_get_name(void *a, int n)
{
    return n == 1 ? "usb-drd0" : "acio0";
}
static int adt_get_reg(void *a, int *p, const char *s, int r, u64 *v, void *x)
{
    if ((p[1] == 1 && r != 0) || (p[1] == 2 && r != 1))
        return -1;
    *v = p[1] == 1 ? 0x702280000ULL : 0x701ac0000ULL;
    return 0;
}
static u64 pmgr_die_stride(void)
{
    return 0x2000000000ULL;
}

/* PRODUCTION ROUTINE */

int main(int argc, char **argv)
{
    if (argc != 4)
        return 1;
    present = atoi(argv[3]);
    FILE *f = fopen(argv[1], "rb");
    if (!f)
        return 2;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    rewind(f);
    void *b = malloc(n);
    if (!b || fread(b, 1, n, f) != (size_t)n)
        return 3;
    fclose(f);
    dt = malloc(n + 65536);
    if (!dt || fdt_open_into(b, dt, n + 65536))
        return 4;
    free(b);
    if (dt_disable_missing_devs("usb-drd", "usb@", 8, 0))
        return 5;
    if (dt_disable_missing_devs("acio", "cio@", 8, 1))
        return 5;
    if (fdt_pack(dt))
        return 6;
    f = fopen(argv[2], "wb");
    if (!f)
        return 7;
    fwrite(dt, 1, fdt_totalsize(dt), f);
    fclose(f);
    free(dt);
    return 0;
}
