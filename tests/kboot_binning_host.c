/* SPDX-License-Identifier: MIT */
#include <stdio.h>
#include <stdlib.h>

#include "adt.h"
#include "devicetree.h"
#include "kboot_binning.h"

void *adt;
static u32 adt_size;
u32 adt_get_size(void)
{
    return adt_size;
}

static void *slurp(const char *path, size_t extra, size_t *size)
{
    FILE *f = fopen(path, "rb");
    long n;
    void *buf;

    if (!f || fseek(f, 0, SEEK_END) || (n = ftell(f)) < 0 || fseek(f, 0, SEEK_SET)) {
        perror(path);
        exit(2);
    }
    buf = calloc(1, n + extra);
    if (!buf || fread(buf, 1, n, f) != (size_t)n) {
        perror(path);
        exit(2);
    }
    fclose(f);
    *size = n;
    return buf;
}

int main(int argc, char **argv)
{
    if (argc != 4)
        return 2;
    size_t size;
    adt = slurp(argv[1], 0, &size);
    adt_size = size;
    size_t extra = getenv("BINNING_NO_ROOM") ? 0 : 65536;
    void *dt = slurp(argv[2], extra, &size);
    if (adt_check_header(adt) || fdt_check_full(dt, size) || fdt_open_into(dt, dt, size + extra) ||
        dt_prune_absent_blocks(dt) || fdt_pack(dt) || fdt_check_full(dt, fdt_totalsize(dt)))
        return 1;
    FILE *out = fopen(argv[3], "wb");
    if (!out || fwrite(dt, 1, fdt_totalsize(dt), out) != fdt_totalsize(dt) || fclose(out))
        return 2;
    free(adt);
    free(dt);
    return 0;
}
