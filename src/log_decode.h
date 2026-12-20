// SPDX-License-Identifier: MIT
#include "../build/log_table.h"

// Expand one message, iterating over a bounded stack of pending right children.
static const char *unpack_log(unsigned key, char *buffer)
{
    if (key >= LOG_COUNT || log_offsets[key] >= log_offsets[key + 1] ||
        log_offsets[key + 1] > sizeof(log_stream))
        return "[invalid log message]";
    unsigned at = 8u * log_offsets[key], end = 8u * log_offsets[key + 1], n = 0;
    unsigned short pending[LOG_DEPTH];
    while (at < end) {
        unsigned node = LOG_ROOT;
        while (node >= LOG_LEAVES) {
            if (at >= end || node > LOG_ROOT)
                return "[invalid log message]";
            unsigned bit = (log_stream[at / 8] >> (at % 8)) & 1;
            at++;
            node = log_tree[2 * (node - LOG_LEAVES) + bit];
        }
        if (!node) {
            if (!n || end - at >= 8 || n >= LOG_CAP)
                return "[invalid log message]";
            buffer[n] = 0;
            return buffer;
        }
        unsigned sp = 0;
        for (;;) {
            while (node >= 128) {
                if (sp >= LOG_DEPTH)
                    return "[invalid log message]";
                unsigned i = 2 * (node - 128);
                pending[sp++] = log_phrases[i + 1];
                node = log_phrases[i];
            }
            if (!node || n >= LOG_CAP - 1)
                return "[invalid log message]";
            buffer[n++] = (char)node;
            if (!sp)
                break;
            node = pending[--sp];
        }
    }
    return "[invalid log message]";
}
