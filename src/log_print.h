/* SPDX-License-Identifier: MIT */
#include <stdarg.h>

#include "log_decode.h"

/* Use a separate writable object. Compilers can pool const empty arrays with "". */
char log_marker[1];

static const char *log_format(const char *fmt, va_list *args, char *buffer)
{
    if (fmt != log_marker)
        return fmt;
    return unpack_log(va_arg(*args, unsigned), buffer);
}
