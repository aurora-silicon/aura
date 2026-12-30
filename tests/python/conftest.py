# SPDX-License-Identifier: MIT
"""Settings for all tests here."""
import resource

# Some tests crash a small program on purpose, thousands of times in a full run. A crash collector
# such as systemd-coredump gets core dumps through a pipe, and for that the kernel ignores a core
# limit of 0. It skips the dump at a limit of 1.
_, _hard = resource.getrlimit(resource.RLIMIT_CORE)
if _hard == resource.RLIM_INFINITY or _hard >= 1:
    resource.setrlimit(resource.RLIMIT_CORE, (1, _hard))
