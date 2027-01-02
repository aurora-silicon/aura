# SPDX-License-Identifier: MIT
"""Final ADT inventory belongs before DART export and after late ISP activation."""
import os
import shutil
import subprocess
import sys

import pytest

from fdt_harness import REPO, definition


def test_inventory_order():
    code = (REPO / 'src/kboot.c').read_text()
    for signature in ('static int dt_prepare_t8152(void)\n{', 'int kboot_prepare_dt(void *fdt)\n{'):
        body = definition(code, signature)
        assert body.index('dt_prune_absent_blocks(dt)') < body.index('dt_copy_dart_tunables(')
    boot = definition(code, 'int kboot_boot(void *kernel)\n{')
    assert boot.index('dt_finish_j614s_isp(') < boot.index('dt_prune_absent_blocks(dt)')


def test_adt_binning(tmp_path):
    if not sys.platform.startswith('linux') or not all(shutil.which(t) for t in ('dtc', 'rustc')):
        pytest.skip('Linux host ADT test needs rustc and dtc')
    pytest.importorskip('libfdt')
    env = dict(os.environ, TMPDIR=str(tmp_path))
    subprocess.run(['sh', 'tests/run-kboot-binning.sh'], cwd=REPO, check=True, env=env, timeout=180)
