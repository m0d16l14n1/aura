# SPDX-License-Identifier: MIT
"""Where a Windows session that may hibernate sits in RAM (src/hv/windows/hv_hib_layout.h).

The resumed kernel uses the addresses of the boot that wrote the image. A framebuffer in aura's
heap, which moves with every boot, is a Stage 2 fault on the first access after the resume.
"""
from pathlib import Path
import shutil
import subprocess

import pytest

REPO = Path(__file__).resolve().parents[2]
MIB = 1 << 20
RAM = 0x10000000000
STAGE, STAGE_SIZE = 0x10020000000, 2 * MIB   # T8142: src/hv/windows/mtp_handoff.c

PROGRAM = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
typedef uint64_t u64;
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((u64)(a) - 1))
#include "hv_hib_layout.h"
int main(int argc, char **argv)
{
    struct hv_hib_layout l = hv_hib_layout(strtoull(argv[1], 0, 0), strtoull(argv[2], 0, 0),
                                           strtoull(argv[3], 0, 0));
    printf("%lu %lu %lu %lu\n", l.heap_limit, l.fb_slot, l.dt_slot, l.guest_base);
    return argc != 4;
}
'''


@pytest.fixture(scope='module')
def layout(tmp_path_factory):
    cc = shutil.which('cc') or shutil.which('clang')
    if not cc:
        pytest.skip('no C compiler')
    d = tmp_path_factory.mktemp('hib_layout')
    (d / 'l.c').write_text(PROGRAM)
    subprocess.run([cc, '-Wall', '-Werror', f'-I{REPO}/src/hv/windows', '-o', d / 'l', d / 'l.c'],
                   check=True)

    def run(*args):
        out = subprocess.run([d / 'l', *map(str, args)], check=True, capture_output=True, text=True)
        return dict(zip(('heap_limit', 'fb', 'dt', 'guest'), map(int, out.stdout.split())))
    return run


def check_order(l):
    assert l['heap_limit'] <= l['fb']
    assert l['fb'] + 32 * MIB <= l['dt']
    assert l['dt'] + 2 * MIB <= l['guest']
    assert l['guest'] % (32 * MIB) == 0


def test_without_staging_pages(layout):
    l = layout(RAM, 0, 0)
    check_order(l)
    assert l['guest'] == RAM + 512 * MIB
    assert l['heap_limit'] == l['fb'] == RAM + 478 * MIB


def test_staging_pages_where_guest_ram_would_start(layout):
    l = layout(RAM, STAGE, STAGE_SIZE)
    check_order(l)
    assert l['heap_limit'] == STAGE
    assert l['fb'] >= STAGE + STAGE_SIZE


def test_t8142_layout_holds_for_every_heap_base_seen(layout):
    """17 boots of a J815 had heap bases 0x1001175c000..0x100134c8000, with up to 91 MiB in use."""
    l = layout(RAM, STAGE, STAGE_SIZE)
    assert 0x100134c8000 + 91 * MIB + 64 * MIB <= l['heap_limit']


def test_staging_pages_below_the_slots_change_nothing(layout):
    assert layout(RAM, RAM + 400 * MIB, STAGE_SIZE) == layout(RAM, 0, 0)


def test_the_boot_code_uses_it():
    source = (REPO / 'src/hv/windows/hv.c').read_text()
    body = source[source.index('int hv_boot_windows_mu_standalone('):]
    use = body[body.index('hv_hib_layout('):]
    assert 'heap_end <= l.heap_limit' in use[:600]
    assert 'hv_windows_hib_fb_addr = l.fb_slot' in use[:900]
