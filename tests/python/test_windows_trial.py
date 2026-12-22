"""A bounded trial of a standalone Windows boot: src/hv/windows/hv_trial.h and its callers."""
from pathlib import Path
import re
import subprocess

REPO = Path(__file__).resolve().parents[2]
HV = (REPO / 'src/hv/windows/hv.c').read_text()


def test_trial_steps(tmp_path):
    header = (REPO / 'src/hv/windows/hv_trial.h').read_text().replace('#include "../../types.h"', '')
    source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t u32;
typedef uint64_t u64;
''' + header + r'''
int main(void)
{
    assert(hv_trial_parse("600") == 600 && hv_trial_parse("60\n") == 60);
    assert(hv_trial_parse("3600") == 3600 && !hv_trial_parse("3601") && !hv_trial_parse("59"));
    assert(!hv_trial_parse("") && !hv_trial_parse("-90") && !hv_trial_parse("90s"));
    assert(!hv_trial_parse("99999999999999999999"));

    const u64 f = 1000;
    struct hv_trial t = {0};
    /* never begun: every boot without wintrial= */
    assert(hv_trial_step(&t, ~0ull, f) == HV_TRIAL_NOTHING);
    hv_trial_begin(&t, 5000, f, 0);
    assert(hv_trial_step(&t, ~0ull, f) == HV_TRIAL_NOTHING);

    hv_trial_begin(&t, 5000, f, 100);
    unsigned feeds = 0, ends = 0;
    u64 last = 5000, gap = 0;
    for (u64 now = 5000; now < 5000 + 200 * f; now += 7) {
        enum hv_trial_event e = hv_trial_step(&t, now, f);
        if (e == HV_TRIAL_FEED) {
            assert(!ends);
            gap = now - last > gap ? now - last : gap;
            last = now;
            feeds++;
        } else if (e == HV_TRIAL_DEADLINE) {
            assert(now >= 105000 && now < 105007);
            ends++;
        }
    }
    /* the deadline once, nothing after it, and never near the watchdog's own period */
    assert(ends == 1 && feeds >= 9 && gap < HV_TRIAL_WDT_S * f / 2);

    /* a session that ends by itself is not ended again, nor fed */
    hv_trial_begin(&t, 0, f, 100);
    t.ending = true;
    assert(hv_trial_step(&t, 50 * f, f) == HV_TRIAL_NOTHING);
    assert(hv_trial_step(&t, 500 * f, f) == HV_TRIAL_NOTHING);
    return 0;
}
'''
    binary = tmp_path / 'trial'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
                    '-fsanitize=address,undefined', '-x', 'c', '-', '-o', str(binary)],
                   input=source, text=True, check=True)
    subprocess.run([str(binary)], check=True)


def body(name):
    start = re.search(r'^\w[\w ()\*]*\b%s\([^;]*?\)\n\{' % name, HV, re.M).start()
    return HV[start:HV.index('\n}\n', start)]


def test_only_a_trial_boot_keeps_the_watchdog():
    start = body('hv_windows_trial_start')
    assert start.index('aura_trial_enabled()') < start.index('wdt_arm_backstop')
    assert 'if (!hv_windows_trial_start())\n        wdt_disable();' in HV
    # the first note of the session already says that the watchdog was read back
    assert re.search(r'if \(armed\)\n        pmu_win_note_flags\(PMU_WIN_FLAG_TRIAL\);', start)
    assert HV.index('if (!hv_windows_trial_start())') < HV.index('pmu_set_win_note(PMU_WIN_RUNNING);')


def test_the_flags_never_collide_with_a_step():
    header = (REPO / 'src/pmu_counter.h').read_text()
    flags = {n: int(v, 16) for n, v in re.findall(r'#define (PMU_WIN_FLAG_\w+)\s+(0x\w+)', header)}
    steps = {n: int(v, 16) for n, v in re.findall(r'#define (PMU_WIN_(?!FLAG|NOTE)\w+)\s+(0x\w+)', header)}
    assert len(flags) == 3 and len(steps) >= 13
    mask = sum(flags.values())
    assert mask == flags['PMU_WIN_FLAG_TRIAL'] | flags['PMU_WIN_FLAG_TRIAL_OFF'] | flags['PMU_WIN_FLAG_DEADLINE']
    assert not [n for n, v in steps.items() if v & mask]


def test_the_tick_feeds_with_the_arm_that_started_it():
    tick = body('hv_windows_trial_tick')
    assert tick.count('wdt_arm_backstop(HV_TRIAL_WDT_S);') == 2 and 'wdt_arm_seconds' not in tick


def test_power_off_restarts_in_a_trial_only():
    end = body('hv_windows_standalone_end')
    assert re.search(r'else if \(hv_windows_trial\.active\) \{[^}]*prepare_restart\(\);\n    \} else \{'
                     r'[^}]*hv_windows_standalone_power_off\(\);', end)


def test_the_exit_path_stops_the_feeding_first():
    exit_ = body('hv_windows_system_exit')
    assert exit_.index('hv_windows_trial.ending, true') < exit_.index('hv_s2r_soc_disarm();')
