"""The standby steps one by one in a trial: src/hv/windows/hv_s2r_test.h and its callers."""
from pathlib import Path
import re
import subprocess

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / 'src/hv/windows'
HV = (SRC / 'hv.c').read_text()
S2R = (SRC / 'hv_s2r.c').read_text()
CPU = (SRC / 'hv_s2r_cpu.c').read_text()


def body(text, name):
    start = re.search(r'^\w[\w ()\*]*\b%s\([^;]*?\)\n\{' % name, text, re.M).start()
    return text[start:text.index('\n}\n', start)]


def test_schedule(tmp_path):
    header = (SRC / 'hv_s2r_test.h').read_text().replace('#include "../../types.h"', '')
    source = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
''' + header + r'''
enum { F = 1000 };

/* Runs it tick by tick. pass: steps that pass after 10 s; bad: the one that fails after 7 s. */
static u32 run(struct hv_s2r_test *t, u32 pass, u32 bad, u32 *opened)
{
    u32 at = 0, last_close = 0;

    *opened = 0;
    for (u32 s = 0; s < 1000; s++) {
        bool passed = t->open && (pass >> (t->step - 1) & 1) && s - at >= 10;
        bool failed = t->open && t->step == bad && s - at >= 7;

        switch (hv_s2r_test_tick(t, (u64)s * F, F, passed, failed)) {
            case HV_S2R_TEST_OPEN:
                assert(s >= t->start_s && (!last_close || s - last_close >= HV_S2R_TEST_GAP_S));
                assert(!(*opened & 1u << (t->step - 1))); /* each step once */
                *opened |= 1u << (t->step - 1);
                at = s;
                break;
            case HV_S2R_TEST_CLOSE:
                assert(!t->open && s - at >= HV_S2R_TEST_MIN_S);
                assert(s - at <= hv_s2r_test_budget_s(t->step));
                last_close = s;
                break;
            case HV_S2R_TEST_NOTHING:
                break;
        }
    }
    assert(t->done && !t->open);
    return last_close;
}

int main(void)
{
    struct hv_s2r_test t = {0};
    u32 opened;

    /* no line: never anything */
    assert(hv_s2r_test_tick(&t, ~0ull, F, true, true) == HV_S2R_TEST_NOTHING);

    assert(hv_s2r_test_parse("300", &t) && t.start_s == 300 && t.steps == HV_S2R_TEST_ALL);
    assert(hv_s2r_test_parse("60:13\n", &t) && t.start_s == 60 && t.steps == 13);
    static const char *const wrong[] = {"",     ":",     "0",     "300:",  "300:0", "300:16", "-1",
                                        "3001", "300s",  "300:1x", " 300", "300:1:1", "99999999999",
                                        "300 5"};
    struct hv_s2r_test kept = t;
    for (unsigned i = 0; i < sizeof(wrong) / sizeof(*wrong); i++)
        assert(!hv_s2r_test_parse(wrong[i], &t) && t.start_s == kept.start_s);

    /* all pass: in order, each once, and well within the trial */
    assert(hv_s2r_test_parse("300", &t));
    hv_s2r_test_begin(&t, 0, F);
    assert(run(&t, 0xf, 0, &opened) < 360 && opened == 0xf);
    for (u32 i = 1; i < HV_S2R_TEST_STEPS; i++)
        assert(t.result[i] == HV_S2R_TEST_PASSED);

    /* none passes or fails: the time of each is up, and the next one still runs */
    assert(hv_s2r_test_parse("300", &t));
    hv_s2r_test_begin(&t, 0, F);
    assert(run(&t, 0, 0, &opened) <= 500 && opened == 0xf);
    for (u32 i = 1; i < HV_S2R_TEST_STEPS; i++)
        assert(t.result[i] == HV_S2R_TEST_TIME_UP);

    /* a failure ends all of it */
    assert(hv_s2r_test_parse("300", &t));
    hv_s2r_test_begin(&t, 0, F);
    run(&t, 0xf, HV_S2R_TEST_PART, &opened);
    assert(opened == 7 && t.result[HV_S2R_TEST_CYCLE] == HV_S2R_TEST_PASSED);
    assert(t.result[HV_S2R_TEST_PART] == HV_S2R_TEST_FAILED && !t.result[HV_S2R_TEST_WHOLE]);

    /* only the steps asked for */
    assert(hv_s2r_test_parse("300:13", &t));
    hv_s2r_test_begin(&t, 0, F);
    run(&t, 0xf, 0, &opened);
    assert(opened == 13 && !t.result[HV_S2R_TEST_CYCLE]);
    assert(!hv_s2r_test_has(&t, HV_S2R_TEST_NONE) && !hv_s2r_test_has(&t, HV_S2R_TEST_STEPS));

    /* every `where` is apart from the tick's letters and the exit's steps */
    for (u32 s = 1; s < HV_S2R_TEST_STEPS; s++)
        for (u32 p = HV_S2R_PHASE_ASK; p <= HV_S2R_PHASE_COMPARE; p++)
            assert(hv_s2r_test_where(s, p) == (0x80 | s << 4 | p));
    assert(hv_s2r_test_fail_word(HV_S2R_FAIL_FREEZE, 0xffffffff) == 0x4fffffff);
    return 0;
}
'''
    binary = tmp_path / 's2r_test'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
                    '-Wno-unused-function', '-fsanitize=address,undefined', '-x', 'c', '-', '-o',
                    str(binary)], input=source, text=True, check=True)
    subprocess.run([str(binary)], check=True)


def test_only_a_trial_runs_it():
    assert 'hv_windows_trial_running()' in body(S2R, 'hv_s2r_test_armed')
    assert '!hv_s2r_test_armed()' in body(S2R, 'hv_s2r_test_poll')
    start = body(HV, 'hv_windows_trial_start')
    assert start.index('hv_trial_begin(') < start.index('hv_s2r_test_start(')
    for name in ('hv_windows_s2r_mark', 'hv_windows_s2r_fail'):
        assert '!hv_windows_trial_observing()' in body(HV, name)


def test_the_guest_cannot_open_or_close_the_tests_epochs():
    ctl = body(HV, 'hv_standby_ctl')
    enter = ctl[ctl.index('HV_STANDBY_CTL_ENTER'):]
    assert enter.index('hv_s2r_test_armed()') < enter.index('hv_standby_enter();')
    assert re.search(r'if \(!hv_s2r_test_armed\(\)\)\s+hv_standby_leave\(\);', ctl)
    assert body(S2R, 'hv_s2r_limit_mode').count('!hv_s2r_test_armed()') == 2


def test_the_soc_never_sleeps_in_it():
    freeze = body(CPU, 's2r_freeze')
    assert re.search(r'!hv_s2r_test_now\(\)\)\s+slept = hv_s2r_soc_try\(', freeze)
    assert CPU.count('hv_s2r_soc_try(') == 1


def test_an_attempt_is_marked_before_a_core_is_asked():
    for name in ('s2r_cpu_power_cycle', 's2r_freeze'):
        text = body(CPU, name)
        assert text.index('hv_windows_s2r_mark(') < text.index('s2r_cpu_ask(')
        assert text.index('s2r_cpu_back(') < text.index('hv_windows_s2r_mark_end();',
                                                       text.index('HV_S2R_PHASE_COMPARE'))
    # a core that is lost is on record before anything is printed about it
    back = body(CPU, 's2r_cpu_back')
    assert back.index('hv_windows_s2r_fail(') < back.index('printf(')


def test_a_core_that_gives_up_gets_everything_back():
    down = body(CPU, 's2r_cpu_down')
    tail = down[down.index('cpu_wfi_stateless();'):]
    assert 'reg_set(SYS_IMP_APL_UPMCR0, c->upmcr0 & UPMCR0_IMODE);' in tail
    assert 'write32(debug + ED_EDPRCR, c->edprcr);' in tail


def test_the_results_outlive_a_restart_the_guest_asks_for():
    exit_ = body(HV, 'hv_windows_system_exit')
    call = exit_[exit_.index('.kind = HV_EXIT_CALL'):]
    assert call.index('hv_s2r_test_record(&r.esr, &r.addr)') < call.index('hv_s2r_test_rehearsed()') \
        < call.index('hv_windows_exit_record(&r);') < call.index('hv_exit_step(')


def test_why_freezes_were_not_taken(tmp_path):
    source = r'''
#include <assert.h>
#include "hv_s2r_cpu.h"
int main(void)
{
    unsigned int not[HV_S2R_FREEZE_VERDICTS] = {0};

    assert(hv_s2r_freeze_not_byte(not) == 0);
    not[HV_S2R_FREEZE_OK] = 99; /* never a reason */
    assert(hv_s2r_freeze_not_byte(not) == 0);
    not[HV_S2R_FREEZE_TIMER] = 1;
    assert(hv_s2r_freeze_not_byte(not) == (1 << 3 | HV_S2R_FREEZE_TIMER));
    not[HV_S2R_FREEZE_AWAKE] = 5999;
    assert(hv_s2r_freeze_not_byte(not) == (13 << 3 | HV_S2R_FREEZE_AWAKE));
    not[HV_S2R_FREEZE_PENDING] = ~0u;
    assert(hv_s2r_freeze_not_byte(not) == (31 << 3 | HV_S2R_FREEZE_PENDING));
    assert(HV_S2R_FREEZE_VERDICTS <= 8);
    return 0;
}
'''
    binary = tmp_path / 'not'
    subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                    '-Wno-unused-parameter', '-I', str(SRC), '-x', 'c', '-', '-o', str(binary)],
                   input=source, text=True, check=True)
    subprocess.run([str(binary)], check=True)
