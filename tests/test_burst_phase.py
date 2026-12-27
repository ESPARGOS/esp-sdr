"""CAPPHASE start alignment (issue #27) against a simulated microsecond clock."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

PROGRAM = r'''
#include <assert.h>
#include <stdint.h>
/* Every read of the clock takes one microsecond; `stall` adds a one-off
 * delay at a chosen time, standing in for an interrupt or a higher-priority
 * task during the coarse wait. */
static int64_t now_us, stall_at = -1, stall_us, last_read = -1;
static unsigned stalls_left;
static int64_t fake_now(void) {
    if (stalls_left && now_us % 1000 == 475) {
        now_us += 60;
        stalls_left--;
    }
    if (now_us == stall_at) now_us += stall_us;
    last_read = now_us;
    return now_us++;
}
static uint32_t random_value;
static int locked = 0;
static int64_t locked_at, longest_lock;
#define BURST_PHASE_NOW() fake_now()
#define BURST_PHASE_RANDOM() random_value
#define BURST_PHASE_LOCK() (assert(!locked), locked = 1, locked_at = now_us)
#define BURST_PHASE_UNLOCK() \
    (assert(locked), locked = 0, longest_lock = now_us - locked_at > longest_lock ? now_us - locked_at : longest_lock)
#include "burst_phase.h"

/* One capture as a backend runs it; returns the trigger time: the clock
 * value that ended the wait, or the current time if there was no wait. */
static int64_t trigger(bool prepare_first) {
    burst_phase_arm();
    bool waits = burst_phase.armed;
    if (prepare_first) {
        do {
            assert(burst_phase_prepare());
        } while (!burst_phase_try_begin());
    } else {
        assert(burst_phase_begin());
    }
    int64_t at = waits ? last_read : now_us; /* the trigger register write */
    burst_phase_end();
    burst_phase_disarm();
    assert(!locked && !burst_phase.armed && !burst_phase.active);
    return at;
}

int main(void) {
    /* The grid arithmetic. */
    assert(burst_phase_next(0, 0) == 1000);
    assert(burst_phase_next(0, 500) == 500);
    assert(burst_phase_next(469, 500) == 500);
    assert(burst_phase_next(470, 500) == 500);
    assert(burst_phase_next(471, 500) == 1500);
    assert(burst_phase_next(123456789, 999) == 123456999);
    for (int64_t now = 0; now < 5000; now += 7)
        for (unsigned offset = 0; offset < 1000; offset += 37) {
            int64_t t = burst_phase_next(now, offset);
            assert(t % 1000 == offset && t >= now + BURST_PHASE_LEAD_US && t < now + BURST_PHASE_LEAD_US + 1000);
        }

    /* OFF: no wait, no critical section. */
    char answer[40];
    now_us = 12345;
    int64_t at = trigger(false);
    assert(at == 12345 && longest_lock == 0);

    /* FIXED: the trigger lands exactly on the offset, from any start time,
     * with and without a separate prepare step, and interrupts are only
     * disabled for the guard time. */
    for (unsigned offset = 0; offset < 1000; offset += 111) {
        char line[32];
        snprintf(line, sizeof(line), "CAPPHASE FIXED %u", offset);
        assert(burst_phase_command(line, answer, sizeof(answer)));
        for (int64_t start = 1000000; start < 1002000; start += 13) {
            now_us = start;
            longest_lock = 0;
            at = trigger(start & 1);
            assert(at % 1000 == offset);
            assert(at >= start + BURST_PHASE_LEAD_US && at <= start + BURST_PHASE_LEAD_US + 1000);
            assert(longest_lock > 0 && longest_lock <= BURST_PHASE_GUARD_US + 2);
        }
    }

    /* A stall during the coarse wait that runs past the target: the phase is
     * kept and the next grid point is used, never a late trigger. */
    assert(burst_phase_command("CAPPHASE FIXED 500", answer, sizeof(answer)));
    now_us = 2000000;
    stall_at = 2000100;
    stall_us = 600;
    at = trigger(false);
    assert(at == 2001500);
    assert(longest_lock <= BURST_PHASE_GUARD_US + 2);
    stall_at = -1;

    /* An interrupt at the same offset every millisecond must not block
     * the command loop. The next capture has a fresh retry budget. */
    now_us = 2100000;
    stalls_left = 5;
    burst_phase_arm();
    assert(!burst_phase_begin());
    assert(stalls_left == 1 && !locked && !burst_phase.active);
    burst_phase_disarm();
    now_us = 2200000;
    stalls_left = 3;
    assert(trigger(true) == 2203500);
    assert(longest_lock <= BURST_PHASE_GUARD_US + 2);

    /* RANDOM: the offset follows the random source. */
    assert(burst_phase_command("CAPPHASE RANDOM", answer, sizeof(answer)));
    for (uint32_t r = 0; r < 5000; r += 7) {
        random_value = r * 2654435761u;
        now_us = 3000000 + r * 3;
        at = trigger(r & 1);
        assert(at % 1000 == random_value % 1000);
    }

    /* end() without begin() (backend error paths) is harmless. */
    burst_phase_end();
    assert(!locked);
    return 0;
}
'''


class BurstPhase(unittest.TestCase):
    @unittest.skipUnless(shutil.which('cc'), 'Host C compiler unavailable')
    def test_alignment(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'phase.c'
            source.write_text(PROGRAM)
            binary = Path(directory) / 'phase'
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                            '-fsanitize=address,undefined', '-fno-sanitize-recover=undefined',
                            '-I' + str(ROOT / 'main/common'), str(source), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True, env={'ASAN_OPTIONS': 'detect_leaks=0'})


if __name__ == '__main__':
    unittest.main()
