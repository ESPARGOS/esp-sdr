"""Host tests of the production T-Display controls, bin mapping and history."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

TARGET = Path(__file__).resolve().parents[1] / 'main/targets/esp32s3'


@unittest.skipUnless(shutil.which('cc'), 'Host C compiler unavailable')
class TDisplay(unittest.TestCase):
    def test_controls_and_display(self):
        harness = r'''
#include "analyser.h"
#include <assert.h>
#include <string.h>
static analyser_view_t v;
static analyser_controls_t c = {.mhz = 2442, .span = 80};
static void press(uint32_t t, bool right, unsigned ms) {
    assert(!analyser_buttons(&c, t, !right, right));
    assert(!analyser_buttons(&c, t+26, !right, right));
    assert(analyser_buttons(&c, t+ms, !right, right) == (ms >= 676));
    assert(!analyser_buttons(&c, t+ms+5, false, false));
    assert(analyser_buttons(&c, t+ms+31, false, false) == (ms < 676));
}
int main(void) {
    assert(!analyser_buttons(&c, 1, true, false));
    assert(!analyser_buttons(&c, 8, false, false));
    assert(!analyser_buttons(&c, 40, false, false));
    assert(c.mhz == 2442);
    press(100, false, 90); assert(c.mhz == 2437);
    press(300, true, 90); assert(c.mhz == 2442);
    press(500, false, 800); assert(c.span == 40 && c.mhz == 2442);
    press(1500, false, 800); assert(c.span == 16);
    press(2500, false, 800); assert(c.span == 80);
    press(3500, true, 800); assert(c.frozen);
    press(4500, true, 800); assert(!c.frozen);
    c.mhz = 2402;
    press(UINT32_MAX - 38, false, 100); assert(c.mhz == 2482);
    press(200, true, 100); assert(c.mhz == 2402);
    c.mhz = 2442;
    v.bins[256] = 121; v.bins[768] = 110; v.bins[0] = 60;
    analyser_add(&v, &c);
    assert(v.row[80] == 121 && v.row[240] == 110 && v.row[160] == 60);
    assert(v.strongest_khz == 2422000);
    memset(v.bins, 0, sizeof(v.bins));
    v.bins[768] = 129;
    analyser_add(&v, &c);
    assert(v.row[80] == 121 && v.row[240] == 129);
    analyser_draw(&v, &c, true, NULL);
    assert(v.peak_khz == 2462000 && v.peak_dbfs == -20);
    assert(v.row[80] == 0 && v.trace[80] == 121 && v.peak[80] == 121);
    uint16_t previous = v.pixels[91][80];
    analyser_draw(&v, &c, false, "HOST");
    assert(v.pixels[91][80] == previous);
    analyser_draw(&v, &c, true, NULL);
    assert(v.pixels[92][80] == previous && v.pixels[91][80] != previous);
    assert(v.peak[80] == 120);
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / 'display.c'
            binary = Path(tmp) / 'display'
            source.write_text(harness)
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-I' + str(TARGET),
                            str(source), str(TARGET / 'analyser.c'), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
