#!/usr/bin/env python3
"""analogRead()'s choice of pin: its text from wiring_analog.c compiled by the host's C compiler with each variant's
variant.h and pin table, over a stub ADC. The expectation comes from that table. Pins 0 to 7 are not checked, and the
conversion itself is not modelled: what the ADC does is hardware evidence."""
import re
import subprocess
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import NamedTuple

ROOT = Path(__file__).resolve().parents[2]
VARIANTS = sorted(p.parent.name for p in (ROOT / 'variants').glob('*/variant.cpp'))
NONE = -1   # No_ADC_Channel, no PIN_An, no pin switched to analog

# The J parts are the ones WVariant.h gives every ADC channel and timer name. DAC stays undefined: analogRead() only
# turns it off, after the pin is chosen.
SAM_H = '''
#ifdef __SAMD51__
#define __SAMD51J19A__
#else
#define __SAMD21J18A__
#endif
#define TCC_INST_NUM 5
#define TC_INST_NUM 8
'''

# RESRDY always reads 1 and SYNCBUSY 0, whatever analogRead() writes, so its wait loops end in any register sequence
HARNESS = '''
#include <stdio.h>
#include "variant.h"

typedef struct {
  struct { uint32_t reg; } SYNCBUSY, RESULT;
  struct { uint32_t reg; struct { int RESRDY; } bit; } INTFLAG;
  struct { struct { int MUXPOS; } bit; } INPUTCTRL;
  struct { struct { int ENABLE; } bit; } CTRLA;
  struct { struct { int START; } bit; } SWTRIG;
} Adc;
static Adc unit = { .RESULT.reg = 0x155, .INTFLAG.bit.RESRDY = 1 };
#define ADC (&unit)
#define ADC0 (&unit)
#define ADC1 (&unit)
#define ADC_SYNCBUSY_INPUTCTRL 1
#define ADC_SYNCBUSY_ENABLE 1
#define ADC_INTFLAG_RESRDY 1
#define syncADC()
#define mapResolution(value, from, to) (value)

static int switched;
static void pinPeripheral(uint32_t pin, EPioType type) { (void) type; switched = pin; }

@TABLE@

@ANALOG_READ@

int main(void) {
  int alias[16];
  for (int i = 0; i < 16; i++) alias[i] = -1;
@ALIASES@
  for (int i = 0; i < (int) (sizeof(g_APinDescription) / sizeof(g_APinDescription[0])); i++) {
    const PinDescription *d = &g_APinDescription[i];
    switched = -1;
    int value = i < 8 ? 0 : (int) analogRead(i);
    printf("%d %d %d %d %d %d\\n", d->ulPort, (int) d->ulPin, d->ulADCChannelNumber, i < 16 ? alias[i] : -1,
           switched, value);
  }
  return 0;
}
'''
ALIASES = ''.join(f'#ifdef PIN_A{n}\n  alias[{n}] = PIN_A{n};\n#endif\n' for n in range(8, 16))


class Pin(NamedTuple):
    port: int
    bit: int
    channel: int
    alias: int      # PIN_An for this number n
    switched: int   # the pin analogRead(n) gave to pinPeripheral()
    value: int


def extract(path, start):
    """The one definition in `path` that begins with `start`, up to its closing brace in column 0."""
    found = re.findall(rf'^{re.escape(start)}.*?^\}}', (ROOT / path).read_text(), re.M | re.S)
    if len(found) != 1:
        raise AssertionError(f'{path}: {len(found)} definitions of {start!r}')
    return found[0]


def run(variant):
    source = HARNESS.replace('@TABLE@', extract(f'variants/{variant}/variant.cpp',
                                                'const PinDescription g_APinDescription[') + ';')
    source = source.replace('@ANALOG_READ@', extract('cores/arduino/wiring_analog.c', 'uint32_t analogRead('))
    source = source.replace('@ALIASES@', ALIASES)
    with tempfile.TemporaryDirectory() as tmp:
        Path(tmp, 'sam.h').write_text(SAM_H)
        Path(tmp, 'main.c').write_text(source)
        cmd = ['cc', '-w', f'-I{tmp}', f'-I{ROOT / "variants" / variant}', f'-I{ROOT / "cores/arduino"}',
               f'{tmp}/main.c', '-o', f'{tmp}/main']
        if 'm4' in variant:   # in the name of every SAMD51 variant and of no SAMD21 one
            cmd.append('-D__SAMD51__')
        build = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        if build.returncode:
            raise AssertionError(f'{variant} does not compile:\n{build.stderr}')
        out = subprocess.run([f'{tmp}/main'], capture_output=True, text=True, timeout=10, check=True).stdout
    return [Pin(*map(int, line.split())) for line in out.splitlines()]


def target(pins, n):
    """The pin analogRead(n) has to read: n if it has a channel, else An if the variant defines it; NONE without one."""
    chosen = n if pins[n].channel != NONE or pins[n].alias == NONE else pins[n].alias
    return chosen if pins[chosen].channel != NONE else NONE


class AnalogRead(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with ThreadPoolExecutor(4) as pool:
            cls.pins = dict(zip(VARIANTS, pool.map(run, VARIANTS)))

    def test_a_pin_with_a_channel_is_read_itself_else_its_analog_input(self):
        for variant, pins in self.pins.items():
            with self.subTest(variant):
                expected = {n: target(pins, n) for n in range(8, len(pins)) if target(pins, n) != NONE}
                self.assertEqual({n: pins[n].switched for n in expected}, expected)

    def test_without_a_channel_no_pin_is_switched_and_0_is_returned(self):
        for variant, pins in self.pins.items():
            with self.subTest(variant):
                expected = {n: (NONE, 0) for n in range(8, len(pins)) if target(pins, n) == NONE}
                self.assertEqual({n: (pins[n].switched, pins[n].value) for n in expected}, expected)

    def test_grand_central_8_to_15_are_a8_to_a15(self):
        pins = self.pins['grand_central_m4']
        pads = [pins[pin.switched] for pin in pins[8:16] if pin.switched != NONE]
        self.assertEqual([f'P{"ABCD"[p.port]}{p.bit:02}' for p in pads],
                         ['PB05', 'PB06', 'PB07', 'PB08', 'PB09', 'PA04', 'PA06', 'PA07'])


if __name__ == '__main__':
    unittest.main()
