#!/usr/bin/env python3
"""What analogWrite() stores: cores/arduino/wiring_analog.c, unmodified, compiled by the host's C compiler once as
SAMD21 and once as SAMD51 over peripherals that are plain memory. It proves the arithmetic and the register chosen
only; clocks, synchronization and pin muxing are a hardware run's evidence."""
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DAC, TCC, TC, GPIO = range(4)  # indexes of g_APinDescription below
BITS = (8, 10, 12, 16)

ARDUINO_H = r'''
#include <stdbool.h>
#include <stdint.h>

// One register type with every field the core names; .bit and .reg are separate storage, so nothing is ever busy.
typedef struct {
  uint32_t reg;
  struct {
    uint32_t CC0, CC1, CTRLB, DATA0, DATA1, ENABLE, GAIN, LUPD, MUXPOS, PER, READY0, READY1, REFSEL, RESRDY, RESSEL,
             SEL, START, STOP, SWRST, SYNCBUSY, VREFOE, WAVE;
  } bit;
} Reg;
typedef struct { Reg CTRLA, CTRLB, INPUTCTRL, INTFLAG, REFCTRL, RESULT, STATUS, SWTRIG, SYNCBUSY; } Adc;
typedef struct { Reg CC[2], CTRLA, PER, STATUS, SYNCBUSY, WAVE; } TcCount;

#ifdef __SAMD51__
enum { TCC_INST_NUM = 5, TC_INST_NUM = 8 };
typedef struct { Reg CTRLA, DACCTRL[2], DATA[2], STATUS, SYNCBUSY; } Dac;
typedef struct { TcCount COUNT8; } Tc;
typedef struct { Reg CC[2], CCBUF[2], CTRLA, CTRLBCLR, PER, STATUS, SYNCBUSY, WAVE; } Tcc;
static Adc adc0, adc1;
static struct { Reg VREF; } supc;
static const uint32_t GCLK_CLKCTRL_IDs[TCC_INST_NUM + TC_INST_NUM];
#define ADC0 (&adc0)
#define ADC1 (&adc1)
#define SUPC (&supc)
#else
enum { TCC_INST_NUM = 3, TC_INST_NUM = 5 };
typedef struct { Reg CTRLA, DATA, STATUS; } Dac;
typedef struct { TcCount COUNT16; } Tc;
typedef struct { Reg CC[2], CCB[2], CTRLA, CTRLBCLR, CTRLBSET, PER, SYNCBUSY, WAVE; } Tcc;
static Adc adc;
#define ADC (&adc)
#endif
static Dac dac;
static Tc tc;
static Tcc tcc;
static struct { Reg CLKCTRL, PCHCTRL[1], STATUS; } gclk;
#define DAC (&dac)
#define GCLK (&gclk)

// Written to registers no case reads.
enum {
  ADC_CTRLB_RESSEL_8BIT_Val, ADC_CTRLB_RESSEL_10BIT_Val, ADC_CTRLB_RESSEL_12BIT_Val, ADC_INPUTCTRL_GAIN_1X_Val,
  ADC_INPUTCTRL_GAIN_DIV2_Val, ADC_INTFLAG_RESRDY, ADC_REFCTRL_REFSEL_AREFA_Val, ADC_REFCTRL_REFSEL_INT1V_Val,
  ADC_REFCTRL_REFSEL_INTREF_Val, ADC_REFCTRL_REFSEL_INTVCC0_Val, ADC_REFCTRL_REFSEL_INTVCC1_Val, ADC_SYNCBUSY_CTRLB,
  ADC_SYNCBUSY_ENABLE, ADC_SYNCBUSY_INPUTCTRL, ADC_SYNCBUSY_REFCTRL, GCLK_CLKCTRL_CLKEN, GCLK_CLKCTRL_GEN_GCLK0,
  GCLK_PCHCTRL_CHEN_Pos, GCLK_PCHCTRL_GEN_GCLK0_Val, GCM_TC4_TC5, GCM_TC6_TC7, GCM_TCC0_TCC1, GCM_TCC2_TC3,
  SUPC_VREF_SEL_1V0_Val, SUPC_VREF_SEL_1V1_Val, SUPC_VREF_SEL_1V2_Val, SUPC_VREF_SEL_1V25_Val, SUPC_VREF_SEL_2V0_Val,
  SUPC_VREF_SEL_2V2_Val, SUPC_VREF_SEL_2V4_Val, SUPC_VREF_SEL_2V5_Val, TCC_CTRLA_PRESCALER_DIV256,
  TCC_CTRLA_PRESCSYNC_GCLK, TCC_SYNCBUSY_MASK, TCC_WAVE_WAVEGEN_NPWM, TC_CTRLA_MODE_COUNT8, TC_CTRLA_MODE_COUNT16,
  TC_CTRLA_PRESCALER_DIV256, TC_CTRLA_WAVEGEN_NPWM, TC_WAVE_WAVEGEN_NPWM,
};
#define GCLK_CLKCTRL_ID(id) (id)
#define TCC_SYNCBUSY_CC(channels) (channels)

typedef enum {
  AR_DEFAULT, AR_EXTERNAL, AR_INTERNAL1V0, AR_INTERNAL1V1, AR_INTERNAL1V2, AR_INTERNAL1V25, AR_INTERNAL1V65,
  AR_INTERNAL2V0, AR_INTERNAL2V2, AR_INTERNAL2V23, AR_INTERNAL2V4, AR_INTERNAL2V5,
} eAnalogReference;
enum { LOW, HIGH, OUTPUT };
enum { PIO_ANALOG, PIO_TIMER, PIO_TIMER_ALT, PIO_TCC_PDEC };
enum {
  PIN_ATTR_ANALOG = 1, PIN_ATTR_ANALOG_ALT = 2, PIN_ATTR_PWM = 4, PIN_ATTR_TIMER = 8, PIN_ATTR_TIMER_ALT = 16,
  PIN_ATTR_PWM_E = 32, PIN_ATTR_PWM_F = 64, PIN_ATTR_PWM_G = 128,
  PWM_PIN = PIN_ATTR_PWM | PIN_ATTR_TIMER | PIN_ATTR_PWM_E,
};
#define ARDUINO_SAMD_VARIANT_COMPLIANCE 10610
#define GetTCNumber(x) ((x) >> 8)
#define GetTCChannelNumber(x) ((x) & 0xff)
#define GetTC(x) (GetTCNumber(x) < TCC_INST_NUM ? (void *)&tcc : (void *)&tc)

typedef struct { uint32_t ulPinAttribute, ulPWMChannel, ulADCChannelNumber; } PinDescription;
static const PinDescription g_APinDescription[] = {
  {PIN_ATTR_ANALOG}, {PWM_PIN, 0 << 8 | 1}, {PWM_PIN, TCC_INST_NUM << 8 | 1}, {0},
};
enum { PIN_DAC0 = 0, A0 = 0, PIN_DAC1 = 4 };

static uint32_t pinLevel;
static void pinMode(uint32_t pin, uint32_t mode) { (void)pin; (void)mode; }
static void digitalWrite(uint32_t pin, uint32_t level) { (void)pin; pinLevel = level; }
static void pinPeripheral(uint32_t pin, uint32_t function) { (void)pin; (void)function; }
static void delayMicroseconds(uint32_t us) { (void)us; }
'''

MAIN_C = r'''
#include "wiring_analog.c"
#include <stdio.h>
#include <stdlib.h>

static const struct { const char *name; uint32_t *value; } outputs[] = {
#ifdef __SAMD51__
  {"DATA", &dac.DATA[0].reg}, {"TC.CC", &tc.COUNT8.CC[1].reg}, {"TCC.CCBUF", &tcc.CCBUF[1].reg},
#else
  {"DATA", &dac.DATA.reg}, {"TC.CC", &tc.COUNT16.CC[1].reg}, {"TCC.CCB", &tcc.CCB[1].reg},
#endif
  {"TCC.CC", &tcc.CC[1].reg}, {"PIN", &pinLevel},
};
enum { OUTPUTS = sizeof(outputs) / sizeof(outputs[0]) };

// <resolution, 0 for no analogWriteResolution() call> <pin> <value>...: each write prints only the outputs it stored.
int main(int argc, char **argv)
{
  dac.STATUS.bit.READY0 = 1;
  if (atoi(argv[1])) analogWriteResolution(atoi(argv[1]));
  for (int i = 3; i < argc; i++) {
    for (int o = 0; o < OUTPUTS; o++) *outputs[o].value = UINT32_MAX;
    analogWrite(atoi(argv[2]), atoi(argv[i]));
    for (int o = 0; o < OUTPUTS; o++)
      if (*outputs[o].value != UINT32_MAX) printf("%s=%u ", outputs[o].name, (unsigned)*outputs[o].value);
    printf("\n");
  }
  return 0;
}
'''


class AnalogWrite(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cc = shutil.which('cc') or shutil.which('gcc')
        if not cc:
            raise RuntimeError('no host C compiler (cc or gcc) on PATH')
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.dir = Path(tmp.name)
        # Beside the stubs, since a quoted include searches the including file's own directory first.
        shutil.copy(ROOT / 'cores/arduino/wiring_analog.c', cls.dir)
        (cls.dir / 'Arduino.h').write_text(ARDUINO_H)
        (cls.dir / 'wiring_private.h').write_text('')
        (cls.dir / 'main.c').write_text(MAIN_C)
        for chip in ('SAMD21', 'SAMD51'):
            p = subprocess.run([cc, '-std=gnu11', f'-D__{chip}__', 'main.c', '-o', chip], cwd=cls.dir,
                               capture_output=True, text=True, timeout=60)
            if p.returncode:
                raise RuntimeError(f'{chip}: {p.stderr}')

    def check(self, chip, pin, values, expected, bits=0):
        """One fresh process, since the resolutions and the enabled timers are static in the core."""
        with self.subTest(chip=chip, bits=bits, values=values):
            p = subprocess.run([str(self.dir / chip), *map(str, (bits, pin, *values))], capture_output=True, text=True,
                               timeout=10, check=True)
            self.assertEqual([line.strip() for line in p.stdout.splitlines()], expected)

    def test_samd21_dac(self):
        for bits in BITS:
            self.check('SAMD21', DAC, [1 << (bits - 1)], ['DATA=512'], bits)
        self.check('SAMD21', DAC, [600], ['DATA=600'])

    def test_samd51_tcc_first_and_repeated_write(self):
        for bits in BITS:
            self.check('SAMD51', TCC, [1 << (bits - 1)] * 2, ['TCC.CC=128', 'TCC.CCBUF=128'], bits)
        self.check('SAMD51', TCC, [200, 100], ['TCC.CC=200', 'TCC.CCBUF=100'])

    def test_samd51_tc_first_and_repeated_write(self):
        for bits in BITS:
            self.check('SAMD51', TC, [1 << (bits - 1)] * 2, ['TC.CC=128', 'TC.CC=128'], bits)
        self.check('SAMD51', TC, [200, 100], ['TC.CC=200', 'TC.CC=100'])

    def test_samd51_dac_default(self):
        self.check('SAMD51', DAC, [3000], ['DATA=3000'])

    def test_samd21_pwm_default(self):
        self.check('SAMD21', TCC, [200], [f'TCC.CC={200 << 8}'])
        self.check('SAMD21', TC, [200], [f'TC.CC={200 << 8}'])

    def test_samd51_pin_without_pwm_default(self):
        self.check('SAMD51', GPIO, [127, 128], ['PIN=0', 'PIN=1'])


if __name__ == '__main__':
    unittest.main()
