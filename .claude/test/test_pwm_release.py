#!/usr/bin/env python3
"""digitalWrite() ends analogWrite()'s PWM: the core's real wiring_*.c, compiled for the host as SAMD21 and as SAMD51
against registers in memory. What the timers and pads then do is hardware's to show."""
import os
import re
import shlex
import subprocess
import tempfile
import unittest
from pathlib import Path

CORE = Path(__file__).resolve().parents[2] / 'cores' / 'arduino'

# Each peripheral but PORT is one struct of plain registers; @BITS@ is every .bit field wiring_analog.c names.
SAM_H = r'''
#pragma once
#include <stdint.h>

union Reg { uint32_t reg; struct { uint32_t @BITS@; } bit; };
struct Peripheral {
  Reg CTRLA, CTRLB, CTRLBSET, CTRLBCLR, STATUS, SYNCBUSY, INTFLAG, WAVE, PER, CC[8], CCB[8], CCBUF[8];
  Reg REFCTRL, INPUTCTRL, SWTRIG, RESULT, VREF, CLKCTRL, PCHCTRL[64], DACCTRL[2];
#ifdef __SAMD51__
  Reg DATA[2];
#else
  Reg DATA;
#endif
};
typedef Peripheral Adc, Tcc;
union Tc { Peripheral COUNT8, COUNT16; };
static Peripheral stubPeripheral;
#define ADC (&stubPeripheral)
#define ADC0 (&stubPeripheral)
#define ADC1 (&stubPeripheral)
#define DAC (&stubPeripheral)
#define SUPC (&stubPeripheral)
#define GCLK (&stubPeripheral)

// Writing 1s to a SET or CLR register changes DIR or OUT, and reading it returns DIR or OUT
struct Set { uint32_t value; void operator=(uint32_t m) { value |= m; } operator uint32_t() { return value; } };
struct Clr { uint32_t value; void operator=(uint32_t m) { value &= ~m; } operator uint32_t() { return value; } };
static void outWritten(uint32_t mask);
struct OutSet : Set { void operator=(uint32_t m) { outWritten(m); Set::operator=(m); } };
struct OutClr : Clr { void operator=(uint32_t m) { outWritten(m); Clr::operator=(m); } };
struct PortGroup {
  union { struct { uint32_t reg; } DIR; struct { Set reg; } DIRSET; struct { Clr reg; } DIRCLR; };
  union { struct { uint32_t reg; } OUT; struct { OutSet reg; } OUTSET; struct { OutClr reg; } OUTCLR; };
  struct { uint32_t reg; } IN;
  struct { uint8_t reg; } PMUX[16];
  union { uint8_t reg; struct { uint8_t PMUXEN : 1, INEN : 1, PULLEN : 1, : 3, DRVSTR : 1; } bit; } PINCFG[32];
};
static struct { PortGroup Group[4]; } ports;
#define PORT (&ports)
#define PORT_PINCFG_PMUXEN 0x01
#define PORT_PINCFG_INEN 0x02
#define PORT_PINCFG_PULLEN 0x04
#define PORT_PINCFG_DRVSTR 0x40
#define PORT_PMUX_PMUXE(f) ((f) & 0xF)
#define PORT_PMUX_PMUXO(f) (((f) & 0xF) << 4)

#ifdef __SAMD51__
#define TCC_INST_NUM 5
#define TC_INST_NUM 6
#else
#define TCC_INST_NUM 3
#define TC_INST_NUM 3
#endif
'''

TEST_CPP = r'''
#include <stdio.h>
#include <initializer_list>
// sam.h stands in for what these two would include
#define Arduino_h
#define HardwareSerial_h
#include "wiring_constants.h"
#include "WVariant.h"
#include "wiring_digital.h"
#include "wiring_analog.h"
#define A0 14
#define PIN_DAC0 14
#define PIN_DAC1 15
static void delayMicroseconds(uint32_t) {}
#define ARDUINO_SAMD_VARIANT_COMPLIANCE 10610
#include "wiring_private.c"
#include "wiring_digital.c"
#include "wiring_analog.c"

// From the metro_m4 and metro_m0 variants: two channels of one TCC on an even and an odd pin, a TC, another function
#ifdef __SAMD51__
#define TIMER_FUNCTIONS PIO_TIMER, PIO_TIMER_ALT, PIO_TCC_PDEC
const uint32_t GCLK_CLKCTRL_IDs[TCC_INST_NUM + TC_INST_NUM] = {};
const PinDescription g_APinDescription[] = {
  { PORTA, 16, PIO_DIGITAL, PIN_ATTR_PWM_F, No_ADC_Channel, TCC1_CH0, TC2_CH0, EXTERNAL_INT_0 },
  { PORTA, 17, PIO_DIGITAL, PIN_ATTR_PWM_F, No_ADC_Channel, TCC1_CH1, TC2_CH1, EXTERNAL_INT_1 },
  { PORTA, 14, PIO_SERCOM, PIN_ATTR_PWM_E, No_ADC_Channel, TC3_CH0, TC3_CH0, EXTERNAL_INT_14 },
  { PORTA, 21, PIO_DIGITAL, PIN_ATTR_PWM_G, No_ADC_Channel, TCC0_CH1, NOT_ON_TIMER, EXTERNAL_INT_5 },
};
static const uint32_t pwm[] = { PIO_TIMER_ALT, PIO_TIMER_ALT, PIO_TIMER, PIO_TCC_PDEC };
#else
#define TIMER_FUNCTIONS PIO_TIMER, PIO_TIMER_ALT
#define PWM_E (PIN_ATTR_DIGITAL | PIN_ATTR_PWM | PIN_ATTR_TIMER)
#define PWM_F (PIN_ATTR_DIGITAL | PIN_ATTR_PWM | PIN_ATTR_TIMER_ALT)
const PinDescription g_APinDescription[] = {
  { PORTA, 8, PIO_TIMER, PWM_E, No_ADC_Channel, PWM0_CH0, TCC0_CH0, EXTERNAL_INT_NMI },
  { PORTA, 9, PIO_TIMER, PWM_E, No_ADC_Channel, PWM0_CH1, TCC0_CH1, EXTERNAL_INT_9 },
  { PORTA, 18, PIO_TIMER, PWM_E, No_ADC_Channel, PWM3_CH0, TC3_CH0, EXTERNAL_INT_2 },
  { PORTA, 19, PIO_TIMER_ALT, PWM_F, No_ADC_Channel, PWM0_CH3, TCC0_CH3, EXTERNAL_INT_3 },
};
static const uint32_t pwm[] = { PIO_TIMER, PIO_TIMER, PIO_TIMER, PIO_TIMER_ALT };
#endif
static Peripheral timers[TCC_INST_NUM + TC_INST_NUM];
const void *g_apTCInstances[TCC_INST_NUM + TC_INST_NUM];

static uint32_t bitOf(uint32_t reg, uint32_t pin) { return reg >> g_APinDescription[pin].ulPin & 1; }
static uint32_t output(uint32_t pin) { return bitOf(ports.Group[PORTA].DIR.reg, pin); }
static uint32_t level(uint32_t pin) { return bitOf(ports.Group[PORTA].OUT.reg, pin); }
static uint32_t config(uint32_t pin) { return ports.Group[PORTA].PINCFG[g_APinDescription[pin].ulPin].reg; }
static uint32_t muxed(uint32_t pin) { return config(pin) & PORT_PINCFG_PMUXEN; }
static uint32_t function(uint32_t pin) {
  uint32_t n = g_APinDescription[pin].ulPin;
  return n % 2 ? ports.Group[PORTA].PMUX[n / 2].reg >> 4 : ports.Group[PORTA].PMUX[n / 2].reg & 0xF;
}

// Whether the pin was still its peripheral's when OUT was last written
static bool muxedAtOut;
static void outWritten(uint32_t mask) { muxedAtOut = ports.Group[PORTA].PINCFG[__builtin_ctz(mask)].bit.PMUXEN; }

static int failures;
#define CHECK(what, cond) \
  do { if (!(cond)) { failures++; printf("pin %u, %s: %s\n", (unsigned) pin, what, #cond); } } while (0)

static void checkMux(EPioType f, bool released) {
  char what[32];
  snprintf(what, sizeof what, "function %c", 'A' + f);
  for (uint32_t pin = 0; pin < 2; pin++) {
    // the other half of the PMUX register asks for the opposite
    pinPeripheral(pin ^ 1, released ? PIO_SERCOM : PIO_TIMER);
    pinMode(pin, OUTPUT);
    pinPeripheral(pin, f);
    digitalWrite(pin, HIGH);
    CHECK(what, config(pin) == (PORT_PINCFG_INEN | PORT_PINCFG_DRVSTR | (released ? 0 : PORT_PINCFG_PMUXEN)));
    pinMode(pin, INPUT);
    pinPeripheral(pin, f);
    digitalWrite(pin, HIGH);
    CHECK(what, muxed(pin) && !output(pin));
  }
}

int main() {
  for (uint32_t i = 0; i < TCC_INST_NUM + TC_INST_NUM; i++) g_apTCInstances[i] = &timers[i];

  for (uint32_t pin = 0; pin < 4; pin++) {
    analogWrite(pin, 100);
    CHECK("analogWrite", muxed(pin) && function(pin) == pwm[pin]);
    CHECK("analogWrite", output(pin));
  }
  for (uint32_t pin = 0; pin < 4; pin++) {
    Peripheral *timer = (Peripheral *) GetTC(g_APinDescription[pin].ulPWMChannel);
    for (uint32_t val : { HIGH, LOW }) {
      digitalWrite(pin, val);
      CHECK("digitalWrite", muxedAtOut && !muxed(pin));
      CHECK("digitalWrite", level(pin) == val);
      CHECK("digitalWrite", output(pin));
      CHECK("digitalWrite", muxed(pin ^ 1) && timer->CTRLA.bit.ENABLE);
      analogWrite(pin, 100);
      CHECK("analogWrite again", muxed(pin) && function(pin) == pwm[pin]);
    }
  }

  for (EPioType f : { TIMER_FUNCTIONS }) checkMux(f, true);
  for (EPioType f : { PIO_EXTINT, PIO_ANALOG, PIO_SERCOM, PIO_SERCOM_ALT, PIO_COM, PIO_AC_CLK }) checkMux(f, false);
  return failures != 0;
}
'''


def sam_h():
    """SAM_H with the register fields and constants this wiring_analog.c names; no constant's value matters here."""
    text = (CORE / 'wiring_analog.c').read_text()
    bits = dict.fromkeys(['SWRST', 'ENABLE', *re.findall(r'\.bit\.(\w+)', text)])
    names = dict(re.findall(r'\b((?:ADC|DAC|GCLK|SUPC|TCC?)_[A-Z0-9_]+(?:_Val|_Pos)?)\b(\(?)', text))
    return SAM_H.replace('@BITS@', ', '.join(f'{b} : 1' for b in bits)) + ''.join(
        f'#ifndef {n}\n#define {n}{"(...)" if call else ""} 0\n#endif\n' for n, call in names.items())


class PwmRelease(unittest.TestCase):
    def check(self, *defines):
        with tempfile.TemporaryDirectory() as tmp:
            Path(tmp, 'sam.h').write_text(sam_h())
            cxx = shlex.split(os.environ.get('CXX') or 'c++')
            p = subprocess.run([*cxx, '-x', 'c++', '-std=gnu++17', *defines, '-I', tmp, '-iquote', str(CORE), '-',
                                '-o', f'{tmp}/test'], input=TEST_CPP, capture_output=True, text=True, timeout=120)
            self.assertEqual(p.returncode, 0, p.stderr)
            p = subprocess.run([f'{tmp}/test'], capture_output=True, text=True, timeout=10)
            self.assertEqual((p.returncode, p.stdout), (0, ''), p.stdout)

    def test_samd21(self):
        self.check('-D__SAMD21G18A__')

    def test_samd51(self):
        self.check('-D__SAMD51__', '-D__SAMD51J19A__')


if __name__ == '__main__':
    unittest.main()
