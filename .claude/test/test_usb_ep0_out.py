#!/usr/bin/env python3
"""recvControl() of the Arduino USB stack: the real USBCore.cpp and SAMD21_USBDevice.h, built with the host's g++ for
SAMD21 against a model of endpoint 0's OUT bank. Hardware timing and the SETUP stage are not modelled."""
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

# Any stands for the registers recvControl() does not use: declared, never defined, so using one fails the link.
ARDUINO_H = r'''
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct Any {
  static Any reg, bit, ADDEN, APBBMASK, BK0RDY, BK1RDY, CLKCTRL, CTRLA, CTRLB, DADD, DETACH, ENABLE, EORST, EPCFG,
    EPINTENCLR, EPINTENSET, EPINTSMRY, EPSTATUSSET, EPTYPE0, EPTYPE1, FNUM, Group, INTENCLR, INTENSET, INTFLAG, MODE,
    PINCFG, PMUX, PMUXEN, RUNSTDBY, RXSTP, SOF, SPDCONF, STALL0, STALL1, STALLRQ0, STALLRQ1, STATUS, SYNCBUSY, TRCPT0,
    TRCPT1, UPRSM;
  operator unsigned() const;
  Any &operator[](unsigned);
  template <class T> void operator=(T);
  template <class T> void operator|=(T);
  template <class T> void operator&=(T);
};
extern Any *GCLK, *PM, *PORT, GCLK_CLKCTRL_CLKEN, GCLK_CLKCTRL_GEN_GCLK0, MUX_PA24G_USB_DM, MUX_PA25G_USB_DP,
  PIN_PA24G_USB_DM, PIN_PA25G_USB_DP, PM_APBBMASK_USB, USB_CTRLA_MODE_DEVICE_Val, USB_CTRLA_MODE_HOST_Val,
  USB_DEVICE_CTRLB_SPDCONF_FS_Val, USB_DEVICE_CTRLB_SPDCONF_LS_Val, USB_DEVICE_CTRLB_SPDCONF_HS_Val,
  USB_DEVICE_CTRLB_SPDCONF_HSTM_Val, USB_DEVICE_INTFLAG_EORST, USB_DEVICE_INTFLAG_SOF, USB_DEVICE_EPINTFLAG_RXSTP;
unsigned GCLK_CLKCTRL_ID(int), USB_DEVICE_EPINTFLAG_STALL(int), USB_DEVICE_EPINTFLAG_TRCPT(int),
  USB_DEVICE_EPSTATUSSET_STALLRQ(int), microsecondsToClockCycles(unsigned), __get_PRIMASK();
enum IRQn_Type { USB_IRQn };
void NVIC_SetPriority(IRQn_Type, unsigned), NVIC_EnableIRQ(IRQn_Type), USB_SetHandler(void (*)()), __disable_irq(),
  __enable_irq(), __ISB();

#define USB_EPT_NUM 8
struct UsbDeviceDescriptor {
  struct {
    struct { uint32_t reg; } ADDR;
    struct { struct { uint32_t BYTE_COUNT : 14, MULTI_PACKET_SIZE : 14, SIZE : 3, AUTO_ZLP : 1; } bit; } PCKSIZE;
  } DeviceDescBank[2];
  inline static UsbDeviceDescriptor *ep0;
  UsbDeviceDescriptor() { if (!ep0) ep0 = this; }
};

uint8_t host_data[256];
unsigned host_pos, host_len;
bool bank_full = true;

// The host's next packet arrives when the firmware waits for it. BYTE_COUNT is the received length (SAM D21 32.6.2.7,
// SAM D5x/E5x 38.6.2.7). MULTI_PACKET_SIZE must be a multiple of the endpoint size (32.6.2.8, 38.6.2.8); with any
// other value the limit below is no documented rule but what a Metro M4 armed with 8 showed: 8 right bytes of 64, wrong
// ones behind them (0xFF here) and the full length reported.
bool receive() {
  if (bank_full) return true;
  if (host_pos >= host_len) { fputs("waits for a packet the host never sends\n", stderr); exit(1); }
  auto &bank = UsbDeviceDescriptor::ep0->DeviceDescBank[0];
  uint8_t *buffer = (uint8_t *)(uintptr_t)bank.ADDR.reg;
  unsigned size = host_len - host_pos < 64 ? host_len - host_pos : 64, limit = bank.PCKSIZE.bit.MULTI_PACKET_SIZE;
  memset(buffer, 0xFF, 64);
  memcpy(buffer, host_data + host_pos, size < limit ? size : limit);
  host_pos += size;
  bank.PCKSIZE.bit.BYTE_COUNT = size;
  return bank_full = true;
}

struct Receive { operator bool() { return receive(); } };
struct Arm { void operator=(int) { bank_full = false; } };
struct Endpoint : Any {
  struct { struct : Any { Receive BK0RDY; } bit; } EPSTATUS;
  struct { struct : Any { Arm BK0RDY; } bit; } EPSTATUSCLR;
  struct : Any { struct : Any { Receive TRCPT0; } bit; } EPINTFLAG;
};
struct UsbDevice : Any { Endpoint DeviceEndpoint[USB_EPT_NUM]; };
struct { UsbDevice DEVICE; } usb_registers;
#define USB (&usb_registers)

#include "USB/USBDesc.h"
#include "USB/USBCore.h"
#include "USB/USBAPI.h"
'''

# Reads as a sketch does: recvControl() again until the request is complete or a packet is short.
MAIN_CPP = r'''
#include "USB/USBCore.cpp"

int main(int, char **argv) {
  host_len = atoi(argv[1]);
  unsigned len = atoi(argv[2]), got = 0, n;
  for (unsigned i = 0; i < host_len; i++) host_data[i] = i + 1;
  uint8_t data[512];
  memset(data, 0xEE, sizeof(data));
  do got += n = USBDevice.recvControl(data + got, len - got); while (n == 64 && got < len);
  printf("%u ", got);
  for (uint8_t byte : data) printf("%02x", byte);
}
'''


class ControlOut(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        d = Path(tmp.name)
        (d / 'Arduino.h').write_text(ARDUINO_H)
        (d / 'main.cpp').write_text(MAIN_CPP)
        cls.exe = d / 'main'
        # The driver keeps buffer addresses in 32 bits: -fpermissive takes the cast, -no-pie keeps them below 4 GB.
        # A jump table in .rodata would keep unused functions from --gc-sections.
        flags = ('-std=gnu++17 -w -fpermissive -no-pie -ffunction-sections -fno-jump-tables -Wl,--gc-sections '
                 '-DUSBCON -D__SAMD21G18A__ -DUSB_VID=0x239A -DUSB_PID=0x8013').split()
        out = subprocess.run(['g++', *flags, f'-I{d}', f'-I{ROOT / "cores/arduino"}', str(d / 'main.cpp'), '-o',
                              str(cls.exe)], capture_output=True, text=True, timeout=120)
        if out.returncode:
            raise AssertionError(f'g++ failed:\n{out.stderr[:4000]}')

    def check(self, sent, length):
        with self.subTest(sent=sent, len=length):
            out = subprocess.run([self.exe, str(sent), str(length)], capture_output=True, text=True, timeout=10)
            self.assertEqual(out.returncode, 0, out.stderr)
            count, data = out.stdout.split()
            want = bytes(range(1, min(sent, length) + 1))
            self.assertEqual(int(count), len(want))
            self.assertEqual(data, want.ljust(512, b'\xee').hex())

    def test_one_packet_arrives_intact(self):
        for size in range(1, 65):
            self.check(size, size)

    def test_a_longer_request_is_read_in_a_loop(self):
        for size in (65, 128, 200):
            self.check(size, size)

    def test_a_smaller_buffer_is_not_overrun(self):
        for length in (1, 7, 63):
            self.check(64, length)

    def test_nothing_is_written_past_the_received_bytes(self):
        for size in (1, 7, 63):
            self.check(size, 256)


if __name__ == '__main__':
    unittest.main()
