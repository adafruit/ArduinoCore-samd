#!/usr/bin/env python3
"""recvControl() and armRecvCtrlOUT() of the Arduino USB stack: their text from the real USBCore.cpp, built with the
host's g++. Everything around them is a model: the class, the endpoint buffers and the register driver `usbd`, which has
only the calls they make. Hardware timing and the SETUP stage are not modelled."""
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'cores/arduino/USB/USBCore.cpp'

MODEL = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

uint8_t udd_ep_out_cache_buffer[7][64];
uint8_t host_data[256];
unsigned host_pos, host_len;

struct {
  uint8_t *address;
  uint16_t multi_packet_size, byte_count;
  bool full = true;

  void only_ep0(uint32_t ep) { if (ep != 0) { fputs("uses an endpoint other than 0\n", stderr); exit(1); } }
  void epBank0SetAddress(uint32_t ep, void *addr) { only_ep0(ep); address = (uint8_t *)addr; }
  void epBank0SetMultiPacketSize(uint32_t ep, uint16_t size) { only_ep0(ep); multi_packet_size = size; }
  void epBank0SetByteCount(uint32_t ep, uint16_t count) { only_ep0(ep); byte_count = count; }
  void epBank0ResetReady(uint32_t ep) { only_ep0(ep); full = false; }
  bool epBank0IsReady(uint32_t ep) { only_ep0(ep); return receive(); }
  bool epBank0IsTransferComplete(uint32_t ep) { only_ep0(ep); return receive(); }
  uint16_t epBank0ByteCount(uint32_t ep) { only_ep0(ep); return byte_count; }

  // The host's next packet arrives when the firmware waits for it. BYTE_COUNT is the received length (SAM D21 32.6.2.7,
  // SAM D5x/E5x 38.6.2.7). MULTI_PACKET_SIZE must be a multiple of the endpoint size (32.6.2.8, 38.6.2.8); with any
  // other value the limit below is no documented rule but what a Metro M4 armed with 8 showed: 8 right bytes of 64,
  // wrong ones behind them (0xFF here) and the full length reported.
  bool receive() {
    if (full) return true;
    if (host_pos >= host_len) { fputs("waits for a packet the host never sends\n", stderr); exit(1); }
    unsigned size = host_len - host_pos < 64 ? host_len - host_pos : 64;
    memset(address, 0xFF, 64);
    memcpy(address, host_data + host_pos, size < multi_packet_size ? size : multi_packet_size);
    host_pos += size;
    byte_count = size;
    return full = true;
  }
} usbd;

struct USBDeviceClass {
  uint32_t recvControl(void *data, uint32_t len);
  uint8_t armRecvCtrlOUT(uint32_t ep);
} USBDevice;
'''

# Reads as a sketch does: recvControl() again until the request is complete or a packet is short.
MAIN = r'''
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


def method(name):
    """The definition of USBDeviceClass::name, up to the first closing brace in column 0."""
    found = re.findall(rf'^\w[^\n;]*\bUSBDeviceClass::{name}\([^;{{]*\{{.*?^\}}', SOURCE.read_text(encoding='utf-8'),
                       re.M | re.S)
    if len(found) != 1:
        raise AssertionError(f'{len(found)} definitions of USBDeviceClass::{name}() in {SOURCE}, expected 1')
    return found[0]


class ControlOut(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.exe = Path(tmp.name) / 'main'
        code = '\n'.join([MODEL, method('recvControl'), method('armRecvCtrlOUT'), MAIN])
        out = subprocess.run(['g++', '-std=gnu++11', '-x', 'c++', '-', '-o', str(cls.exe)], input=code,
                             capture_output=True, text=True, timeout=120)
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
