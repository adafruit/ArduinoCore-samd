/*
  Copyright (c) 2016 Arduino LLC.  All right reserved.

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
  See the GNU Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

#include <Arduino.h>
#include <wiring_private.h>

#if defined(__SAMD51__)

#include "utility/SAMD51_I2SDevice.h"

static I2SDevice_SAMD51 i2sd(*I2S);

#else

#include "utility/SAMD21_I2SDevice.h"

static I2SDevice_SAMD21G18x i2sd(*I2S);

#endif

#include "I2S.h"

#ifdef USE_TINYUSB
// For Serial when selecting TinyUSB; the Arduino builder discovers and links
// the library from this include. PlatformIO never resolves it (framework-
// bundled libraries get no lib_deps include paths), so skip it there.
#ifndef PLATFORMIO
#include <Adafruit_TinyUSB.h>
#endif
#endif


int I2SClass::_beginCount = 0;

I2SClass::I2SClass(uint8_t deviceIndex, uint8_t clockGenerator, uint8_t sdPin, uint8_t sckPin, uint8_t fsPin) :
  _deviceIndex(deviceIndex),
  _clockGenerator(clockGenerator),
  _sdPin(sdPin),
  _sckPin(sckPin),
  _fsPin(fsPin),

  _state(I2S_STATE_IDLE),
  _dmaDescriptor(NULL),
  _bitsPerSample(0),
  _dmaTransferInProgress(false),
  _callbacksPending(0),

  _onTransmit(NULL),
  _onReceive(NULL)
{
}

int I2SClass::begin(int mode, long sampleRate, int bitsPerSample)
{
  // master mode (driving clock and frame select pins - output)
  return begin(mode, sampleRate, bitsPerSample, true);
}

int I2SClass::begin(int mode, int bitsPerSample)
{
  // slave mode (not driving clock and frame select pin - input)
  return begin(mode, 0, bitsPerSample, false);
}

int I2SClass::begin(int mode, long sampleRate, int bitsPerSample, bool driveClock)
{
  if (_state != I2S_STATE_IDLE) {
    return 0;
  }

  switch (mode) {
    case I2S_PHILIPS_MODE:
    case I2S_RIGHT_JUSTIFIED_MODE:
    case I2S_LEFT_JUSTIFIED_MODE:
      break;

    default:
      // invalid mode
      return 0;
  }

  switch (bitsPerSample) {
    case 8:
    case 16:
    case 32:
      _bitsPerSample = bitsPerSample;
      break;

    default:
      // invalid bits per sample
      return 0;
  }

  // try to allocate a DMA channel, end() keeps it for the next begin()
  if (_dma.allocate() != DMA_STATUS_OK) {
    // no DMA channel available
    return 0;
  }

  _dma.setAction(DMA_TRIGGER_ACTON_BEAT);
  _dma.setCallback(I2SClass::onDmaTransferComplete);

  if (_dmaDescriptor == NULL) {
    // addresses, count, increments and beat size are set later
    _dmaDescriptor = _dma.addDescriptor(NULL, NULL);
    if (_dmaDescriptor == NULL) {
      return 0;
    }
  }

  _dmaDescriptor->BTCTRL.bit.BEATSIZE = (bitsPerSample == 32) ? DMA_BEAT_SIZE_WORD :
                                        (bitsPerSample == 16) ? DMA_BEAT_SIZE_HWORD : DMA_BEAT_SIZE_BYTE;

  // for the user's callbacks, at the priority of the DMA interrupt
  NVIC_SetPriority(I2S_IRQn, (1 << __NVIC_PRIO_BITS) - 1);
  NVIC_EnableIRQ(I2S_IRQn);

  if (_beginCount == 0) {
    // enable the I2S interface
#if defined(__SAMD51__)
    MCLK->APBDMASK.reg |= MCLK_APBDMASK_I2S;
#else
    PM->APBCMASK.reg |= PM_APBCMASK_I2S;
#endif

    // reset the device
    i2sd.reset();
  }

  _beginCount++;

  if (driveClock) {
    // set up clock
    enableClock(sampleRate * 2 * bitsPerSample);

    i2sd.setSerialClockSelectMasterClockDiv(_deviceIndex);
    i2sd.setFrameSyncSelectSerialClockDiv(_deviceIndex);
  } else {
    // use input signal from SCK and FS pins
    i2sd.setSerialClockSelectPin(_deviceIndex);
    i2sd.setFrameSyncSelectPin(_deviceIndex);
  }

  // disable device before continuing
  i2sd.disable();

  if (mode == I2S_PHILIPS_MODE) {
    i2sd.set1BitDelay(_deviceIndex);
  } else {
    i2sd.set0BitDelay(_deviceIndex);
  }
  i2sd.setNumberOfSlots(_deviceIndex, 1);
  i2sd.setSlotSize(_deviceIndex, bitsPerSample);
  i2sd.setDataSize(_deviceIndex, bitsPerSample);

  pinPeripheral(_sckPin, PIO_COM);
  pinPeripheral(_fsPin, PIO_COM);

  if (mode == I2S_RIGHT_JUSTIFIED_MODE) {
    i2sd.setSlotAdjustedRight(_deviceIndex);
  } else {
    i2sd.setSlotAdjustedLeft(_deviceIndex);
  }

  i2sd.setClockUnit(_deviceIndex);

  pinPeripheral(_sdPin, PIO_COM);

  // done configure enable
  i2sd.enable();

  _doubleBuffer.reset();

  return 1;
}

void I2SClass::end()
{
  // first, so that a transfer completing now does not start another one
  _state = I2S_STATE_IDLE;

  if (_dmaDescriptor != NULL) {
    _dma.abort();
  }

  _dmaTransferInProgress = false;
  _callbacksPending = 0;

  i2sd.disableSerializer(_deviceIndex);
  i2sd.disableClockUnit(_deviceIndex);

  // set the pins back to input mode
  pinMode(_sdPin, INPUT);
  pinMode(_fsPin, INPUT);
  pinMode(_sckPin, INPUT);

  disableClock();

  _beginCount--;

  if (_beginCount == 0) {
    i2sd.disable();

    // disable the I2S interface
#if defined(__SAMD51__)
  MCLK->APBDMASK.reg &= ~(MCLK_APBDMASK_I2S);
#else
    PM->APBCMASK.reg &= ~PM_APBCMASK_I2S;
#endif
  }
}

int I2SClass::available()
{
  if (_state != I2S_STATE_RECEIVER) {
    enableReceiver();
  }

  uint8_t enableInterrupts = ((__get_PRIMASK() & 0x1) == 0);
  size_t avail;

  // disable interrupts,
  __disable_irq();

  avail = _doubleBuffer.available();

  if (_dmaTransferInProgress == false && _doubleBuffer.available() == 0 &&
      startDma(i2sd.data(_deviceIndex), _doubleBuffer.data(), _doubleBuffer.availableForWrite())) {
    // no DMA transfer in progress, started a receive process
    _dmaTransferInProgress = true;

    // switch to the next buffer for user output (will be empty)
    _doubleBuffer.swap();
  }

  if (enableInterrupts) {
    // re-enable the interrupts
    __enable_irq();
  }

  return avail;
}

union i2s_sample_t {
  uint8_t b8;
  int16_t b16;
  int32_t b32;
};

int I2SClass::read()
{
  i2s_sample_t sample;

  sample.b32 = 0;

  read(&sample, _bitsPerSample / 8);

  if (_bitsPerSample == 32) {
    return sample.b32;
  } else if (_bitsPerSample == 16) {
    return sample.b16;
  } else if (_bitsPerSample == 8) {
    return sample.b8;
  } else {
    return 0;
  }
}

int I2SClass::peek()
{
  uint8_t enableInterrupts = ((__get_PRIMASK() & 0x1) == 0);
  i2s_sample_t sample;

  sample.b32 = 0;

  // disable interrupts,
  __disable_irq();

  _doubleBuffer.peek(&sample, _bitsPerSample / 8);

  if (enableInterrupts) {
    // re-enable the interrupts
    __enable_irq();
  }

  if (_bitsPerSample == 32) {
    return sample.b32;
  } else if (_bitsPerSample == 16) {
    return sample.b16;
  } else if (_bitsPerSample == 8) {
    return sample.b8;
  } else {
    return 0;
  }
}

void I2SClass::flush()
{
  // do nothing, writes are DMA triggered
}

size_t I2SClass::write(uint8_t data)
{
  return write((int32_t)data);
}

size_t I2SClass::write(const uint8_t *buffer, size_t size)
{
  return write((const void*)buffer, size);
}

int I2SClass::availableForWrite()
{
  if (_state != I2S_STATE_TRANSMITTER) {
    enableTransmitter();
  }

  uint8_t enableInterrupts = ((__get_PRIMASK() & 0x1) == 0);
  size_t space;

  // disable interrupts,
  __disable_irq();

  space = _doubleBuffer.availableForWrite();

  if (enableInterrupts) {
    // re-enable the interrupts
    __enable_irq();
  }

  return space;
}

int I2SClass::read(void* buffer, size_t size)
{
  if (_state != I2S_STATE_RECEIVER) {
    enableReceiver();
  }

  uint8_t enableInterrupts = ((__get_PRIMASK() & 0x1) == 0);

  // disable interrupts,
  __disable_irq();

  int read = _doubleBuffer.read(buffer, size);

  if (_dmaTransferInProgress == false && _doubleBuffer.available() == 0 &&
      startDma(i2sd.data(_deviceIndex), _doubleBuffer.data(), _doubleBuffer.availableForWrite())) {
    // no DMA transfer in progress, started a receive process
    _dmaTransferInProgress = true;

    // switch to the next buffer for user output (will be empty)
    _doubleBuffer.swap();
  }

  if (enableInterrupts) {
    // re-enable the interrupts
    __enable_irq();
  }

  return read;
}

size_t I2SClass::write(int sample)
{
  return write((int32_t)sample);
}

size_t I2SClass::write(int32_t sample)
{
  if (_state != I2S_STATE_TRANSMITTER) {
    enableTransmitter();
  }

  // this is a blocking write
  while(!i2sd.txReady(_deviceIndex));

  i2sd.writeData(_deviceIndex, sample);

  i2sd.clearTxReady(_deviceIndex);

  return 1;
}

size_t I2SClass::write(const void *buffer, size_t size)
{
  if (_state != I2S_STATE_TRANSMITTER) {
    enableTransmitter();
  }

  // the DMA transfers whole samples only
  size -= size % (_bitsPerSample / 8);

  uint8_t enableInterrupts = ((__get_PRIMASK() & 0x1) == 0);
  size_t written;

  // disable interrupts,
  __disable_irq();

  written = _doubleBuffer.write(buffer, size);

  if (_dmaTransferInProgress == false && _doubleBuffer.available() &&
      startDma(_doubleBuffer.data(), i2sd.data(_deviceIndex), _doubleBuffer.available())) {
    // no DMA transfer in progress, started a transmit process
    _dmaTransferInProgress = true;

    // switch to the next buffer for input
    _doubleBuffer.swap();
  }

  if (enableInterrupts) {
    // re-enable the interrupts
    __enable_irq();
  }

  return written;
}

void I2SClass::onTransmit(void(*function)(void))
{
  _onTransmit = function;
}

void I2SClass::onReceive(void(*function)(void))
{
  _onReceive = function;
}

void I2SClass::enableClock(int divider)
{
  int div = SystemCoreClock / divider;
  int src = GCLK_GENCTRL_SRC_DFLL48M_Val;

  if (div > 255) {
    // divider is too big, use 8 MHz oscillator instead
    div = 8000000 / divider;
    src = GCLK_GENCTRL_SRC_OSC8M_Val;
  }

  // configure the clock divider
  while (GCLK->STATUS.bit.SYNCBUSY);
  GCLK->GENDIV.bit.ID = _clockGenerator;
  GCLK->GENDIV.bit.DIV = div;

  // use the DFLL as the source
  while (GCLK->STATUS.bit.SYNCBUSY);
  GCLK->GENCTRL.bit.ID = _clockGenerator;
  GCLK->GENCTRL.bit.SRC = src;
  GCLK->GENCTRL.bit.IDC = 1;
  GCLK->GENCTRL.bit.GENEN = 1;

  // enable
  while (GCLK->STATUS.bit.SYNCBUSY);
  GCLK->CLKCTRL.bit.ID = i2sd.glckId(_deviceIndex);
  GCLK->CLKCTRL.bit.GEN = _clockGenerator;
  GCLK->CLKCTRL.bit.CLKEN = 1;

  while (GCLK->STATUS.bit.SYNCBUSY);
}

void I2SClass::disableClock()
{
  while (GCLK->STATUS.bit.SYNCBUSY);
  GCLK->GENCTRL.bit.ID = _clockGenerator;
  GCLK->GENCTRL.bit.SRC = GCLK_GENCTRL_SRC_DFLL48M_Val;
  GCLK->GENCTRL.bit.IDC = 1;
  GCLK->GENCTRL.bit.GENEN = 0;

  while (GCLK->STATUS.bit.SYNCBUSY);
  GCLK->CLKCTRL.bit.ID = i2sd.glckId(_deviceIndex);
  GCLK->CLKCTRL.bit.GEN = _clockGenerator;
  GCLK->CLKCTRL.bit.CLKEN = 0;

  while (GCLK->STATUS.bit.SYNCBUSY);
}

void I2SClass::enableTransmitter()
{
  i2sd.setTxMode(_deviceIndex);
  i2sd.enableClockUnit(_deviceIndex);
  i2sd.enableSerializer(_deviceIndex);

  _dmaDescriptor->BTCTRL.bit.SRCINC = 1;
  _dmaDescriptor->BTCTRL.bit.DSTINC = 0;
  _dma.setTrigger(i2sd.dmaTriggerSource(_deviceIndex));

  _state = I2S_STATE_TRANSMITTER;
}

void I2SClass::enableReceiver()
{
  i2sd.setRxMode(_deviceIndex);
  i2sd.enableClockUnit(_deviceIndex);
  i2sd.enableSerializer(_deviceIndex);

  _dmaDescriptor->BTCTRL.bit.SRCINC = 0;
  _dmaDescriptor->BTCTRL.bit.DSTINC = 1;
  _dma.setTrigger(i2sd.dmaTriggerSource(_deviceIndex));

  _state = I2S_STATE_RECEIVER;
}

// Interrupts must be disabled
bool I2SClass::startDma(void *src, void *dst, size_t size)
{
  _dma.changeDescriptor(_dmaDescriptor, src, dst, size / (_bitsPerSample / 8));

  // startJob() checks the busy flag of the selected channel, which may be another library's
  DMAC->CHID.bit.ID = _dma.getChannel();
  DMAC->CHINTFLAG.reg = DMAC_CHINTFLAG_TCMPL; // end() in a callback can leave a completed transfer behind
  return _dma.startJob() == DMA_STATUS_OK;
}

void I2SClass::onTransferComplete(void)
{
  if (_state == I2S_STATE_TRANSMITTER) {
    // transmit complete

    if (_doubleBuffer.available() &&
        startDma(_doubleBuffer.data(), i2sd.data(_deviceIndex), _doubleBuffer.available())) {
      // output was available to transfer, started the DMA process for the current buffer

      // swap to the next user buffer for input
      _doubleBuffer.swap();
    } else {
      // no user data buffered to send
      _dmaTransferInProgress = false;
    }
  } else if (_state == I2S_STATE_RECEIVER) {
    // receive complete

    if (_doubleBuffer.available() == 0 &&
        startDma(i2sd.data(_deviceIndex), _doubleBuffer.data(), _doubleBuffer.availableForWrite())) {
      // the user has read all the current input, started the DMA process to fill it again

      // swap to the next buffer that has previously been filled, so that the user can read it
      _doubleBuffer.swap(_doubleBuffer.availableForWrite());
    } else {
      // user has not read current data, no free buffer to transfer into
      _dmaTransferInProgress = false;
    }
  }

  // Adafruit_ZeroDMA calls this with interrupts disabled. Run the user's callback in the I2S interrupt, which this
  // library does not use otherwise: there millis(), Serial and other ZeroDMA users work.
  _callbacksPending++;
  NVIC_SetPendingIRQ(I2S_IRQn);
}

void I2SClass::onService(void)
{
  if (_callbacksPending == 0) {
    return;
  }

  // one callback for each transfer, also when several completed before this interrupt could run
  if (--_callbacksPending) {
    NVIC_SetPendingIRQ(I2S_IRQn);
  }

  if (_state == I2S_STATE_TRANSMITTER) {
    // call the users transmit callback if provided
    if (_onTransmit) {
      _onTransmit();
    }
  } else if (_state == I2S_STATE_RECEIVER) {
    // call the users receveive callback if provided
    if (_onReceive) {
      _onReceive();
    }
  }
}

void I2SClass::onDmaTransferComplete(Adafruit_ZeroDMA *dma)
{
#if I2S_INTERFACES_COUNT > 0
  if (&I2S._dma == dma) {
    I2S.onTransferComplete();
  }
#endif
}

#if I2S_INTERFACES_COUNT > 0
I2SClass I2S(I2S_DEVICE, I2S_CLOCK_GENERATOR, PIN_I2S_SD, PIN_I2S_SCK, PIN_I2S_FS);

void I2S_Handler(void)
{
  I2S.onService();
}
#endif
