/*
 * Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * Based on Linux include/linux/soc/qcom/geni-se.h and drivers/soc/qcom/qcom-geni-se.c:
 *   Copyright (c) 2017-2018, The Linux Foundation. All rights reserved.
 *   Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>

// GENI SE common registers (from Linux include/linux/soc/qcom/geni-se.h & qcom-geni-se.c)
static constexpr uint32_t kGeniForceDefault   = 0x0020u;
static constexpr uint32_t kGeniOutputCtrl     = 0x0024u;
static constexpr uint32_t kGeniCgcCtrl        = 0x0028u;
static constexpr uint32_t kGeniStatus         = 0x0040u;
static constexpr uint32_t kGeniSerMClkCfg     = 0x0048u;
static constexpr uint32_t kGeniIfDisableRo    = 0x0064u;
static constexpr uint32_t kGeniFwRevisionRo   = 0x0068u;
static constexpr uint32_t kGeniClkSel         = 0x007Cu;
static constexpr uint32_t kGeniDmaModeEn      = 0x0258u;
static constexpr uint32_t kGeniTxPackingCfg0  = 0x0260u;
static constexpr uint32_t kGeniTxPackingCfg1  = 0x0264u;
static constexpr uint32_t kI2cTxTransLen      = 0x026Cu;
static constexpr uint32_t kI2cRxTransLen      = 0x0270u;
static constexpr uint32_t kI2cSclCounters     = 0x0278u;
static constexpr uint32_t kGeniRxPackingCfg0  = 0x0284u;
static constexpr uint32_t kGeniRxPackingCfg1  = 0x0288u;
static constexpr uint32_t kGeniMCmd0          = 0x0600u;
static constexpr uint32_t kGeniMCmdCtrl       = 0x0604u;
static constexpr uint32_t kGeniMIrqStatus     = 0x0610u;
static constexpr uint32_t kGeniMIrqEn         = 0x0614u;
static constexpr uint32_t kGeniMIrqClear      = 0x0618u;
static constexpr uint32_t kGeniSIrqClear      = 0x0648u;
static constexpr uint32_t kGeniTxFifo0        = 0x0700u;
static constexpr uint32_t kGeniRxFifo0        = 0x0780u;
static constexpr uint32_t kGeniTxFifoStatus   = 0x0800u;
static constexpr uint32_t kGeniRxFifoStatus   = 0x0804u;
static constexpr uint32_t kGeniTxWatermark    = 0x080Cu;
static constexpr uint32_t kGeniRxWatermark    = 0x0810u;
static constexpr uint32_t kGeniRxRfrWatermark = 0x0814u;
static constexpr uint32_t kGeniIos            = 0x0908u;
static constexpr uint32_t kGeniMGpLength      = 0x0910u;
static constexpr uint32_t kDmaTxIrqClr        = 0x0C44u;
static constexpr uint32_t kDmaRxIrqClr        = 0x0D44u;
static constexpr uint32_t kGsiEventEn         = 0x0E18u;
static constexpr uint32_t kSeIrqEn            = 0x0E1Cu;
static constexpr uint32_t kSeHwParam0         = 0x0E24u;
static constexpr uint32_t kSeDmaGeneralCfg    = 0x0E30u;

// Protocol / FIFO / IRQ bits
static constexpr uint32_t kGeniProtoI2c   = 3u;
static constexpr uint32_t kFifoIfDisable  = (1u << 0);
static constexpr uint32_t kMGeniCmdActive = (1u << 0);
static constexpr uint32_t kSerClkEn       = (1u << 0);
static constexpr uint32_t kDmaModeEn      = (1u << 0);
static constexpr uint32_t kMCmdCancel     = (1u << 2);
static constexpr uint32_t kMCmdAbort      = (1u << 1);

static constexpr uint32_t kMIrqCmdDone    = (1u << 0);
static constexpr uint32_t kMIrqCmdOverrun = (1u << 1);
static constexpr uint32_t kMIrqIllegalCmd = (1u << 2);
static constexpr uint32_t kMIrqCmdFailure = (1u << 3);
static constexpr uint32_t kMIrqCmdCancel  = (1u << 4);
static constexpr uint32_t kMIrqCmdAbort   = (1u << 5);
static constexpr uint32_t kMIrqGp0        = (1u << 9);
static constexpr uint32_t kMIrqGp1        = (1u << 10); // NACK
static constexpr uint32_t kMIrqGp3        = (1u << 12); // Bus proto err
static constexpr uint32_t kMIrqGp4        = (1u << 13); // Arb lost
static constexpr uint32_t kMIrqRxFifoWm   = (1u << 26);
static constexpr uint32_t kMIrqRxFifoLast = (1u << 27);
static constexpr uint32_t kMIrqTxFifoWm   = (1u << 30);

static constexpr uint32_t kMIrqErrorMask =
  kMIrqCmdOverrun | kMIrqIllegalCmd | kMIrqCmdFailure | kMIrqGp0 | kMIrqGp1 | kMIrqGp3 | kMIrqGp4;

static constexpr uint32_t kI2cOpWrite           = 1u;
static constexpr uint32_t kI2cOpRead            = 2u;
static constexpr uint32_t kI2cParamStopStretch  = (1u << 2);
static constexpr uint32_t kI2cParamSlvAddrShift = 9u;
static constexpr uint32_t kI2cParamSlvAddrMask  = (0x7Fu << 9);

struct AcI2cXferReq {
  uint16_t       addr;
  uint16_t       reserved;
  const uint8_t *txBuf;
  uint32_t       txLen;
  uint8_t       *rxBuf;
  uint32_t       rxLen;
};

static bool
ReadPropU32 (IOService *provider, const char *name, uint32_t &outVal)
{
  OSObject *obj = provider->getProperty (name);
  if (obj == nullptr) {
    return false;
  }
  if (OSData *data = OSDynamicCast (OSData, obj)) {
    if (data->getLength () >= 4u) {
      outVal = *(const uint32_t *)data->getBytesNoCopy ();
      return true;
    }
  } else if (OSNumber *num = OSDynamicCast (OSNumber, obj)) {
    outVal = num->unsigned32BitValue ();
    return true;
  }
  return false;
}

class AcQcomGeniI2c : public IOService {
OSDeclareDefaultStructors (AcQcomGeniI2c)

  public : virtual bool start (IOService *provider) override;
  virtual void     stop (IOService *provider) override;
  virtual void     free () override;
  virtual IOReturn callPlatformFunction (const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                                         void *param3, void *param4) override;

private:
  IOMemoryMap      *mMap         = nullptr;
  volatile uint8_t *mBase        = nullptr;
  IOLock           *mLock        = nullptr;
  const OSSymbol   *mXferSym     = nullptr;
  uint32_t          mBusIndex    = 0;
  uint32_t          mTxFifoDepth = 16;
  bool              mFifoReady   = false;

  uint32_t rd32 (uint32_t off) const
  {
    return *(volatile uint32_t *)(mBase + off);
  }
  void wr32 (uint32_t off, uint32_t val)
  {
    *(volatile uint32_t *)(mBase + off) = val;
    __asm__ volatile ("dsb sy" ::: "memory");
  }

  void     enableQupClocks (IOService *provider);
  void     configureI2cPins (IOService *provider);
  void     configPacking4x8Msb ();
  void     initFifoEngine (uint32_t freqHz);
  void     cancelAndAbort ();
  IOReturn fifoTxOne (uint16_t addr, const uint8_t *buf, uint32_t len, bool stretch);
  IOReturn fifoRxOne (uint16_t addr, uint8_t *buf, uint32_t len);
  IOReturn transferLocked (const AcI2cXferReq *req);
};

OSDefineMetaClassAndStructors (AcQcomGeniI2c, IOService)

  void AcQcomGeniI2c::enableQupClocks (IOService *provider)
{
  uint32_t wrapIdx = 0;
  uint32_t seIdx   = 0;
  if (!ReadPropU32 (provider, "qup-wrap-index", wrapIdx) || !ReadPropU32 (provider, "qup-se-index", seIdx)) {
    return;
  }

  OSDictionary *match = IOService::serviceMatching ("AcQcomGcc");
  if (match == nullptr) {
    return;
  }

  IOService *gcc = IOService::waitForMatchingService (match, 5000000000ULL);
  match->release ();
  if (gcc == nullptr) {
    IOLog ("AcQcomGeniI2c: timed out waiting for AcQcomGcc\n");
    return;
  }

  IOReturn kr = gcc->callPlatformFunction ("AcGccEnableQup", true, (void *)(uintptr_t)wrapIdx, (void *)(uintptr_t)seIdx,
                                           nullptr, nullptr);
  gcc->release ();
  IOLog ("AcQcomGeniI2c: AcGccEnableQup(%u, %u) -> 0x%x\n", wrapIdx, seIdx, kr);
}

void
AcQcomGeniI2c::configureI2cPins (IOService *provider)
{
  uint32_t sdaPin = 0;
  uint32_t sclPin = 0;
  uint32_t func   = 1u;
  if (!ReadPropU32 (provider, "i2c-sda-pin", sdaPin) || !ReadPropU32 (provider, "i2c-scl-pin", sclPin)) {
    return;
  }
  (void)ReadPropU32 (provider, "i2c-pin-func", func);

  OSDictionary *match = IOService::serviceMatching ("AcQcomGpio");
  if (match == nullptr) {
    return;
  }

  IOService *gpio = IOService::waitForMatchingService (match, 5000000000ULL);
  match->release ();
  if (gpio == nullptr) {
    IOLog ("AcQcomGeniI2c: timed out waiting for AcQcomGpio\n");
    return;
  }

  // pull=3 (PULL_UP), drive-strength=2mA
  (void)gpio->callPlatformFunction ("AcGpioConfigPin", true, (void *)(uintptr_t)sdaPin, (void *)(uintptr_t)func,
                                    (void *)(uintptr_t)3u, (void *)(uintptr_t)2u);
  (void)gpio->callPlatformFunction ("AcGpioConfigPin", true, (void *)(uintptr_t)sclPin, (void *)(uintptr_t)func,
                                    (void *)(uintptr_t)3u, (void *)(uintptr_t)2u);
  gpio->release ();
}

void
AcQcomGeniI2c::configPacking4x8Msb ()
{
  // Exact equivalent of Linux geni_se_config_packing(se, 8, 4, true, true, true)
  uint32_t vec[4] = {};
  for (uint32_t i = 0; i < 4u; i++) {
    uint32_t start = (i * 8u) + 7u;
    vec[i]         = (start << 5) | (1u << 4) | (7u << 1);
  }
  vec[3] |= 1u; // PACKING_STOP_BIT

  uint32_t cfg0 = vec[0] | (vec[1] << 10);
  uint32_t cfg1 = vec[2] | (vec[3] << 10);
  wr32 (kGeniTxPackingCfg0, cfg0);
  wr32 (kGeniTxPackingCfg1, cfg1);
  wr32 (kGeniRxPackingCfg0, cfg0);
  wr32 (kGeniRxPackingCfg1, cfg1);
}

void
AcQcomGeniI2c::initFifoEngine (uint32_t freqHz)
{
  // Clear all pending IRQs and disable GSI/GIC forwarding (polled FIFO transfer mode)
  wr32 (kGsiEventEn, 0u);
  wr32 (kSeIrqEn, 0u);
  wr32 (kGeniMIrqClear, 0xFFFFFFFFu);
  wr32 (kGeniSIrqClear, 0xFFFFFFFFu);
  wr32 (kDmaTxIrqClr, 0xFFFFFFFFu);
  wr32 (kDmaRxIrqClr, 0xFFFFFFFFu);

  // Enable SE internal clock gating controls and IO output mux (geni_se_io_init)
  wr32 (kGeniCgcCtrl, rd32 (kGeniCgcCtrl) | 0x7Fu);
  wr32 (kSeDmaGeneralCfg, rd32 (kSeDmaGeneralCfg) | 0x0Fu);
  wr32 (kGeniOutputCtrl, 0x7Fu);
  wr32 (kGeniForceDefault, 1u);

  // Select FIFO mode (DMA_MODE_EN = 0)
  wr32 (kGeniDmaModeEn, rd32 (kGeniDmaModeEn) & ~kDmaModeEn);

  uint32_t rxWm = (mTxFifoDepth > 1u) ? (mTxFifoDepth - 1u) : 1u;
  wr32 (kGeniRxWatermark, rxWm);
  wr32 (kGeniRxRfrWatermark, mTxFifoDepth);
  wr32 (kGeniTxWatermark, 0u);

  // Enable status latching in SE_GENI_M_IRQ_STATUS for command completion, FIFO, and I2C errors
  uint32_t mIrqMask =
    kMIrqCmdDone | kMIrqCmdCancel | kMIrqCmdAbort | kMIrqErrorMask | kMIrqTxFifoWm | kMIrqRxFifoWm | kMIrqRxFifoLast;
  wr32 (kGeniMIrqEn, mIrqMask);

  configPacking4x8Msb ();

  // Preserve valid UEFI clock/SCL programming if already active; otherwise program 19.2 MHz -> 400k/100k
  uint32_t curClkCfg = rd32 (kGeniSerMClkCfg);
  uint32_t curScl    = rd32 (kI2cSclCounters);
  if (((curClkCfg & kSerClkEn) == 0u) || (curScl == 0u)) {
    wr32 (kGeniClkSel, 0u);
    if (freqHz >= 400000u) {
      // 19.2 MHz -> 400 kHz: div=2, high=5, low=11, cycle=22
      wr32 (kGeniSerMClkCfg, (2u << 4) | kSerClkEn);
      wr32 (kI2cSclCounters, (5u << 20) | (11u << 10) | 22u);
    } else {
      // 19.2 MHz -> 100 kHz: div=7, high=10, low=12, cycle=26
      wr32 (kGeniSerMClkCfg, (7u << 4) | kSerClkEn);
      wr32 (kI2cSclCounters, (10u << 20) | (12u << 10) | 26u);
    }
  }

  IOLog ("AcQcomGeniI2c: FIFO ready depth=%u clkCfg=0x%x scl=0x%x ios=0x%x\n", mTxFifoDepth, rd32 (kGeniSerMClkCfg),
         rd32 (kI2cSclCounters), rd32 (kGeniIos));
}

void
AcQcomGeniI2c::cancelAndAbort ()
{
  wr32 (kGeniTxWatermark, 0u);
  wr32 (kGeniMIrqClear, kMIrqCmdCancel | kMIrqCmdAbort);
  wr32 (kGeniMCmdCtrl, kMCmdCancel);

  bool canceled = false;
  for (uint32_t i = 0; i < 2000u; i++) {
    uint32_t st = rd32 (kGeniMIrqStatus);
    if ((st & kMIrqCmdCancel) != 0u) {
      wr32 (kGeniMIrqClear, st);
      canceled = true;
      break;
    }
    IODelay (50);
  }

  if (!canceled) {
    wr32 (kGeniMCmdCtrl, kMCmdAbort);
    for (uint32_t i = 0; i < 2000u; i++) {
      uint32_t st = rd32 (kGeniMIrqStatus);
      if ((st & kMIrqCmdAbort) != 0u) {
        wr32 (kGeniMIrqClear, st);
        break;
      }
      IODelay (50);
    }
  }

  wr32 (kGeniMIrqClear, 0xFFFFFFFFu);
}

IOReturn
AcQcomGeniI2c::fifoTxOne (uint16_t addr, const uint8_t *buf, uint32_t len, bool stretch)
{
  wr32 (kGeniMIrqClear, 0xFFFFFFFFu);
  wr32 (kGeniTxWatermark, 0u);
  wr32 (kI2cTxTransLen, len);

  uint32_t mParam = ((uint32_t)addr << kI2cParamSlvAddrShift) & kI2cParamSlvAddrMask;
  if (stretch) {
    mParam |= kI2cParamStopStretch;
  }
  wr32 (kGeniMCmd0, (kI2cOpWrite << 27) | mParam);

  // Feed TX FIFO while polling completion / error (up to 300ms for clock stretching)
  uint32_t sent = 0;
  for (uint32_t iter = 0; iter < 15000u; iter++) {
    while (sent < len) {
      uint32_t txWc = rd32 (kGeniTxFifoStatus) & 0x0FFFFFFFu;
      if (txWc >= mTxFifoDepth) {
        break;
      }
      uint32_t word = 0u;
      for (uint32_t p = 0; (p < 4u) && (sent < len); p++) {
        word |= ((uint32_t)buf[sent++]) << (p * 8u);
      }
      wr32 (kGeniTxFifo0, word);
    }

    uint32_t st = rd32 (kGeniMIrqStatus);
    if ((st & kMIrqErrorMask) != 0u) {
      uint32_t gpLen = rd32 (kGeniMGpLength);
      wr32 (kGeniMIrqClear, st);
      IOLog ("AcQcomGeniI2c: TX err addr=0x%02x st=0x%08x gpLen=%u ios=0x%x\n", addr, st, gpLen, rd32 (kGeniIos));
      if ((rd32 (kGeniStatus) & kMGeniCmdActive) != 0u) {
        cancelAndAbort ();
      }
      return ((st & kMIrqGp1) != 0u) ? kIOReturnNotResponding : kIOReturnIOError;
    }

    if ((st & kMIrqCmdDone) != 0u) {
      wr32 (kGeniMIrqClear, st);
      return kIOReturnSuccess;
    }

    IODelay (20);
  }

  IOLog ("AcQcomGeniI2c: TX timeout addr=0x%02x sent=%u/%u st=0x%08x geni=0x%x ios=0x%x\n", addr, sent, len,
         rd32 (kGeniMIrqStatus), rd32 (kGeniStatus), rd32 (kGeniIos));
  cancelAndAbort ();
  return kIOReturnTimeout;
}

IOReturn
AcQcomGeniI2c::fifoRxOne (uint16_t addr, uint8_t *buf, uint32_t len)
{
  wr32 (kGeniMIrqClear, 0xFFFFFFFFu);
  wr32 (kI2cRxTransLen, len);

  uint32_t mParam = ((uint32_t)addr << kI2cParamSlvAddrShift) & kI2cParamSlvAddrMask;
  wr32 (kGeniMCmd0, (kI2cOpRead << 27) | mParam);

  uint32_t recvd = 0;
  for (uint32_t iter = 0; iter < 15000u; iter++) {
    uint32_t rxSt = rd32 (kGeniRxFifoStatus);
    uint32_t wc   = rxSt & 0x01FFFFFFu;
    while ((wc > 0u) && (recvd < len)) {
      uint32_t word = rd32 (kGeniRxFifo0);
      for (uint32_t p = 0; (p < 4u) && (recvd < len); p++) {
        buf[recvd++] = (uint8_t)((word >> (p * 8u)) & 0xFFu);
      }
      wc--;
    }

    uint32_t st = rd32 (kGeniMIrqStatus);
    if ((st & kMIrqErrorMask) != 0u) {
      uint32_t gpLen = rd32 (kGeniMGpLength);
      wr32 (kGeniMIrqClear, st);
      IOLog ("AcQcomGeniI2c: RX err addr=0x%02x st=0x%08x gpLen=%u recvd=%u/%u ios=0x%x\n", addr, st, gpLen, recvd, len,
             rd32 (kGeniIos));
      if ((rd32 (kGeniStatus) & kMGeniCmdActive) != 0u) {
        cancelAndAbort ();
      }
      return ((st & kMIrqGp1) != 0u) ? kIOReturnNotResponding : kIOReturnIOError;
    }

    if ((st & kMIrqCmdDone) != 0u) {
      // Drain any trailing FIFO words that arrived alongside M_CMD_DONE
      uint32_t tailWc = rd32 (kGeniRxFifoStatus) & 0x01FFFFFFu;
      while ((tailWc > 0u) && (recvd < len)) {
        uint32_t word = rd32 (kGeniRxFifo0);
        for (uint32_t p = 0; (p < 4u) && (recvd < len); p++) {
          buf[recvd++] = (uint8_t)((word >> (p * 8u)) & 0xFFu);
        }
        tailWc--;
      }
      wr32 (kGeniMIrqClear, st);
      return (recvd == len) ? kIOReturnSuccess : kIOReturnUnderrun;
    }

    IODelay (20);
  }

  IOLog ("AcQcomGeniI2c: RX timeout addr=0x%02x recvd=%u/%u st=0x%08x geni=0x%x ios=0x%x\n", addr, recvd, len,
         rd32 (kGeniMIrqStatus), rd32 (kGeniStatus), rd32 (kGeniIos));
  cancelAndAbort ();
  return kIOReturnTimeout;
}

IOReturn
AcQcomGeniI2c::transferLocked (const AcI2cXferReq *req)
{
  if (!mFifoReady || (req == nullptr)) {
    return kIOReturnNotReady;
  }
  if (((req->txLen > 0u) && (req->txBuf == nullptr)) || ((req->rxLen > 0u) && (req->rxBuf == nullptr)) ||
      ((req->txLen == 0u) && (req->rxLen == 0u))) {
    return kIOReturnBadArgument;
  }

  IOReturn kr = kIOReturnSuccess;
  if (req->txLen > 0u) {
    bool stretch = (req->rxLen > 0u);
    kr           = fifoTxOne (req->addr, req->txBuf, req->txLen, stretch);
    if (kr != kIOReturnSuccess) {
      return kr;
    }
  }

  if (req->rxLen > 0u) {
    kr = fifoRxOne (req->addr, req->rxBuf, req->rxLen);
  }

  return kr;
}

bool
AcQcomGeniI2c::start (IOService *provider)
{
  if (!IOService::start (provider)) {
    return false;
  }

  mLock    = IOLockAlloc ();
  mXferSym = OSSymbol::withCString ("AcI2cTransfer");
  if ((mLock == nullptr) || (mXferSym == nullptr)) {
    return false;
  }

  (void)ReadPropU32 (provider, "i2c-bus-index", mBusIndex);
  enableQupClocks (provider);
  configureI2cPins (provider);

  mMap = provider->mapDeviceMemoryWithIndex (0);
  if (mMap == nullptr) {
    IOLog ("AcQcomGeniI2c: failed to map GENI SE MMIO\n");
    return false;
  }

  mBase            = (volatile uint8_t *)mMap->getVirtualAddress ();
  uint32_t fwRev   = rd32 (kGeniFwRevisionRo);
  uint32_t proto   = (fwRev >> 8) & 0xFFu;
  uint32_t ifDis   = rd32 (kGeniIfDisableRo);
  uint32_t hwP0    = rd32 (kSeHwParam0);
  uint32_t clkCfg  = rd32 (kGeniSerMClkCfg);
  uint32_t sclCnt  = rd32 (kI2cSclCounters);
  uint32_t geniSts = rd32 (kGeniStatus);
  uint32_t ios     = rd32 (kGeniIos);

  mTxFifoDepth = (hwP0 >> 16) & 0x3Fu;
  if (mTxFifoDepth == 0u) {
    mTxFifoDepth = 16u;
  }

  IOLog (
    "AcQcomGeniI2c: i2c%u fw=0x%08x(proto=%u) ifDis=0x%x hwP0=0x%08x(depth=%u) clk=0x%x scl=0x%x sts=0x%x ios=0x%x\n",
    mBusIndex, fwRev, proto, ifDis, hwP0, mTxFifoDepth, clkCfg, sclCnt, geniSts, ios);

  if (proto != kGeniProtoI2c) {
    IOLog ("AcQcomGeniI2c: unexpected GENI SE protocol %u (expected I2C=%u)\n", proto, kGeniProtoI2c);
    return false;
  }

  if ((ifDis & kFifoIfDisable) != 0u) {
    IOLog ("AcQcomGeniI2c: WARNING FIFO_IF_DISABLE=1 on i2c%u (GPI DMA mode required)\n", mBusIndex);
    registerService ();
    return true;
  }

  uint32_t freqHz = 400000u;
  (void)ReadPropU32 (provider, "clock-frequency", freqHz);
  initFifoEngine (freqHz);
  mFifoReady = true;

  registerService ();
  return true;
}

IOReturn
AcQcomGeniI2c::callPlatformFunction (const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                                     void *param3, void *param4)
{
  if ((functionName != nullptr) && (functionName == mXferSym)) {
    IOLockLock (mLock);
    IOReturn kr = transferLocked ((const AcI2cXferReq *)param1);
    IOLockUnlock (mLock);
    return kr;
  }

  return IOService::callPlatformFunction (functionName, waitForFunction, param1, param2, param3, param4);
}

void
AcQcomGeniI2c::stop (IOService *provider)
{
  IOService::stop (provider);
}

void
AcQcomGeniI2c::free ()
{
  if (mMap != nullptr) {
    mMap->release ();
    mMap = nullptr;
  }
  if (mXferSym != nullptr) {
    mXferSym->release ();
    mXferSym = nullptr;
  }
  if (mLock != nullptr) {
    IOLockFree (mLock);
    mLock = nullptr;
  }
  IOService::free ();
}
