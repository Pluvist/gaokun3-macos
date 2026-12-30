// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunDpDpu.cpp: SC8280XP DPU spare-pipe (CTL2/VIG2/LM2/PP2->INTF0)
// first-light scanout for external DP0, with a DSI0/DSI1 register guard.

#include "GaokunDpDpu.h"

namespace GaokunDp {
namespace {

bool rdAt(const MmioBus &bus, uint32_t addr, uint32_t &v) {
    v = bus.read32(bus.ctx, addr);
    return v != kMmioReadInvalid;
}

bool sameRegs(const uint32_t *a, const uint32_t *b) {
    for (uint32_t i = 0; i < 2u; ++i)
        if (a[i] != b[i]) return false;
    return true;
}

} // namespace

bool dpCaptureDsiGuard(const MmioBus &bus, DpDpuDsiGuard &out) {
    out = DpDpuDsiGuard{};
    bool ok = true;
    const uint32_t intfs[2] = {kDpDpuIntf1Base, kDpDpuIntf2Base};
    for (uint32_t i = 0; i < 2u; ++i) {
        ok &= rdAt(bus, intfs[i] + kIntfTimingEngineEn, out.intfTimingEn[i]);
        ok &= rdAt(bus, intfs[i] + kIntfHsyncCtl, out.intfHsync[i]);
        ok &= rdAt(bus, intfs[i] + kIntfVsyncPeriodF0, out.intfVsyncPer[i]);
        ok &= rdAt(bus, intfs[i] + 0x060u, out.intfCfg2[i]);
        ok &= rdAt(bus, intfs[i] + kIntfStatus, out.intfStatus[i]);
    }
    ok &= rdAt(bus, kDpDpuCtl0Base + kCtlTop, out.ctlTop);
    ok &= rdAt(bus, kDpDpuCtl0Base + 0x000u, out.ctlLayer0);
    ok &= rdAt(bus, kDpDpuCtl0Base + 0x004u, out.ctlLayer1);
    ok &= rdAt(bus, kDpDpuCtl0Base + kCtlIntfActive, out.ctlIntfActive);
    ok &= rdAt(bus, kDpDpuCtl0Base + kCtlIntfMaster, out.ctlIntfMaster);
    ok &= rdAt(bus, kDpDpuCtl0Base + kCtlDscActive, out.ctlDscActive);
    ok &= rdAt(bus, kDpDpuCtl0Base + kCtlFetchPipeActive, out.ctlFetchPipe);
    ok &= rdAt(bus, kDpDpuCtl0Base + kCtlFlush, out.ctlFlush);
    const uint32_t vigs[2] = {kDpDpuVig0Base, kDpDpuVig1Base};
    for (uint32_t i = 0; i < 2u; ++i) {
        ok &= rdAt(bus, vigs[i] + kSsppSrc0Addr, out.vigSrcAddr[i]);
        ok &= rdAt(bus, vigs[i] + kSsppSrcSize, out.vigSrcSize[i]);
        ok &= rdAt(bus, vigs[i] + kSsppSrcXy, out.vigSrcXy[i]);
        ok &= rdAt(bus, vigs[i] + kSsppYStride0, out.vigStride[i]);
        ok &= rdAt(bus, vigs[i] + kSsppSrcFormat, out.vigFormat[i]);
        ok &= rdAt(bus, vigs[i] + kSsppUnpackPattern, out.vigUnpack[i]);
        ok &= rdAt(bus, vigs[i] + kSsppOpMode, out.vigOpmode[i]);
    }
    const uint32_t lms[2] = {kDpDpuLm0Base, kDpDpuLm1Base};
    for (uint32_t i = 0; i < 2u; ++i) {
        ok &= rdAt(bus, lms[i] + 0x000u, out.lmOpmode[i]);
        ok &= rdAt(bus, lms[i] + kLmOutSize, out.lmOutSize[i]);
        ok &= rdAt(bus, lms[i] + kLmBlend0Op, out.lmBlend0Op[i]);
        ok &= rdAt(bus, lms[i] + kLmBlend0ConstAlpha, out.lmBlend0Alpha[i]);
    }
    out.valid = ok;
    return ok;
}

bool dpDsiGuardEqual(const DpDpuDsiGuard &a, const DpDpuDsiGuard &b) {
    return sameRegs(a.intfTimingEn, b.intfTimingEn) &&
           sameRegs(a.intfHsync, b.intfHsync) &&
           sameRegs(a.intfVsyncPer, b.intfVsyncPer) &&
           sameRegs(a.intfCfg2, b.intfCfg2) &&
           sameRegs(a.intfStatus, b.intfStatus) &&
           a.ctlTop == b.ctlTop && a.ctlLayer0 == b.ctlLayer0 &&
           a.ctlLayer1 == b.ctlLayer1 &&
           a.ctlIntfActive == b.ctlIntfActive &&
           a.ctlIntfMaster == b.ctlIntfMaster &&
           a.ctlDscActive == b.ctlDscActive &&
           a.ctlFetchPipe == b.ctlFetchPipe && a.ctlFlush == b.ctlFlush &&
           sameRegs(a.vigSrcAddr, b.vigSrcAddr) &&
           sameRegs(a.vigSrcSize, b.vigSrcSize) &&
           sameRegs(a.vigSrcXy, b.vigSrcXy) &&
           sameRegs(a.vigStride, b.vigStride) &&
           sameRegs(a.vigFormat, b.vigFormat) &&
           sameRegs(a.vigUnpack, b.vigUnpack) &&
           sameRegs(a.vigOpmode, b.vigOpmode) &&
           sameRegs(a.lmOpmode, b.lmOpmode) &&
           sameRegs(a.lmOutSize, b.lmOutSize) &&
           sameRegs(a.lmBlend0Op, b.lmBlend0Op) &&
           sameRegs(a.lmBlend0Alpha, b.lmBlend0Alpha);
}

bool DpDpuPipe::waitFlushCleared(uint32_t mask, uint32_t timeoutUs) {
    uint32_t waited = 0;
    for (;;) {
        uint32_t v = 0;
        if (rd(kDpDpuCtl2Base + kCtlFlush, v) && (v & mask) == 0u) return true;
        if (waited >= timeoutUs) return false;
        bus_.delayUs(bus_.ctx, 100u);
        waited += 100u;
    }
}

bool DpDpuPipe::waitFrameAdvance(uint32_t before, uint32_t timeoutUs) {
    uint32_t waited = 0;
    for (;;) {
        uint32_t v = 0;
        if (!rd(kDpDpuIntf0Base + 0x0acu, v)) return false;
        if (v != before) return true;
        if (waited >= timeoutUs) return false;
        bus_.delayUs(bus_.ctx, 100u);
        waited += 100u;
    }
}

bool DpDpuPipe::rd(uint32_t addr, uint32_t &v) const { return rdAt(bus_, addr, v); }

bool DpDpuPipe::wr(uint32_t addr, uint32_t v) {
    bus_.write32(bus_.ctx, addr, v);
    ++writeCount_;
    return true;
}

bool DpDpuPipe::checkIdle(DpDpuResult &r) const {
    uint32_t v = 0;
    if (!rd(kDpDpuIntf0Base + kIntfTimingEngineEn, v) ||
        !rd(kDpDpuCtl2Base + kCtlIntfActive, v) ||
        !rd(kDpDpuCtl2Base + kCtlFetchPipeActive, v) ||
        !rd(kDpDpuVig2Base + kSsppSrcSize, v) ||
        !rd(kDpDpuVig2Base + kSsppSrc0Addr, v) ||
        !rd(kDpDpuLm2Base + kLmOutSize, v) ||
        !rd(kDpDpuLm3Base + kLmOutSize, v) ||
        !rd(kDpDpuCtl2Base + kCtlMerge3dActive, v) ||
        !rd(kDpDpuMerge3d0Base + 0x004u, v)) {
        r.error = DpDpuError::BusReadInvalid;
        return false;
    }
    uint32_t en = 0, intf = 0, fetch = 0, size = 0, addr = 0, lm = 0, lm3 = 0;
    uint32_t mrgAct = 0, mrgMode = 0;
    rd(kDpDpuIntf0Base + kIntfTimingEngineEn, en);
    rd(kDpDpuCtl2Base + kCtlIntfActive, intf);
    rd(kDpDpuCtl2Base + kCtlFetchPipeActive, fetch);
    rd(kDpDpuVig2Base + kSsppSrcSize, size);
    rd(kDpDpuVig2Base + kSsppSrc0Addr, addr);
    rd(kDpDpuLm2Base + kLmOutSize, lm);
    rd(kDpDpuLm3Base + kLmOutSize, lm3);
    rd(kDpDpuCtl2Base + kCtlMerge3dActive, mrgAct);
    rd(kDpDpuMerge3d0Base + 0x004u, mrgMode);
    // CTL_START is a trigger bit (self-clearing on hardware), so it is not
    // evidence that the pipe is busy; INTF0 timing-en/CTL2 masks/VIG2/LM2 are.
    if ((en & 1u) != 0u || intf != 0u || fetch != 0u ||
        size != 0u || addr != 0u || lm != 0u || lm3 != 0u ||
        mrgAct != 0u || mrgMode != 0u) {
        r.error = DpDpuError::TargetBusy;
        return false;
    }
    r.error = DpDpuError::Ok;
    return true;
}

void DpDpuPipe::disableTarget() {
    // Stop INTF0 first, then tear down CTL2/VIG2/LM2 state. CTL0/CTL1/INTF1/2,
    // VIG0/1 and LM0/1 are never referenced in this function.
    wr(kDpDpuIntf0Base + kIntfTimingEngineEn, 0u);
    // Wait for the INTF status is_en bit to drop (up to 50 ms) before
    // dismantling the CTL path; if a mock/hardware keeps it set we still
    // tear down after the bounded wait.
    for (uint32_t waited = 0;;) {
        uint32_t st = 0;
        if (rd(kDpDpuIntf0Base + kIntfStatus, st) && (st & 1u) == 0u) break;
        if (waited >= 50000u) break;
        bus_.delayUs(bus_.ctx, 100u);
        waited += 100u;
    }
    wr(kDpDpuCtl2Base + kCtlIntfActive, 0u);
    wr(kDpDpuCtl2Base + kCtlFetchPipeActive, 0u);
    const bool twoLm = twoLm_;
    wr(kDpDpuCtl2Base + kCtlLayerLm2, 0u);
    wr(kDpDpuCtl2Base + kCtlLayerExtLm2, 0u);
    wr(kDpDpuCtl2Base + kCtlLayerLm3, 0u);
    wr(kDpDpuCtl2Base + kCtlLayerExtLm3, 0u);
    wr(kDpDpuCtl2Base + kCtlMerge3dActive, 0u);
    if (twoLm) wr(kDpDpuCtl2Base + kCtlMerge3dFlush, 1u);
    wr(kDpDpuCtl2Base + kCtlIntfFlush, 1u);
    const uint32_t flushMask = twoLm ? kCtlFlushTwoLmIntf : kCtlFlushOneLmIntf;
    wr(kDpDpuCtl2Base + kCtlFlush, flushMask);
    wr(kDpDpuCtl2Base + kCtlStart, 1u);
    (void)waitFlushCleared(flushMask, 50000u);
    wr(kDpDpuVig2Base + kSsppSrcSize, 0u);
    wr(kDpDpuVig2Base + kSsppSrc0Addr, 0u);
    wr(kDpDpuLm2Base + kLmOutSize, 0u);
    wr(kDpDpuLm2Base + kLmBlend0Op, 0u);
    wr(kDpDpuLm2Base + kLmBlend0ConstAlpha, 0u);
    wr(kDpDpuLm3Base + kLmOutSize, 0u);
    wr(kDpDpuLm3Base + 0x000u, 0u);
    wr(kDpDpuLm3Base + kLmBlend0Op, 0u);
    wr(kDpDpuLm3Base + kLmBlend0ConstAlpha, 0u);
    wr(kDpDpuMerge3d0Base + 0x004u, 0u);
    // Restore INTF_MUX to PP0 (0) while preserving upper bits.
    {
        uint32_t mux = 0;
        if (rd(kDpDpuIntf0Base + 0x25cu, mux))
            wr(kDpDpuIntf0Base + 0x25cu, mux & ~0x0fu);
    }
    wr(kDpDpuCtl2Base + kCtlTop, 0u);
    twoLm_ = false;
}

DpDpuError DpDpuPipe::prepare(const DpDisplayMode &mode, bool solid,
                              uint32_t color, uint32_t iova, uint32_t stride,
                              DpDpuResult &r) {
    r = DpDpuResult{};
    r.solid = solid;
    r.colorArgb = color;
    r.iova = iova;
    r.strideBytes = stride;

    if (mode.width == 0u || mode.height == 0u || mode.interlaced ||
        mode.hSyncWidth == 0u || mode.vSyncWidth == 0u) {
        r.error = DpDpuError::BadMode;
        return r.error;
    }
    const bool twoLm = mode.width > kDpDpuOneLmMaxWidth;
    if (twoLm) {
        if ((mode.width & 1u) != 0u) {
            r.error = DpDpuError::BadMode; // 2-LM split requires even width
            return r.error;
        }
        if (mode.width > kDpDpuTwoLmMaxWidth) {
            r.error = DpDpuError::TooWide;
            return r.error;
        }
    }
    DpDpuIntfTiming t;
    if (!dpComputeDpuIntfTiming(mode, t)) {
        r.error = DpDpuError::TimingInvalid;
        return r.error;
    }
    if (!solid) {
        if (iova == 0u || (iova & 3u) != 0u ||
            stride < (uint32_t)mode.width * 4u || (stride & 3u) != 0u ||
            stride > 0xffffu) {
            r.error = DpDpuError::BufferInvalid;
            return r.error;
        }
    }
    if (active_ || prepared_) {
        r.error = DpDpuError::TargetBusy;
        return r.error;
    }

    DpDpuDsiGuard before;
    if (!dpCaptureDsiGuard(bus_, before)) {
        r.error = DpDpuError::BusReadInvalid;
        return r.error;
    }
    if (!checkIdle(r)) return r.error;
    // Fail closed unless the internal dual-DSI topology looks like the known
    // CTL0 (INTF1+2, DSC0+1, VIG0+VIG1) state. This runs before any write.
    if (!before.valid || before.ctlIntfActive != 0x6u ||
        before.ctlDscActive != 0x3u || before.ctlFetchPipe != 0x30000u ||
        (before.intfTimingEn[0] & 1u) == 0u ||
        (before.intfTimingEn[1] & 1u) == 0u) {
        r.error = DpDpuError::InternalNotExpected;
        return r.error;
    }

    const uint32_t w = mode.width, h = mode.height;
    const uint32_t sizeWord = (h << 16) | w;
    const uint32_t lmSizeWord = twoLm ? ((h << 16) | (w >> 1)) : sizeWord;
    const uint32_t startWrites = writeCount_;
    r.twoLm = twoLm;
    twoLm_ = twoLm;

    // 1. INTF0 timing registers (widebus OFF, 1 pixel/clock, DATA_HCTL_EN).
    wr(kDpDpuIntf0Base + kIntfTimingEngineEn, 0u);
    wr(kDpDpuIntf0Base + 0x060u, kIntfCfg2DataHctlEn);
    wr(kDpDpuIntf0Base + 0x064u, t.displayHctl); // DISPLAY_DATA_HCTL
    wr(kDpDpuIntf0Base + 0x068u, 0u);             // ACTIVE_DATA_HCTL (Linux: 0)
    wr(kDpDpuIntf0Base + kIntfHsyncCtl, t.hsyncCtl);
    wr(kDpDpuIntf0Base + kIntfVsyncPeriodF0, t.vsyncPeriodF0);
    wr(kDpDpuIntf0Base + kIntfVsyncPeriodF1, 0u);
    wr(kDpDpuIntf0Base + kIntfVsyncPulseWidthF0, t.vsyncPulseWidthF0);
    wr(kDpDpuIntf0Base + kIntfVsyncPulseWidthF1, 0u);
    wr(kDpDpuIntf0Base + kIntfDisplayHctl, t.displayHctl);
    wr(kDpDpuIntf0Base + kIntfActiveHctl, t.activeHctl);
    wr(kDpDpuIntf0Base + kIntfDisplayVStartF0, t.displayVStartF0);
    wr(kDpDpuIntf0Base + kIntfDisplayVEndF0, t.displayVEndF0);
    wr(kDpDpuIntf0Base + kIntfDisplayVStartF1, 0u);
    wr(kDpDpuIntf0Base + kIntfDisplayVEndF1, 0u);
    wr(kDpDpuIntf0Base + kIntfActiveVStartF0, t.activeVStartF0);
    wr(kDpDpuIntf0Base + kIntfActiveVEndF0, t.activeVEndF0);
    wr(kDpDpuIntf0Base + kIntfActiveVStartF1, 0u);
    wr(kDpDpuIntf0Base + kIntfActiveVEndF1, 0u);
    wr(kDpDpuIntf0Base + kIntfBorderColor, 0u);
    wr(kDpDpuIntf0Base + kIntfUnderflowColor, kIntfUnderflowValue);
    wr(kDpDpuIntf0Base + kIntfHsyncSkew, 0u);
    wr(kDpDpuIntf0Base + kIntfPolarityCtl, t.polarityCtl);
    wr(kDpDpuIntf0Base + kIntfFrameLineCountEn, kIntfFrameLineCountEnValue);
    wr(kDpDpuIntf0Base + kIntfConfig, t.config);
    wr(kDpDpuIntf0Base + kIntfPanelFormat, kIntfPanelFormatArgb8888);
    {
        uint32_t mux = 0;
        if (!rd(kDpDpuIntf0Base + 0x25cu, mux)) {
            r.error = DpDpuError::BusReadInvalid;
            return r.error;
        }
        wr(kDpDpuIntf0Base + 0x25cu, (mux & ~0x0fu) | 2u); // PP2, RMW low nibble
    }

    // 2. VIG2 source rectangle + format.
    wr(kDpDpuVig2Base + kSsppSrcSize, sizeWord);
    wr(kDpDpuVig2Base + kSsppSrcXy, 0u);
    wr(kDpDpuVig2Base + kSsppOutSize, sizeWord);
    wr(kDpDpuVig2Base + kSsppOutXy, 0u);
    wr(kDpDpuVig2Base + kSsppSrc0Addr, solid ? 0u : iova);
    wr(kDpDpuVig2Base + kSsppSrc1Addr, 0u);
    wr(kDpDpuVig2Base + kSsppSrc2Addr, 0u);
    wr(kDpDpuVig2Base + kSsppSrc3Addr, 0u);
    wr(kDpDpuVig2Base + kSsppYStride0, solid ? 0u : stride);
    wr(kDpDpuVig2Base + kSsppYStride1, 0u);
    wr(kDpDpuVig2Base + kSsppSrcFormat,
       solid ? kSsppSrcFormatSolidFill : kSsppSrcFormatArgb8888);
    wr(kDpDpuVig2Base + kSsppUnpackPattern,
       solid ? kSsppUnpackSolid : kSsppUnpackLinearArgb);
    wr(kDpDpuVig2Base + kSsppOpMode, kSsppOpmodeDma);
    wr(kDpDpuVig2Base + kSsppConstColor, solid ? color : 0u);
    wr(kDpDpuVig2Base + kSsppMultirectOpmode, 0u);
    wr(kDpDpuVig2Base + kSsppUbwcErrStatus, 0x80000000u);

    // 3. LM2: stage 0, foreground/before-background blend constants.
    {
        uint32_t lmOld = 0;
        if (!rd(kDpDpuLm2Base + 0x000u, lmOld)) {
            r.error = DpDpuError::BusReadInvalid;
            return r.error;
        }
        wr(kDpDpuLm2Base + 0x000u, (lmOld & 0xc0000000u) | kLmOpModeStage0);
    }
    wr(kDpDpuLm2Base + kLmOutSize, lmSizeWord);
    wr(kDpDpuLm2Base + kLmBlend0Op, 0x00000100u);
    wr(kDpDpuLm2Base + kLmBlend0ConstAlpha, 0x00ff0000u);
    if (twoLm) {
        uint32_t lm3Old = 0;
        if (!rd(kDpDpuLm3Base + 0x000u, lm3Old)) {
            r.error = DpDpuError::BusReadInvalid;
            disableTarget();
            return r.error;
        }
        // Right mixer = bit31, stage0 enable = bit1. Both LMs get half of the
        // line width; a single VIG2 feeds both via the mixer split.
        wr(kDpDpuLm3Base + 0x000u,
           (lm3Old & 0xc0000000u) | 0x80000000u | kLmOpModeStage0);
        wr(kDpDpuLm3Base + kLmOutSize, lmSizeWord);
        wr(kDpDpuLm3Base + kLmBlend0Op, 0x00000100u);
        wr(kDpDpuLm3Base + kLmBlend0ConstAlpha, 0x00ff0000u);
    }

    // 4. CTL2: video mode, group15, INTF0, VIG2 fetch, LM2 layer, flush/start.
    wr(kDpDpuCtl2Base + kCtlTop, kCtlTopVideoGroup15);
    wr(kDpDpuCtl2Base + kCtlIntfActive, 1u);          // INTF0 is bit0
    wr(kDpDpuCtl2Base + kCtlFetchPipeActive, kCtlFetchVig2);
    wr(kDpDpuCtl2Base + kCtlLayerLm2, 0x01000080u);   // VIG2 at stage0 shift6
    wr(kDpDpuCtl2Base + kCtlLayerExtLm2, 0u);
    wr(kDpDpuCtl2Base + kCtlLayerExt2Lm2, 0u);
    wr(kDpDpuCtl2Base + kCtlLayerExt3Lm2, 0u);
    if (twoLm) {
        wr(kDpDpuCtl2Base + kCtlLayerLm3, 0x01000080u);
        wr(kDpDpuCtl2Base + kCtlLayerExtLm3, 0u);
        wr(kDpDpuCtl2Base + kCtlLayerExt2Lm3, 0u);
        wr(kDpDpuCtl2Base + kCtlLayerExt3Lm3, 0u);
        wr(kDpDpuCtl2Base + kCtlMerge3dActive, 1u);
        wr(kDpDpuCtl2Base + kCtlMerge3dFlush, 1u);
        wr(kDpDpuMerge3d0Base + 0x004u, kMerge3dModeH);
    } else {
        wr(kDpDpuCtl2Base + kCtlMerge3dActive, 0u);
    }
    // Linux split: stop here. INTF0 timing engine is still OFF and no
    // CTL_INTF_FLUSH/CTL_FLUSH/CTL_START has been written yet. The DP bridge
    // runs on_stream/SEND_VIDEO now; kickoff() performs the commit-tail
    // flush/start and only then enables INTF_TIMING_ENGINE_EN.
    r.writes = writeCount_ - startWrites;
    DpDpuDsiGuard after;
    if (!dpCaptureDsiGuard(bus_, after) || !dpDsiGuardEqual(before, after)) {
        r.error = DpDpuError::GuardMismatch;
        r.guardOk = false;
        disableTarget();
        prepared_ = false;
        last_ = r;
        return r.error;
    }
    r.guardOk = true;
    r.error = DpDpuError::Ok;
    r.active = false;
    r.width = mode.width;
    r.height = mode.height;
    solid_ = solid;
    iova_ = iova;
    stride_ = stride;
    color_ = color;
    width_ = mode.width;
    height_ = mode.height;
    guardBefore_ = before;
    preparedResult_ = r;
    prepared_ = true;
    last_ = r;
    return DpDpuError::Ok;
}

DpDpuError DpDpuPipe::kickoff(DpDpuResult *out) {
    DpDpuResult r = preparedResult_;
    if (!prepared_) {
        r.error = DpDpuError::NotActive;
        if (out) *out = r;
        return r.error;
    }
    r.error = DpDpuError::Ok;
    const bool twoLm = twoLm_;
    const uint32_t w = width_, h = height_;
    const uint32_t sizeWord = (h << 16) | w;
    const uint32_t lmSizeWord = twoLm ? ((h << 16) | (w >> 1)) : sizeWord;
    const uint32_t startWrites = writeCount_;
    uint32_t frame0 = 0;
    (void)rd(kDpDpuIntf0Base + 0x0acu, frame0);

    if (twoLm) wr(kDpDpuCtl2Base + kCtlMerge3dFlush, 1u);
    wr(kDpDpuCtl2Base + kCtlIntfFlush, 1u);
    const uint32_t flushMask = twoLm ? kCtlFlushTwoLmIntf : kCtlFlushOneLmIntf;
    wr(kDpDpuCtl2Base + kCtlFlush, flushMask);
    wr(kDpDpuCtl2Base + kCtlStart, 1u);
    if (!waitFlushCleared(flushMask, 50000u)) {
        r.error = DpDpuError::ReadbackFailed;
        r.failedReadback = kDpDpuCtl2Base + kCtlFlush;
        disableTarget();
        prepared_ = false;
        last_ = r;
        if (out) *out = r;
        return r.error;
    }

    wr(kDpDpuIntf0Base + kIntfTimingEngineEn, 1u);
    if (!waitFrameAdvance(frame0, 50000u)) {
        r.error = DpDpuError::ReadbackFailed;
        r.failedReadback = kDpDpuIntf0Base + 0x0acu;
        disableTarget();
        prepared_ = false;
        last_ = r;
        if (out) *out = r;
        return r.error;
    }
    r.writes += writeCount_ - startWrites;

    uint32_t rb = 0;
    bool ok = rd(kDpDpuIntf0Base + kIntfTimingEngineEn, rb) && (rb & 1u) != 0u;
    if (!ok) r.failedReadback = kDpDpuIntf0Base + kIntfTimingEngineEn;
    if (ok) {
        ok = rd(kDpDpuCtl2Base + kCtlIntfActive, rb) && (rb & 1u) != 0u;
        if (!ok) r.failedReadback = kDpDpuCtl2Base + kCtlIntfActive;
    }
    if (ok) {
        ok = rd(kDpDpuCtl2Base + kCtlFetchPipeActive, rb) &&
             (rb & kCtlFetchVig2) != 0u;
        if (!ok) r.failedReadback = kDpDpuCtl2Base + kCtlFetchPipeActive;
    }
    if (ok) {
        ok = rd(kDpDpuVig2Base + kSsppSrcSize, rb) && rb == sizeWord;
        if (!ok) r.failedReadback = kDpDpuVig2Base + kSsppSrcSize;
    }
    if (ok && twoLm) {
        ok = rd(kDpDpuLm3Base + kLmOutSize, rb) && rb == lmSizeWord;
        if (!ok) r.failedReadback = kDpDpuLm3Base + kLmOutSize;
    }
    if (ok && twoLm) {
        ok = rd(kDpDpuCtl2Base + kCtlMerge3dActive, rb) && (rb & 1u) != 0u;
        if (!ok) r.failedReadback = kDpDpuCtl2Base + kCtlMerge3dActive;
    }
    if (!ok) {
        r.error = DpDpuError::ReadbackFailed;
        disableTarget();
        prepared_ = false;
        last_ = r;
        if (out) *out = r;
        return r.error;
    }

    DpDpuDsiGuard after;
    if (!dpCaptureDsiGuard(bus_, after) ||
        !dpDsiGuardEqual(guardBefore_, after)) {
        r.error = DpDpuError::GuardMismatch;
        r.guardOk = false;
        disableTarget();
        prepared_ = false;
        last_ = r;
        if (out) *out = r;
        return r.error;
    }
    r.guardOk = true;
    r.error = DpDpuError::Ok;
    r.active = true;
    active_ = true;
    prepared_ = false;
    last_ = r;
    if (out) *out = r;
    return DpDpuError::Ok;
}

DpDpuError DpDpuPipe::prepareSolid(const DpDisplayMode &mode, uint32_t argbColor,
                                   DpDpuResult *out) {
    DpDpuResult r;
    const DpDpuError e = prepare(mode, true, argbColor, 0u, 0u, r);
    if (out) *out = r;
    last_ = r;
    return e;
}

DpDpuError DpDpuPipe::prepareLinear(const DpDisplayMode &mode, uint32_t iova,
                                    uint32_t strideBytes, DpDpuResult *out) {
    DpDpuResult r;
    const DpDpuError e = prepare(mode, false, 0u, iova, strideBytes, r);
    if (out) *out = r;
    last_ = r;
    return e;
}

DpDpuError DpDpuPipe::startSolid(const DpDisplayMode &mode, uint32_t argbColor,
                                 DpDpuResult *out) {
    DpDpuResult r;
    DpDpuError e = prepare(mode, true, argbColor, 0u, 0u, r);
    if (e == DpDpuError::Ok) e = kickoff(&r);
    if (e != DpDpuError::Ok) last_ = r;
    if (out) *out = r;
    return e;
}

DpDpuError DpDpuPipe::startLinear(const DpDisplayMode &mode, uint32_t iova,
                                  uint32_t strideBytes, DpDpuResult *out) {
    DpDpuResult r;
    DpDpuError e = prepare(mode, false, 0u, iova, strideBytes, r);
    if (e == DpDpuError::Ok) e = kickoff(&r);
    if (e != DpDpuError::Ok) last_ = r;
    if (out) *out = r;
    return e;
}

DpDpuError DpDpuPipe::flipLinear(uint32_t iova, uint32_t strideBytes,
                                 DpDpuResult *out) {
    DpDpuResult r = last_;
    r.error = DpDpuError::Ok;
    if (!active_) {
        r.error = DpDpuError::NotActive;
        if (out) *out = r;
        return r.error;
    }
    if (solid_) {
        r.error = DpDpuError::NotLinear;
        if (out) *out = r;
        return r.error;
    }
    if (iova == 0u || (iova & 3u) != 0u || strideBytes < (uint32_t)width_ * 4u ||
        (strideBytes & 3u) != 0u || strideBytes > 0xffffu) {
        r.error = DpDpuError::BufferInvalid;
        if (out) *out = r;
        return r.error;
    }
    DpDpuDsiGuard before, after;
    if (!dpCaptureDsiGuard(bus_, before)) {
        r.error = DpDpuError::BusReadInvalid;
        if (out) *out = r;
        return r.error;
    }
    wr(kDpDpuVig2Base + kSsppSrc0Addr, iova);
    wr(kDpDpuVig2Base + kSsppYStride0, strideBytes);
    const uint32_t flipMask = twoLm_ ? kCtlFlushFlipTwoLm : kCtlFlushFlip;
    wr(kDpDpuCtl2Base + kCtlFlush, flipMask);
    wr(kDpDpuCtl2Base + kCtlStart, 1u);
    if (!waitFlushCleared(flipMask, 50000u)) {
        r.error = DpDpuError::ReadbackFailed;
        r.failedReadback = kDpDpuCtl2Base + kCtlFlush;
        if (out) *out = r;
        return r.error;
    }
    uint32_t frame0 = 0;
    (void)rd(kDpDpuIntf0Base + 0x0acu, frame0);
    if (!waitFrameAdvance(frame0, 50000u)) {
        r.error = DpDpuError::ReadbackFailed;
        r.failedReadback = kDpDpuIntf0Base + 0x0acu;
        if (out) *out = r;
        return r.error;
    }
    uint32_t rb = 0;
    if (!rd(kDpDpuVig2Base + kSsppSrc0Addr, rb) || rb != iova) {
        r.error = DpDpuError::ReadbackFailed;
        r.failedReadback = kDpDpuVig2Base + kSsppSrc0Addr;
        if (out) *out = r;
        return r.error;
    }
    if (!dpCaptureDsiGuard(bus_, after) || !dpDsiGuardEqual(before, after)) {
        r.error = DpDpuError::GuardMismatch;
        r.guardOk = false;
        if (out) *out = r;
        return r.error;
    }
    iova_ = iova;
    stride_ = strideBytes;
    r.iova = iova;
    r.strideBytes = strideBytes;
    r.guardOk = true;
    r.error = DpDpuError::Ok;
    last_ = r;
    if (out) *out = r;
    return DpDpuError::Ok;
}

DpDpuError DpDpuPipe::stop(DpDpuResult *out) {
    DpDpuResult r = last_;
    r.error = DpDpuError::Ok;
    if (!active_ && !prepared_) {
        r.active = false;
        if (out) *out = r;
        return DpDpuError::Ok;
    }
    DpDpuDsiGuard before, after;
    if (!dpCaptureDsiGuard(bus_, before)) {
        r.error = DpDpuError::BusReadInvalid;
        if (out) *out = r;
        return r.error;
    }
    const uint32_t startWrites = writeCount_;
    disableTarget();
    prepared_ = false;
    r.writes = writeCount_ - startWrites;
    active_ = false;
    solid_ = false;
    iova_ = stride_ = color_ = 0;
    width_ = height_ = 0;
    r.active = false;
    r.guardOk = false;
    if (!dpCaptureDsiGuard(bus_, after) || !dpDsiGuardEqual(before, after)) {
        r.error = DpDpuError::GuardMismatch;
        last_ = r;
        if (out) *out = r;
        return r.error;
    }
    r.guardOk = true;
    r.error = DpDpuError::Ok;
    last_ = r;
    if (out) *out = r;
    return DpDpuError::Ok;
}

} // namespace GaokunDp
