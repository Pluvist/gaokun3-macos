// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunDpSession.cpp: bring-up/teardown ordering, rollback and provider glue.

#include "GaokunDpSession.h"

namespace GaokunDp {

DpSession::DpSession(const DpSessionOps &ops, const DpExtProviderCallbacks &cb,
                     const DpDisplayLimits &limits, bool reverse)
    : ops_(ops), provider_(cb, limits), reverse_(reverse) {}

void DpSession::enable() {
    if (busy_ || stopPending()) return;
    shutdownComplete_ = false;
    provider_.enable();
}

bool DpSession::onEdid(const DpEdidReadResult &edid, bool allowFallback) {
    if (busy_ || shutdownComplete_ || stopPending()) return false;
    if (state_ == DpSessionState::Streaming) {
        lastError_ = "streaming";
        return false;
    }
    busy_ = true;
    const bool ok = provider_.onEdid(edid, allowFallback);
    lastError_ = ok ? "ok" : "bad_edid";
    state_ = ok ? DpSessionState::ModesReady : DpSessionState::Error;
    return finishStart(ok);
}

bool DpSession::currentMode(DpDisplayMode &mode) const {
    return provider_.broker().currentMode(mode);
}

bool DpSession::fail(const char *why) {
    lastError_ = why;
    // A retained service can still submit modes after a failed replug.
    // Revoke the EDID's Ready state before unwinding the hardware.
    provider_.beginDisconnect();
    if (rollback()) provider_.finishDisconnect();
    state_ = DpSessionState::Error;
    return false;
}

bool DpSession::rollback() {
    // Shared by failed bring-up and disconnect. PUSH_IDLE before DPU timing
    // off. Do not release the shared link/SBU/owner under a live pipe.
    if (streamProgrammed_) {
        if (ops_.streamStop) ops_.streamStop(ops_.ctx);
        if (ops_.streamStopPending && ops_.streamStopPending(ops_.ctx)) {
            lastError_ = "stream_stop";
            return false;
        }
        streamProgrammed_ = false;
    }
    if (dpuPrepared_ || dpuActive_) {
        if (ops_.dpuStop) ops_.dpuStop(ops_.ctx);
        if (ops_.dpuStopPending && ops_.dpuStopPending(ops_.ctx)) {
            lastError_ = "dpu_stop";
            return false;
        }
    }
    dpuPrepared_ = false;
    dpuActive_ = false;
    if (linkTrained_ || linkPrepared_) {
        if (ops_.linkReset) ops_.linkReset(ops_.ctx);
    }
    linkTrained_ = false;
    linkPrepared_ = false;
    if (sbu_) {
        if (ops_.sbuRestore) ops_.sbuRestore(ops_.ctx);
        sbu_ = false;
    }
    if (leased_) {
        if (ops_.release) ops_.release(ops_.ctx);
        leased_ = false;
    }
    return true;
}

bool DpSession::connect(uint32_t solidColor) {
    if (busy_ || shutdownComplete_ || stopPending()) return false;
    if (state_ == DpSessionState::Streaming) return true;
    busy_ = true;
    return finishStart(connectOnce(solidColor));
}

bool DpSession::finishStart(bool ok) {
    busy_ = false;
    if (requestedStop_ == Stop::None) return ok;
    // Preserve shutdown intent until the caller can retry a blocked stop.
    if (!stopPending()) disconnect();
    return false;
}

bool DpSession::connectOnce(uint32_t solidColor) {
    // Disconnect preserves cached modes, but not authorization to train.
    if (provider_.broker().status().state != DpDisplayState::Ready ||
        provider_.broker().modes().count == 0u) return fail("no_modes");
    DpDisplayMode mode;
    if (!currentMode(mode)) return fail("no_mode");

    if (!ops_.acquire || !ops_.release || !ops_.sbuConfigure ||
        !ops_.sbuRestore || !ops_.linkPrepare || !ops_.linkTrain ||
        !ops_.linkReset || !ops_.streamProgram || !ops_.streamStop ||
        !ops_.dpuPrepareSolid || !ops_.dpuKickoff || !ops_.dpuStop)
        return fail("ops_missing");

    // 1. Exclusive DP owner=4 (blocks Cover/Store USB3 starts), then SBU.
    if (!ops_.acquire(ops_.ctx)) return fail("acquire");
    leased_ = true;
    if (requestedStop_ != Stop::None) return false;
    sbu_ = true;
    if (!ops_.sbuConfigure(ops_.ctx, reverse_)) return fail("sbu");
    if (requestedStop_ != Stop::None) return false;

    // 2. QMP COM/AUX + DP host reset, then CR/EQ training.
    linkPrepared_ = true;
    if (!ops_.linkPrepare(ops_.ctx)) return fail("link_prepare");
    if (requestedStop_ != Stop::None) return false;
    uint32_t rate = 0;
    uint8_t lanes = 0;
    if (!ops_.linkTrain(ops_.ctx, rate, lanes)) return fail("link_train");
    linkTrained_ = true;
    if (requestedStop_ != Stop::None) return false;

    // 3. DPU prepare (INTF timing/VIG/LM/CTL layers; timing engine still off).
    dpuPrepared_ = true;
    if (!ops_.dpuPrepareSolid(ops_.ctx, mode, solidColor))
        return fail("dpu_prepare");
    if (requestedStop_ != Stop::None) return false;

    // 4. DP controller stream: MSA/MVID/NVID/TU + SEND_VIDEO.
    streamProgrammed_ = true;
    if (!ops_.streamProgram(ops_.ctx, mode, rate, lanes))
        return fail("stream_program");
    if (requestedStop_ != Stop::None) return false;

    // 5. Commit tail: CTL flush/start, then INTF timing engine + first frame.
    if (!ops_.dpuKickoff(ops_.ctx)) return fail("dpu_kickoff");
    dpuActive_ = true;
    if (requestedStop_ != Stop::None) return false;

    // 6. Only now expose /arm-io/dispext0 + service and hotplug(1).
    if (provider_.startVideo() != DpExtRegError::Ok)
        return fail("provider_start");

    lastError_ = "ok";
    state_ = DpSessionState::Streaming;
    return true;
}

void DpSession::disconnect() {
    if (busy_) {
        if (requestedStop_ == Stop::None) requestedStop_ = Stop::Disconnect;
        return;
    }
    busy_ = true;
    disconnectNow();
    if (requestedStop_ == Stop::Shutdown && !stopPending()) {
        provider_.shutdown();
        shutdownComplete_ = true;
        state_ = DpSessionState::Off;
        lastError_ = "shutdown";
    }
    if (!stopPending()) requestedStop_ = Stop::None;
    busy_ = false;
}

void DpSession::disconnectNow() {
    if (state_ != DpSessionState::Streaming && !leased_ && !streamProgrammed_ &&
        !dpuPrepared_ && !dpuActive_ && !linkPrepared_ && !linkTrained_ &&
        !sbu_) {
        // EDID can have prepared the broker even when acquisition failed.
        if (state_ == DpSessionState::ModesReady || state_ == DpSessionState::Error) {
            provider_.onDisconnect();
            state_ = DpSessionState::Off;
        }
        return;
    }
    // Fail/drain pending swaps while hotplug is still logically up; do not
    // send hotplug(0) until the DPU/stream/link are stopped.
    provider_.beginDisconnect();
    if (!rollback()) {
        state_ = DpSessionState::Error;
        return;
    }
    provider_.finishDisconnect();
    state_ = DpSessionState::Off;
    lastError_ = "disconnected";
}

void DpSession::shutdown() {
    if (shutdownComplete_) return;
    requestedStop_ = Stop::Shutdown;
    disconnect();
}

} // namespace GaokunDp
