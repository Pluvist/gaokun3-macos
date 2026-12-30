// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunDpExtController.cpp: HPD manager -> DpGlue -> DpSession binding.

#include "GaokunDpExtController.h"

namespace GaokunDp {

DpExtController::DpExtController(DpGlue &glue, DpSession &session,
                                 const DpHotplugEcOps &ec,
                                 const DpHotplugConfig &cfg,
                                 uint32_t solidColor)
    : glue_(glue), session_(session), ec_(ec), color_(solidColor) {
    DpHotplugOps ops{};
    ops.ctx = this;
    ops.readEc = &DpExtController::cbReadEc;
    ops.readEdid = &DpExtController::cbReadEdid;
    ops.start = &DpExtController::cbStart;
    ops.stop = &DpExtController::cbStop;
    hotplug_.configure(ops, cfg);
}

bool DpExtController::cbReadEc(void *c, GkDpEcState &out) {
    auto *x = static_cast<DpExtController *>(c);
    if (x->ec_.readEc == nullptr) return false;
    return x->ec_.readEc(x->ec_.ctx, out);
}

bool DpExtController::cbReadEdid(void *c, DpEdidReadResult &out) {
    auto *x = static_cast<DpExtController *>(c);
    x->capsValid_ = x->glue_.readEdidAndCaps(out, x->caps_);
    return x->capsValid_;
}

bool DpExtController::cbStart(void *c, const DpEdidReadResult &edid) {
    auto *x = static_cast<DpExtController *>(c);
    if (!x->session_.onEdid(edid)) return false;
    return x->session_.connect(x->color_);
}

void DpExtController::cbStop(void *c) {
    auto *x = static_cast<DpExtController *>(c);
    x->capsValid_ = false;
    x->caps_ = DpDpcdInfo{};
    x->session_.disconnect();
}

bool DpExtController::stopBlocked() const {
    // An in-flight attach can request shutdown from its own hotplug
    // callback. Discard the retry before it can touch AUX or publish again.
    return session_.shutdownComplete() || session_.stopPending() ||
           glue_.dpuResult().error == DpDpuError::GuardMismatch;
}

DpHotplugAction DpExtController::tick(uint32_t nowMs) {
    if (suspended_ || busy_) return DpHotplugAction::None;
    busy_ = true;
    // A direct session shutdown may have hit the same stop error.
    const DpHotplugAction action = stopBlocked() ? DpHotplugAction::None
                                                  : hotplug_.tick(nowMs);
    busy_ = false;
    if (stopBlocked()) {
        // The manager may have queued a retry after failed stream setup.
        // Never reacquire or retrain until the caller resolves teardown.
        suspended_ = true;
        hotplug_.reset();
        capsValid_ = false;
        caps_ = DpDpcdInfo{};
    }
    return action;
}

bool DpExtController::suspend() {
    // Block timer callbacks before draining swaps and notifying clients.
    if (busy_) return false;
    busy_ = true;
    suspended_ = true;
    hotplug_.reset();
    cbStop(this);
    busy_ = false;
    return !session_.stopPending() && !glue_.videoActive() &&
           glue_.dpuResult().error == DpDpuError::Ok;
}

bool DpExtController::resume() {
    if (busy_ || stopBlocked()) return false;
    if (!suspended_) return true;
    if (glue_.videoActive() || glue_.dpuResult().error != DpDpuError::Ok)
        return false;
    suspended_ = false;
    return true;
}

} // namespace GaokunDp
