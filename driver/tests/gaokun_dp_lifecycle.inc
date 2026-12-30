// SPDX-License-Identifier: BSD-2-Clause-Patent
// Extends the host bring-up fixture with suspend, hotplug and callback reentry.
namespace {
using Action = DpHotplugAction;
struct PowerEvents : BridgeEvents {
    DpExtController *controller = nullptr;
    bool resumeOnOff = false, sleepOnOn = false, nestedAccepted = false;
    unsigned nestedCalls = 0;
    std::function<void(bool)> onHot;
    static void hot(void *c, bool on) {
        beHot(c, on);
        auto &e = *static_cast<PowerEvents *>(static_cast<BridgeEvents *>(c));
        if (e.onHot) e.onHot(on);
        if ((on && e.sleepOnOn) || (!on && e.resumeOnOff)) {
            ++e.nestedCalls;
            e.sleepOnOn = e.resumeOnOff = false;
            e.nestedAccepted = on ? e.controller->suspend() : e.controller->resume();
        }
    }
    DpExtProviderCallbacks callbacks() {
        auto cb = sessCb(*this);
        cb.hotplugNotify = hot;
        return cb;
    }
};
struct PowerRig {
    GlueFabric fabric;
    GlueOwners owners;
    PowerEvents events;
    GkDpEcState ec{};
    unsigned reads = 0, io = 0, outside = 0, dpuWrites = 0;
    bool guardUnreadable = false, breakStream = false;
    bool pixelUnreadable = false;
    unsigned failGuardAfterWrites = ~0u;
    static constexpr uint32_t dispcc = 0x0af00000u;
    static constexpr uint32_t pixel = dispcc + kDpPortC0.dispccPixel0Cbcr;
    std::function<void()> onPixelEnable;
    MmioBus bus{this, read, write, delay};
    DpGlue glue{bus, kDpPortC0, glueOwners(owners)};
    DpSession session{glue.sessionOps(), events.callbacks(), limits()};
    DpExtController ext{glue, session, DpHotplugEcOps{this, sample}};
    DpDpuDsiGuard initial{};
    static DpDisplayLimits limits() {
        DpDisplayLimits l;
        l.maxWidth = 1920; l.maxHeight = 1080;
        l.linkRateKbps = kDpRateHbr2Kbps; l.lanes = 4;
        return l;
    }
    static bool sample(void *c, GkDpEcState &out) {
        auto &r = *static_cast<PowerRig *>(c);
        ++r.reads;
        out = r.ec;
        return true;
    }
    static uint32_t read(void *c, uint32_t a) {
        auto &r = *static_cast<PowerRig *>(c);
        ++r.io;
        if (r.pixelUnreadable && a == pixel) return kMmioReadInvalid;
        if (r.breakStream && r.dpuWrites && a == kDpPortC0.dpLinkBase + kDpLinkMisc1Misc0) {
            r.breakStream = false;
            r.guardUnreadable = true;
            return kMmioReadInvalid;
        }
        if ((r.guardUnreadable || r.dpuWrites > r.failGuardAfterWrites) &&
            a == kDpDpuCtl0Base + kCtlTop)
            return kMmioReadInvalid;
        return r.fabric.read32(a);
    }
    static void write(void *c, uint32_t a, uint32_t v) {
        auto &r = *static_cast<PowerRig *>(c);
        ++r.io;
        if (a >= kDpDpuBase && a < 0x0ae6f000u) {
            ++r.dpuWrites;
            // Positive allowlist, including writes that restore the old value.
            const uint32_t page = a & ~0xfffu;
            if (page != kDpDpuIntf0Base && page != kDpDpuCtl2Base &&
                page != kDpDpuVig2Base && page != kDpDpuLm2Base &&
                page != kDpDpuLm3Base && page != kDpDpuMerge3d0Base &&
                page != kDpDpuPp2Base) ++r.outside;
        }
        r.fabric.write32(a, v);
        if (a == pixel && (v & 1u) && r.onPixelEnable) r.onPixelEnable();
    }
    static void delay(void *c, uint32_t us) {
        static_cast<PowerRig *>(c)->fabric.delayUs(us);
    }
    PowerRig() {
        events.controller = &ext;
        seedDsiState(fabric.dpu);
        CHECK(dpCaptureDsiGuard(bus, initial));
        auto &a = fabric.aux;
        const uint8_t raw[] = {0x14,0x1e,0xc4,0x81,0,0,3,0x85,2,0x10,4,8,0x10,3,0x84,3};
        a.dpcd.assign(0x300, 0);
        std::copy(raw, raw + sizeof(raw), a.dpcd.begin());
        std::fill_n(a.dpcd.begin() + 0x202, 6, 0x77);
        a.edid = glueEdid1080();
        fabric.dpu.regs[tlmmGpioCtlAddr(kDpPortC0.sbuGpio)] = 0x55;
        fabric.dpu.regs[tlmmGpioIoAddr(kDpPortC0.sbuGpio)] = 0x02;
        ec.valid = true; ec.mux = 2; ec.hpd = 1;
        session.enable();
    }
    void intact() {
        DpDpuDsiGuard after;
        CHECK(dpCaptureDsiGuard(bus, after) && dpDsiGuardEqual(initial, after));
        CHECK_EQ(outside, 0u);
    }
    void released() {
        CHECK(!session.streaming() && !glue.videoActive() && !glue.linkTrained());
        CHECK_EQ(owners.owner, 0u);
        CHECK_EQ(fabric.dpu.regs[kDpDpuIntf0Base + kIntfTimingEngineEn], 0u);
        CHECK_EQ(fabric.dpu.regs[tlmmGpioCtlAddr(kDpPortC0.sbuGpio)], 0x55u);
        CHECK_EQ(fabric.dpu.regs[tlmmGpioIoAddr(kDpPortC0.sbuGpio)], 2u);
        intact();
    }
    void linkReleased(unsigned pixelBit = 0) {
        released();
        auto &regs = fabric.link.regs;
        CHECK_EQ(regs[pixel] & 1u, pixelBit);
        CHECK_EQ(regs[dispcc + kDpPortC0.dispccLinkCbcr] & 1u, 0u);
        CHECK_EQ(regs[dispcc + kDpPortC0.dispccLinkIntfCbcr] & 1u, 0u);
        CHECK_EQ(regs[kDpPortC0.dpLinkBase + kDpLinkMainlinkCtrl] & 1u, 0u);
        CHECK_EQ(regs[kDpPortC0.qmpBase + kQmpDpPhyOff + kQmpDpPhyPdCtl], kQmpDpPhyPdCtlVal);
        CHECK(!session.provider().registration().hotplug());
        CHECK(!session.provider().broker().status().linkUp);
    }
    void attach(uint32_t t) {
        ec.valid = true; ec.mux = 2; ec.hpd = 1;
        CHECK(ext.tick(t) == Action::None);
        CHECK(ext.tick(t + 199) == Action::None);
        CHECK(ext.tick(t + 200) == Action::Connected);
        CHECK(session.streaming() && glue.videoActive() && ext.capsValid());
        CHECK_EQ(owners.owner, kDpOwnerValue);
        intact();
    }
    bool sleep() {
        return ext.suspend();
    }
    bool wake() {
        return ext.resume();
    }
};

void legacyControls() {
    PowerRig r;
    r.attach(0);
    r.ext.hotplug().reset();
    CHECK(!r.ext.hotplug().streaming() && r.session.streaming());
    CHECK(r.glue.videoActive() && r.owners.owner == kDpOwnerValue);
    r.ec.hpd = 0;
    CHECK(r.ext.tick(50000) == Action::None && r.ext.tick(51000) == Action::None);
    CHECK(r.session.streaming());
    r.session.shutdown();
    r.released();
    PowerRig s;
    s.attach(0);
    s.session.disconnect();
    CHECK(s.ext.tick(50000) == Action::None && s.ext.tick(51000) == Action::None);
    CHECK(s.ext.hotplug().streaming() && !s.session.streaming());
    s.released();
    std::printf("legacy reset_only=owner4 disconnect_only=stale_streaming\n");
}

void repeated() {
    PowerRig r;
    unsigned stale = 0, missed = 0;
    for (uint32_t n = 0; n < 64; ++n) {
        const uint32_t t = 0xffffff00u + n * 400u;
        r.attach(t);
        r.ec.hpd = 0;
        CHECK(r.ext.tick(t + 220) == Action::None);
        r.ec.hpd = 1;
        CHECK(r.ext.tick(t + 239) == Action::None && r.session.streaming());
        r.ec.mux = 3;
        CHECK(r.ext.tick(t + 250) == Action::None);
        r.ec.valid = false;
        CHECK(r.ext.tick(t + 260) == Action::None);
        r.ec.valid = true;
        if (r.ext.tick(t + 270) != Action::Rejected) ++missed;
        // Also complete a stable removal on the unpatched implementation.
        (void)r.ext.tick(t + 290);
        if (r.ext.capsValid() || r.ext.caps().valid) ++stale;
        r.released();
        CHECK_EQ(r.ext.hotplug().retryAttempts(), 0u);
        CHECK_EQ(r.events.hot0, int(n + 1));
        CHECK_EQ(r.events.hot1, int(n + 1));
    }
    CHECK_EQ(r.events.nodeOn, 1);
    CHECK_EQ(r.events.nodeOff, 0);
    CHECK_EQ(r.session.provider().registration().refFb(), 2u);
    r.session.shutdown();
    CHECK_EQ(r.events.nodeOff, 1);
    CHECK_EQ(r.session.provider().registration().refFb(), 1u);
    std::printf("cycles=64 late_removal=%u stale_caps=%u dpu_writes=%u outside=%u\n",
                missed, stale, r.dpuWrites, r.outside);
    CHECK_EQ(missed, 0u);
    CHECK_EQ(stale, 0u);
}

void power() {
    PowerRig r;
    r.attach(0);
    DpSwapRequest sw{};
    sw.sequence = 17; sw.width = 1920; sw.height = 1080; sw.strideBytes = 7680;
    CHECK(r.session.provider().submitSwap(sw));
    CHECK(r.sleep());
    const unsigned io = r.io, reads = r.reads;
    CHECK(r.sleep());
    for (uint32_t i = 0; i < 128; ++i) CHECK(r.ext.tick(300 + i * 10) == Action::None);
    const auto pending = r.session.provider().broker().status().pendingSequence;
    std::printf("sleep ec=%u mmio=%u pending=%u streaming=%d caps=%d\n",
                r.reads - reads, r.io - io, pending, r.ext.hotplug().streaming(), r.ext.capsValid());
    CHECK_EQ(r.reads, reads); CHECK_EQ(r.io, io); CHECK_EQ(pending, 0u);
    CHECK_EQ(r.events.swapsFail, 1); CHECK_EQ(r.events.hot0, 1);
    CHECK(firstLog(r.events, "swap fail") < firstLog(r.events, "hotplug 0"));
    CHECK(!r.ext.capsValid() && !r.ext.hotplug().streaming());
    r.released();
    CHECK(r.wake() && r.wake());
    r.attach(0xfffffff0u);
    CHECK_EQ(r.events.hot1, 2); CHECK_EQ(r.events.nodeOn, 1);
    CHECK(r.sleep());
    r.ec.hpd = 0;
    CHECK(r.wake());
    CHECK(r.ext.tick(500) == Action::None && r.ext.tick(10000) == Action::None);
    r.released();
    r.session.shutdown();
}

void waiting() {
    PowerRig r;
    r.owners.owner = 2;
    CHECK(r.ext.tick(0) == Action::None && r.ext.tick(200) == Action::ConnectFailed);
    CHECK_EQ(r.ext.hotplug().retryAttempts(), 1u);
    CHECK(r.sleep());
    const bool ready = r.session.provider().broker().status().published;
    const unsigned attempts = r.ext.hotplug().retryAttempts();
    const auto io = r.io;
    CHECK_EQ(r.owners.owner, 2u);
    r.owners.owner = 0;
    const Action result = r.ext.tick(700);
    std::printf("waiting attempts=%u broker_ready=%d due=%s mmio=%u\n",
                attempts, ready, dpHotplugActionName(result), r.io - io);
    CHECK(!ready && attempts == 0 && result == Action::None && r.io == io);
    CHECK(!r.ext.capsValid() && !r.session.streaming());
    CHECK(r.wake());
    r.attach(900);
    r.session.shutdown();
    r.released();
}

void drainCallback() {
    PowerRig r;
    DpEdidReadResult edid{};
    DpDpcdInfo caps{};
    CHECK(r.glue.readEdidAndCaps(edid, caps));
    struct Callback {
        DpDisplayBroker broker;
        DpSwapRequest sw{};
        unsigned calls = 0;
        bool accepted = false;
        static void complete(void *ctx, uint32_t seq, bool ok) {
            auto &c = *static_cast<Callback *>(ctx);
            ++c.calls;
            CHECK(!ok && seq == 17);
            c.sw.sequence = 18;
            c.accepted = c.broker.submitSwap(c.sw);
        }
    } c;
    DpDisplayCallbacks ops{};
    ops.ctx = &c;
    ops.onSwapComplete = Callback::complete;
    c.broker.setCallbacks(ops);
    CHECK(c.broker.onEdid(edid, true, nullptr));
    CHECK(c.broker.startVideo() == DpDisplayError::Ok);
    c.sw.sequence = 17; c.sw.width = 1920; c.sw.height = 1080; c.sw.strideBytes = 7680;
    CHECK(c.broker.submitSwap(c.sw));
    c.broker.onDisconnect();
    c.broker.onVsync(1000000);
    std::printf("drain accepted=%d pending=%u callbacks=%u\n",
                c.accepted, c.broker.status().pendingSequence, c.calls);
    CHECK(!c.accepted && c.broker.status().pendingSequence == 0 && c.calls == 1);
}

void backoff() {
    PowerRig r;
    r.owners.owner = 2;
    const uint32_t t = 0xffffff00u;
    CHECK(r.ext.tick(t) == Action::None);
    unsigned attempts = 0;
    for (unsigned due : {200u,700u,1700u,3700u,7700u,15700u,23700u,31700u}) {
        const auto io = r.io;
        CHECK(r.ext.tick(t + due - 1) == Action::None && r.io == io);
        CHECK(r.ext.tick(t + due) == Action::ConnectFailed);
        CHECK_EQ(r.ext.hotplug().retryAttempts(), ++attempts);
        CHECK_EQ(r.owners.owner, 2u);
    }
    r.owners.owner = 0;
    r.ec.mux = 3;
    const auto io = r.io;
    const Action collision = r.ext.tick(t + 39700);
    const auto retryIo = r.io - io;
    CHECK(r.ext.tick(t + 39720) == Action::Rejected);
    const auto idle = r.io;
    for (unsigned n = 0; n < 1000; ++n)
        CHECK(r.ext.tick(t + 39730 + n * 10) == Action::None);
    std::printf("backoff attempts=%u collision=%s retry_io=%u idle_io=%u\n",
                attempts, dpHotplugActionName(collision), retryIo, r.io - idle);
    CHECK(collision == Action::None && retryIo == 0);
    CHECK_EQ(r.io, idle);
    CHECK_EQ(r.ext.hotplug().retryAttempts(), 0u);
    r.released();
}

void faults() {
    PowerRig r;
    r.fabric.dpu.regs[kDpDpuIntf1Base + kIntfTimingEngineEn] = 0;
    CHECK(r.ext.tick(0) == Action::None && r.ext.tick(200) == Action::ConnectFailed);
    CHECK_EQ(r.dpuWrites, 0u);
    CHECK_EQ(r.owners.owner, 0u);
    CHECK(!r.glue.videoActive() && r.events.hot1 == 0);
    seedDsiState(r.fabric.dpu);
    CHECK(r.ext.tick(699) == Action::None && r.ext.tick(700) == Action::Connected);
    r.intact();
    const auto writes = r.dpuWrites;
    r.guardUnreadable = true;
    bool ok = r.sleep();
    CHECK_EQ(r.dpuWrites, writes);
    // A pre-write stop error must not free the port under a live pipe.
    CHECK_EQ(r.owners.owner, kDpOwnerValue);
    CHECK(r.glue.dpuResult().error == DpDpuError::BusReadInvalid && r.glue.videoActive());
    r.guardUnreadable = false;
    const auto io = r.io, reads = r.reads;
    bool resumed = r.wake();
    CHECK(r.ext.tick(1700) == Action::None);
    std::printf("guard_fault accepted=%d resumed=%d residual_active=%d owner=%u\n",
                ok, resumed, r.glue.videoActive(), r.owners.owner);
    CHECK(!ok && !resumed && r.io == io && r.reads == reads);
    r.intact();
    const bool recovered = r.sleep();
    CHECK(recovered && r.wake());
    std::printf("recovery accepted=%d active=%d owner=%u hot0=%d\n",
                recovered, r.glue.videoActive(), r.owners.owner, r.events.hot0);
    r.released();
    CHECK_EQ(r.events.hot0, 1);
}

void lateRequests() {
    PowerRig r;
    r.attach(0);
    CHECK(r.session.provider().selectMode(0));
    CHECK_EQ(r.events.applies, 1);
    CHECK(r.sleep());
    const auto io = r.io;
    const auto applies = r.events.applies;
    CHECK(!r.session.provider().selectMode(0));
    CHECK(!r.session.connect());
    std::printf("late_mode applies=%d connect_io=%u\n", r.events.applies - applies, r.io - io);
    CHECK_EQ(r.events.applies, applies);
    CHECK_EQ(r.io, io);
    r.released();
    CHECK(r.wake());
    r.attach(1000);
    CHECK(r.session.provider().selectMode(0));
    CHECK_EQ(r.events.applies, applies + 1);
    r.session.shutdown();
    r.released();
}

void shutdownFault() {
    PowerRig r;
    r.attach(0);
    r.guardUnreadable = true;
    r.session.shutdown();
    const auto io = r.io, reads = r.reads;
    CHECK(r.ext.tick(500) == Action::None);
    std::printf("shutdown owner=%u video=%d hot0=%d nodeOff=%d late_ec=%u\n",
                r.owners.owner, r.glue.videoActive(), r.events.hot0, r.events.nodeOff, r.reads - reads);
    CHECK_EQ(r.reads, reads);
    CHECK_EQ(r.events.nodeOff, 0);
    CHECK_EQ(r.events.hot0, 0);
    CHECK(r.session.state() == DpSessionState::Error);
    CHECK_EQ(r.owners.owner, kDpOwnerValue);
    CHECK(!r.session.onEdid(makeEdid2()));
    CHECK(!r.session.connect());
    CHECK_EQ(r.io, io);
    r.guardUnreadable = false;
    r.session.shutdown();
    CHECK_EQ(r.events.hot0, 1);
    CHECK_EQ(r.events.nodeOff, 1);
    CHECK(r.session.state() == DpSessionState::Off);
    CHECK_EQ(r.session.provider().registration().refFb(), 1u);
    r.released();
}

void postGuardFault() {
    PowerRig r;
    r.attach(0);
    r.ec.hpd = 0;
    r.failGuardAfterWrites = r.dpuWrites;
    CHECK(r.ext.tick(250) == Action::None);
    CHECK(r.ext.tick(270) == Action::Disconnected);
    CHECK(r.glue.dpuResult().error == DpDpuError::GuardMismatch);
    CHECK(!r.glue.videoActive() && r.owners.owner == 0);
    r.failGuardAfterWrites = ~0u;
    const auto io = r.io, reads = r.reads;
    const bool woke = r.wake();
    r.ec.hpd = 1;
    (void)r.ext.tick(300);
    (void)r.ext.tick(500);
    std::printf("postguard resumed=%d late_ec=%u late_io=%u\n", woke, r.reads - reads, r.io - io);
    CHECK(!woke && io == r.io && reads == r.reads);
    r.session.shutdown();
    r.released();
}

void callbackPower() {
    // Invoke PM synchronously from the provider, without overlapping threads.
    PowerRig r;
    r.attach(0);
    r.events.resumeOnOff = true;
    CHECK(r.sleep());
    const auto io = r.io, reads = r.reads;
    const auto a = r.ext.tick(1000);
    const auto b = r.ext.tick(1200);
    std::printf("nested_resume accepted=%d calls=%u ec=%u io=%u late=%s\n",
                r.events.nestedAccepted, r.events.nestedCalls, r.reads - reads, r.io - io,
                dpHotplugActionName(b));
    CHECK(!r.events.nestedAccepted && r.events.nestedCalls == 1);
    CHECK(a == Action::None && b == Action::None && io == r.io && reads == r.reads);
    r.session.shutdown();
    r.released();

    PowerRig s;
    s.events.sleepOnOn = true;
    CHECK(s.ext.tick(0) == Action::None && s.ext.tick(200) == Action::Connected);
    std::printf("nested_suspend accepted=%d calls=%u session=%d video=%d owner=%u\n",
                s.events.nestedAccepted, s.events.nestedCalls, s.session.streaming(),
                s.glue.videoActive(), s.owners.owner);
    CHECK(!s.events.nestedAccepted && s.events.nestedCalls == 1);
    CHECK(s.session.streaming() && s.glue.videoActive() && s.owners.owner == kDpOwnerValue);
    CHECK(s.sleep());
    s.released();
}

// A timer event alone is deferred by the controller. Direct session calls
// from the same worker must not tear down hardware inside the enable write.
void cancelAttach(bool atHotplug) {
    PowerRig r;
    unsigned calls = 0;
    auto unplug = [&] {
        if (++calls != 1) return;
        r.ec.hpd = 0;
        const auto io = r.io, reads = r.reads;
        CHECK(r.ext.tick(201) == Action::None && reads == r.reads);
        r.session.disconnect();
        r.session.disconnect();
        CHECK_EQ(r.io, io);
        CHECK_EQ(r.owners.owner, kDpOwnerValue);
    };
    if (atHotplug) r.events.onHot = [&](bool on) { if (on) unplug(); };
    else r.onPixelEnable = unplug;
    CHECK(r.ext.tick(0) == Action::None);
    const auto a = r.ext.tick(200);
    std::printf("attach_cancel hot=%d result=%s video=%d session=%d pixel=%u owner=%u events=%d/%d\n",
                atHotplug, dpHotplugActionName(a), r.glue.videoActive(), r.session.streaming(),
                r.fabric.link.regs[r.pixel] & 1u, r.owners.owner, r.events.hot1, r.events.hot0);
    CHECK_EQ(calls, 1u);
    CHECK(a == Action::ConnectFailed && !r.ext.hotplug().streaming());
    CHECK_EQ(r.events.hot1, atHotplug ? 1 : 0);
    CHECK_EQ(r.events.hot0, r.events.hot1);
    r.linkReleased();
    CHECK(r.ext.tick(210) == Action::None && r.ext.tick(230) == Action::Disconnected);
    CHECK(!r.ext.capsValid() && r.ext.hotplug().retryAttempts() == 0);
    r.events.onHot = {};
    r.onPixelEnable = {};
    r.attach(400);
    CHECK_EQ(r.events.nodeOn, 1);
    r.session.shutdown();
    CHECK_EQ(r.events.hot0, r.events.hot1);
    r.linkReleased();
}

void nestedSessionCalls() {
    PowerRig r;
    unsigned calls = 0;
    r.events.onHot = [&](bool on) {
        ++calls;
        const auto io = r.io;
        if (calls <= 2) {
            if (!on) CHECK(!r.session.onEdid(makeEdid2()));
            CHECK(!r.session.connect());
        }
        CHECK_EQ(r.io, io);
    };
    r.attach(0);
    CHECK(r.glue.linkTrained() && r.session.provider().registration().hotplug());
    r.ec.hpd = 0;
    CHECK(r.ext.tick(210) == Action::None && r.ext.tick(230) == Action::Disconnected);
    std::printf("callback_duplicate calls=%u session=%d video=%d owner=%u events=%d/%d\n",
                calls, r.session.streaming(), r.glue.videoActive(), r.owners.owner,
                r.events.hot1, r.events.hot0);
    CHECK_EQ(calls, 2u);
    CHECK_EQ(r.events.hot1, 1);
    CHECK_EQ(r.events.hot0, 1);
    r.linkReleased();
    r.events.onHot = {};
    r.attach(300);
    r.session.shutdown();
    r.linkReleased();
}

void cancelBlocked() {
    PowerRig r;
    r.onPixelEnable = [&] {
        r.session.disconnect();
        r.guardUnreadable = true;
    };
    CHECK(r.ext.tick(0) == Action::None && r.ext.tick(200) == Action::ConnectFailed);
    CHECK(r.session.stopPending() && r.ext.suspended());
    CHECK_EQ(r.owners.owner, kDpOwnerValue);
    CHECK_EQ(r.fabric.link.regs[r.pixel] & 1u, 0u);
    CHECK_EQ(r.events.hot1, 0);
    CHECK_EQ(r.events.hot0, 0);
    const auto io = r.io;
    CHECK(!r.wake() && r.ext.tick(700) == Action::None && r.io == io);
    r.onPixelEnable = {};
    r.guardUnreadable = false;
    CHECK(r.sleep());
    r.linkReleased();
    CHECK(r.wake());
    r.attach(900);
    r.events.onHot = [&](bool on) {
        if (!on) {
            r.session.shutdown();
            r.session.disconnect();
            CHECK_EQ(r.events.nodeOff, 0);
        }
    };
    CHECK(r.sleep());
    CHECK_EQ(r.events.hot0, 1);
    CHECK_EQ(r.events.nodeOff, 1);
    CHECK(!r.session.provider().registration().enabled());
    r.linkReleased();
}

// The cable remains present across shutdown. Neither pending teardown nor
// the retry timer may re-enable a removed service. Exercise wraparound too.
void shutdownOnAttach(bool blockDpu, bool blockPixel) {
    PowerRig r;
    const uint32_t t = 0xffffff00u;
    r.events.onHot = [&](bool on) {
        if (!on || r.events.hot1 != 1) return;
        DpSwapRequest sw{};
        sw.sequence = 17; sw.width = 1920; sw.height = 1080; sw.strideBytes = 7680;
        CHECK(r.session.provider().submitSwap(sw));
        r.guardUnreadable = blockDpu;
        r.pixelUnreadable = blockPixel;
        r.session.shutdown();
        r.session.disconnect(); // must not downgrade the queued shutdown
    };
    CHECK(r.ext.tick(t) == Action::None);
    CHECK(r.ext.tick(t + 200) == Action::ConnectFailed);
    std::printf("shutdown_block dpu=%d pixel=%d pending=%d owner=%u branch=%u hot0=%d\n",
                blockDpu, blockPixel, r.session.stopPending(), r.owners.owner,
                r.fabric.link.regs[r.pixel] & 1u, r.events.hot0);
    if (blockDpu || blockPixel) {
        CHECK(r.session.stopPending() && r.ext.suspended());
        CHECK_EQ(r.owners.owner, kDpOwnerValue);
        CHECK_EQ(r.events.nodeOff, 0);
        CHECK_EQ(r.events.hot0, 0);
        CHECK(!r.sleep() && !r.wake());
        if (blockPixel && blockDpu) {
            // The clock becomes readable before the DSI guard. The second
            // blocker must preserve the same lease and shutdown request.
            r.pixelUnreadable = false;
            CHECK(!r.sleep() && r.session.stopPending());
            CHECK_EQ(r.fabric.link.regs[r.pixel] & 1u, 0u);
            CHECK_EQ(r.owners.owner, kDpOwnerValue);
            CHECK_EQ(r.events.hot0, 0);
            CHECK_EQ(r.events.nodeOff, 0);
        }
        r.guardUnreadable = r.pixelUnreadable = false;
        CHECK(r.sleep()); // PM retries disconnect(), not shutdown().
    }
    CHECK(!r.session.stopPending());
    CHECK_EQ(r.events.nodeOff, 1);
    CHECK_EQ(r.events.hot0, 1);
    CHECK_EQ(r.events.swapsFail, 1);
    CHECK_EQ(r.events.swapsOk, 0);
    CHECK_EQ(r.session.provider().broker().status().pendingSequence, 0u);
    CHECK(firstLog(r.events, "swap fail") < firstLog(r.events, "hotplug 0"));
    CHECK(firstLog(r.events, "hotplug 0") < firstLog(r.events, "node+service off"));
    CHECK(!r.session.provider().registration().enabled());
    CHECK_EQ(r.session.provider().registration().refFb(), 1u);
    CHECK(r.ext.hotplug().retryAttempts() == 0 && !r.ext.capsValid());
    const auto io = r.io, reads = r.reads;
    const auto due = r.ext.tick(t + 700);
    std::printf("shutdown_retry dpu=%d pixel=%d due=%s reads=%u io=%u nodes_off=%d hot1=%d\n",
                blockDpu, blockPixel, dpHotplugActionName(due), r.reads - reads,
                r.io - io, r.events.nodeOff, r.events.hot1);
    CHECK(due == Action::None && io == r.io && reads == r.reads);
    CHECK(!r.session.onEdid(makeEdid2()) && !r.session.connect());
    CHECK_EQ(r.events.hot1, 1);
    r.linkReleased();
    r.events.onHot = {};
    r.session.enable();
    CHECK(r.wake());
    r.attach(t + 1000);
    CHECK_EQ(r.events.nodeOn, 2);
    r.session.shutdown();
    CHECK_EQ(r.events.nodeOff, 2);
    r.linkReleased();
}

// A fast replug keeps the old node alive. If another owner won the port,
// stale clients must not apply hardware modes during the retry interval.
void failedReplug() {
    PowerRig r;
    r.attach(0);
    r.ec.hpd = 0;
    CHECK(r.ext.tick(220) == Action::None && r.ext.tick(240) == Action::Disconnected);
    r.linkReleased();
    r.ec.hpd = 1;
    r.owners.owner = 2;
    CHECK(r.ext.tick(260) == Action::None && r.ext.tick(460) == Action::ConnectFailed);
    CHECK(r.session.provider().registration().published());
    const bool selected = r.session.provider().selectMode(0);
    std::printf("callback_stale_mode accepted=%d applies=%d owner=%u\n",
                selected, r.events.applies, r.owners.owner);
    CHECK(!selected && r.events.applies == 0);
    CHECK(!r.session.provider().broker().status().published);
    CHECK_EQ(r.owners.owner, 2u);
    CHECK_EQ(r.events.hot0, 1);
    CHECK_EQ(r.events.hot1, 1);
    r.owners.owner = 0;
    CHECK(r.ext.tick(959) == Action::None && r.ext.tick(960) == Action::Connected);
    CHECK(r.session.provider().selectMode(0));
    CHECK_EQ(r.events.applies, 1);
    CHECK_EQ(r.events.nodeOn, 1);
    CHECK_EQ(r.events.hot1, 2);
    r.session.shutdown();
    r.linkReleased();
}

void reprogramPixel(bool borrowed) {
    MockLinkHw hw;
    auto &branch = hw.regs[PowerRig::pixel];
    branch = unsigned(borrowed);
    auto bus = hw.bus();
    DpCtrl ctrl(bus, kDpPortC0);
    DpStream stream(bus, kDpPortC0, ctrl);
    CHECK(ctrl.enableMainlink());
    CHECK(stream.program(dpMode1024x768p60(), kDpRateHbr2Kbps, 4u) == DpStreamError::Ok);
    CHECK(stream.program(dpMode1080p60(), kDpRateHbr2Kbps, 4u) == DpStreamError::Ok);
    CHECK((branch & 1u) && stream.pixelClockOn());
    stream.stop();
    stream.stop();
    std::printf("branch_reprogram borrowed=%d pixel=%u\n", borrowed, branch & 1u);
    CHECK_EQ(branch & 1u, unsigned(borrowed));
    CHECK(!stream.pixelClockOn());
}

void pixelTimeout(bool borrowed) {
    PowerRig r;
    auto &branch = r.fabric.link.regs[r.pixel];
    branch = (1u << 31) | unsigned(borrowed); // CLK_OFF never clears.
    CHECK(r.ext.tick(0) == Action::None && r.ext.tick(200) == Action::ConnectFailed);
    CHECK(r.glue.streamResult().error == DpStreamError::PixelClockFailed);
    std::printf("branch_timeout borrowed=%d pixel=%u owner=%u hot=%d\n",
                borrowed, branch & 1u, r.owners.owner, r.events.hot1);
    CHECK_EQ(r.events.hot1, 0);
    r.linkReleased(borrowed);
    branch &= ~(1u << 31);
    CHECK(r.ext.tick(699) == Action::None && r.ext.tick(700) == Action::Connected);
    CHECK_EQ(r.events.hot1, 1);
    r.session.shutdown();
    CHECK_EQ(r.events.hot0, 1);
    r.linkReleased(borrowed);
}

void blockedStop(bool duringPrepare) {
    PowerRig r;
    if (duringPrepare) {
        // DPU is prepared, not running. Fail inside real stream programming,
        // then make the DSI guard unreadable during the rollback.
        r.breakStream = true;
        CHECK(r.ext.tick(0) == Action::None && r.ext.tick(200) == Action::ConnectFailed);
        CHECK(!r.breakStream && r.guardUnreadable && !r.glue.videoActive());
        CHECK(r.fabric.dpu.regs[kDpDpuVig2Base + kSsppSrcSize] != 0);
    } else {
        r.attach(0);
        DpSwapRequest sw{};
        sw.sequence = 17; sw.width = 1920; sw.height = 1080; sw.strideBytes = 7680;
        CHECK(r.session.provider().submitSwap(sw));
        r.ec.hpd = 0;
        r.guardUnreadable = true;
        CHECK(r.ext.tick(300) == Action::None);
        CHECK(r.ext.tick(320) == Action::Disconnected);
        CHECK_EQ(r.events.swapsFail, 1);
        CHECK(r.glue.videoActive());
    }
    const char *name = duringPrepare ? "rollback" : "unplug";
    std::printf("blocked_%s owner=%u hot0=%d video=%d attempts=%u\n",
                name, r.owners.owner, r.events.hot0, r.glue.videoActive(),
                r.ext.hotplug().retryAttempts());
    CHECK(r.glue.dpuResult().error == DpDpuError::BusReadInvalid);
    CHECK(r.owners.owner == kDpOwnerValue && r.events.hot0 == 0);
    CHECK(!r.ext.capsValid() && r.ext.hotplug().retryAttempts() == 0);
    CHECK(!r.session.streaming() && r.session.state() == DpSessionState::Error);
    const auto reads = r.reads, io = r.io;
    r.ec.hpd = 1;
    for (unsigned i = 0; i < 1000; ++i) (void)r.ext.tick(500 + 10 * i);
    std::printf("blocked_%s late_ec=%u late_io=%u\n", name, r.reads - reads, r.io - io);
    CHECK_EQ(r.reads, reads);
    CHECK_EQ(r.io, io);
    CHECK(!r.wake());
    const auto writes = r.dpuWrites;
    CHECK(!r.sleep());
    CHECK_EQ(r.dpuWrites, writes);
    CHECK_EQ(r.owners.owner, kDpOwnerValue);
    CHECK_EQ(r.events.hot0, 0);
    r.guardUnreadable = false;
    CHECK(r.sleep());
    r.released();
    CHECK_EQ(r.events.hot0, duringPrepare ? 0 : 1);
    CHECK_EQ(r.events.swapsFail, duringPrepare ? 0 : 1);
    CHECK_EQ(r.fabric.dpu.regs[kDpDpuVig2Base + kSsppSrcSize], 0u);
    CHECK(r.wake());
    r.attach(11000);
    CHECK_EQ(r.events.nodeOn, 1);
    r.session.shutdown();
    r.released();
}
} // namespace

static void testPowerLifecycle() {
    legacyControls();
    repeated();
    power();
    waiting();
    drainCallback();
    backoff();
    faults();
    callbackPower();
    cancelAttach(false);
    cancelAttach(true);
    nestedSessionCalls();
    cancelBlocked();
    shutdownOnAttach(false, false);
    shutdownOnAttach(true, false);
    shutdownOnAttach(false, true);
    shutdownOnAttach(true, true);
    failedReplug();
    reprogramPixel(false);
    reprogramPixel(true);
    pixelTimeout(false);
    pixelTimeout(true);
    blockedStop(false);
    blockedStop(true);
    lateRequests();
    shutdownFault();
    postGuardFault();
}

namespace reentry {
struct Fixture {
    DpHotplugManager m;
    bool present = false, valid = true, nested = false;
    bool pollOnRead = false;
    unsigned reads = 0, edids = 0, starts = 0, stops = 0, nestedActions = 0;
    void pollAgain() {
        if (nested) return;
        nested = true;
        if (m.tick(0) != DpHotplugAction::None) ++nestedActions;
        nested = false;
    }
    static bool read(void *p, GkDpEcState &out) {
        auto &f = *static_cast<Fixture *>(p);
        ++f.reads;
        if (f.pollOnRead) f.pollAgain();
        out.valid = f.valid;
        out.mux = 2;
        out.hpd = f.present;
        return true;
    }
    static bool edid(void *p, DpEdidReadResult &) {
        ++static_cast<Fixture *>(p)->edids;
        return true;
    }
    static bool start(void *p, const DpEdidReadResult &) {
        auto &f = *static_cast<Fixture *>(p);
        ++f.starts;
        f.present = false;
        f.pollAgain();
        return true;
    }
    static void stop(void *p) {
        auto &f = *static_cast<Fixture *>(p);
        ++f.stops;
        f.present = true;
        f.pollAgain();
    }
    DpHotplugOps ops() { return {this, read, edid, start, stop}; }
};

static void testReentry() {
    Fixture idle;
    bool headless = idle.m.tick(0) == DpHotplugAction::None;
    idle.m.configure(idle.ops());
    for (unsigned t = 0; t < 10000; t += 10) {
        idle.valid = t < 5000;
        headless &= idle.m.tick(t) == DpHotplugAction::None;
    }
    headless &= idle.reads == 1000 && !idle.edids && !idle.starts && !idle.stops &&
                idle.m.state() == DpHotplugState::Idle;

    // With the normal debounce, even an empty port must not recursively
    // read the EC if its callback pumps another timer event.
    Fixture empty;
    empty.pollOnRead = true;
    empty.m.configure(empty.ops());
    bool single = empty.m.tick(0) == DpHotplugAction::None;
    single &= empty.reads == 1 && !empty.edids && !empty.starts && !empty.stops;

    // Zero debounce permits two transitions at the same clock tick. The
    // following *outer* poll must consume each changed EC snapshot once.
    Fixture f;
    DpHotplugConfig cfg;
    cfg.plugDebounceMs = cfg.unplugDebounceMs = 0;
    f.m.configure(f.ops(), cfg);
    f.present = true;
    bool ok = f.m.tick(0) == DpHotplugAction::Connected;
    ok &= f.m.streaming() && f.m.stableInput() == 1 && f.stops == 0;
    ok &= f.m.tick(0) == DpHotplugAction::Disconnected;
    ok &= !f.m.streaming() && f.m.stableInput() == 0 && f.starts == 1;
    ok &= f.m.tick(0) == DpHotplugAction::Connected;
    ok &= f.reads == 3 && f.edids == 2 && f.starts == 2 && f.stops == 1 &&
          f.nestedActions == 0 && f.m.streaming() && f.m.stableInput() == 1;
    std::printf("headless=%d emptyReads=%u reentry=%d reads=%u starts=%u stops=%u nested=%u\n",
                headless, empty.reads, ok, f.reads, f.starts, f.stops, f.nestedActions);
    CHECK(headless && single && ok);
}
} // namespace reentry
