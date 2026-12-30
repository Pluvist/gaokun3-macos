// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host-only test of QRTR -> QMI -> worker sample timing -> live snapshot readers.
#include "GaokunSlpi.h"
#include "GaokunSlpiAlsModel.h"
#include <cassert>
#include <cstdio>
#include <vector>
using namespace gaokun::slpi;
namespace qmi = gaokun::slpi_qmi;
using gaokun::slpi_als::AlsSample;
struct IOLock { bool held = false; };
static void IOLockLock(IOLock *lk) { assert(!lk->held); lk->held = true; }
static void IOLockUnlock(IOLock *lk) { assert(lk->held); lk->held = false; }
static uint64_t uptime = 800, slept = 0;
static uint64_t mach_absolute_time() { return uptime * 1000000ULL; }
static uint64_t mach_continuous_time() { return (uptime + slept) * 1000000ULL; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
#include "snapshot.inc"

static constexpr qmi::Suid uid{0x1234, 0x5678};
static void bindStream(SlpiRuntime &rt) {
    rt.qrtr.helloReceived = true;
    rt.qrtr.remoteCount = 1;
    rt.qrtr.remote[0] = {qmi::kSscServiceId, 0, 9, 15};
    rt.ssc.stage = 3;
    rt.ssc.svcNode = 9;
    rt.ssc.svcPort = 15;
    rt.ssc.tracker.alsFound = true;
    rt.ssc.tracker.alsSuid = uid;
}

static void indicate(QrtrRouter &peer, unsigned port, unsigned client, qmi::Suid suid,
                     uint32_t msgId, const uint8_t *payload, uint32_t len,
                     uint64_t stamp = 0, bool timed = false, bool broken = false) {
    uint8_t id[24]{}, body[64]{}, sdu[160]{};
    qmi::PbWriter sensor{id, 0, sizeof(id), false}, event{body, 0, sizeof(body), false};
    sensor.putTag(1, 1); sensor.putFixed64(suid.lo);
    sensor.putTag(2, 1); sensor.putFixed64(suid.hi);
    event.putTag(1, 5); event.putFixed32(msgId);
    if (timed) { event.putTag(2, 1); event.putFixed64(stamp); }
    event.putBytes(3, payload, len);
    if (broken) event.putTag(2, 1); // incomplete fixed64 after a complete payload
    qmi::PbWriter top{sdu + 12, 0, sizeof(sdu) - 12, false};
    top.putBytes(2, body, event.pos);
    top.putBytes(1, id, sensor.pos);
    assert(!sensor.err && !event.err && !top.err);
    sdu[0] = qmi::kQmiTypeInd;
    qmi::wr16(sdu + 3, qmi::kQmiMsgRepSmall);
    qmi::wr16(sdu + 5, uint16_t(top.pos + 5));
    sdu[7] = 2;
    qmi::wr16(sdu + 8, uint16_t(top.pos + 2));
    qmi::wr16(sdu + 10, uint16_t(top.pos));
    assert(peer.sendData(port, 1, client, sdu, top.pos + 12) == 0);
}

static void report(SlpiRuntime &rt, QrtrRouter &peer, uint64_t stamp,
                   unsigned port = 15, bool timed = true, bool broken = false) {
    const uint8_t lux[] = {13, 0, 0, 32, 65, 16, 3}; // +10.0, high accuracy
    indicate(peer, port, kQrtrPortSscAls, uid, qmi::kMsgRepMeas, lux, sizeof(lux),
             stamp, timed, broken);
    capture(&rt);
    publish(&rt);
}

static void lookup(QrtrRouter &peer, unsigned port, const char *name) {
    uint8_t id[24]{}, data[48]{};
    qmi::PbWriter sensor{id, 0, sizeof(id), false}, event{data, 0, sizeof(data), false};
    sensor.putTag(1, 1); sensor.putFixed64(uid.lo);
    sensor.putTag(2, 1); sensor.putFixed64(uid.hi);
    event.putBytes(1, name, static_cast<uint32_t>(strlen(name)));
    event.putBytes(2, id, sensor.pos);
    assert(!sensor.err && !event.err);
    indicate(peer, port, kQrtrPortSscCtrl, qmi::kSuidLookup, qmi::kMsgRspSuid, data, event.pos);
}

static bool testServiceChanges(SlpiRuntime &rt, QrtrRouter &peer) {
    AlsSample out{};
    auto service = [&](uint32_t cmd, unsigned port, unsigned instance = 1) {
        const uint32_t words[] = {qmi::kSscServiceId, instance, 9, port};
        assert(!peer.emitCtrl(cmd, kQrtrPortCtrl, 1, kQrtrPortCtrl, words));
    };
    auto tick = [&](unsigned port, bool refuse = false) {
        uint8_t sdu[320]{};
        rt.ssc.tick(rt.qrtr, uptime, sdu, sizeof(sdu),
                    [&](unsigned from, unsigned node, unsigned to, const uint8_t *p, uint32_t n) {
            assert(node == 9 && to == port);
            return refuse ? -1 : rt.qrtr.sendData(from, node, to, p, n);
        });
    };
    auto discover = [&](unsigned port) {
        tick(port);
        assert(rt.ssc.stage == 1 && !rt.ssc.tracker.regFound);
        lookup(peer, port, "registry");
        assert(rt.ssc.tracker.regFound);
        uptime += SscController::kProbeIntervalMs;
        tick(port);
        lookup(peer, port, "ambient_light");
        tick(port);
        assert(rt.ssc.stage == 2 && rt.ssc.tracker.canEnableAls());
        uptime += SscController::kAttrTimeoutMs;
    };

    // Start from the previous test's link-down state. Exercise the actual
    // router, receive callbacks, discovery and enable instead of binding by hand.
    rt.qrtr.sendCtx = &rt;
    rt.qrtr.send = [](void *ctx, const uint8_t *p, uint32_t n) {
        auto &tx = static_cast<SlpiRuntime *>(ctx)->qrtrTx;
        return tx.sendOrQueue(p, n, [](const uint8_t *, uint32_t) { return QcomGlinkOk; });
    };
    assert(!rt.qrtr.addClient(kQrtrPortSscCtrl, sscRxCb, &rt));
    ipcrtrStateCb(&rt, nullptr, 1);
    peer.start();
    service(kQrtrTypeNewServer, 15);
    discover(15);
    tick(15, true);
    report(rt, peer, 900);
    assert(rt.ssc.stage == 2 && !rt.ssc.tracker.hasAlsStamp && !gaokun_slpi_als_ready());
    service(kQrtrTypeDelServer, 15);
    service(kQrtrTypeNewServer, 15); // same endpoint, before any worker tick
    assert(rt.ssc.stage == 0 && !rt.ssc.tracker.alsFound);
    discover(15);
    // A blocked link can leave an enable queued when only the service goes
    // away. A RESUME_TX from the same client must survive, in FIFO order.
    auto send = rt.qrtr.send;
    auto blocked = [](void *ctx, const uint8_t *p, uint32_t n) {
        auto &tx = static_cast<SlpiRuntime *>(ctx)->qrtrTx;
        return tx.sendOrQueue(p, n, [](const uint8_t *, uint32_t) { return QcomGlinkAgain; });
    };
    rt.qrtr.send = blocked;
    rt.qrtr.start();
    tick(15);
    const uint32_t resume[] = {1, kQrtrPortSscAls, 0, 0};
    assert(!rt.qrtr.emitCtrl(kQrtrTypeResumeTx, kQrtrPortSscAls, 9, 15, resume));
    assert(rt.ssc.stage == 3 && rt.qrtrTx.count == 3);
    service(kQrtrTypeDelServer, 15);
    service(kQrtrTypeNewServer, 15);
    std::vector<uint32_t> sent;
    rt.qrtrTx.flush([&](const uint8_t *p, uint32_t) {
        sent.push_back(readLe32(p + 4));
        return QcomGlinkOk;
    });
    const bool clean = sent == std::vector<uint32_t>{kQrtrTypeHello, kQrtrTypeResumeTx};
    std::printf("queued enable: flushed=%u clean=%d\n", unsigned(sent.size()), int(clean));
    rt.qrtr.send = send;
    discover(15);
    // A successful enqueue is not a send. An old high stamp at the reused
    // endpoint must not seed the new stream before Enable leaves the queue.
    rt.qrtr.send = blocked;
    tick(15);
    assert(!rt.qrtr.emitCtrl(kQrtrTypeResumeTx, kQrtrPortSscAls, 9, 15, resume));
    assert(rt.qrtrTx.count == 2);
    const uint32_t indications = rt.ssc.tracker.indCnt;
    report(rt, peer, 900);
    assert(rt.ssc.tracker.indCnt == indications + 1);
    const bool gated = !gaokun_slpi_als_ready() && !gaokun_slpi_als_read_sample(&out) &&
                       !rt.ssc.tracker.hasAlsStamp && !rt.ssc.tracker.alsMeasCnt;
    // Allow just the Enable. Unrelated control traffic must not delay ALS.
    assert(rt.qrtrTx.flush([](const uint8_t *p, uint32_t) {
        return readLe32(p + 4) == kQrtrTypeData ? QcomGlinkOk : QcomGlinkAgain;
    }) == 1);
    assert(rt.qrtrTx.count == 1);
    report(rt, peer, 80);
    const bool recovered = rt.ssc.tracker.hasAlsStamp && rt.ssc.tracker.alsStamp == 80;
    std::printf("pending enable: gated=%d recovered=%d\n", int(gated), int(recovered));
    assert(gaokun_slpi_als_read_sample(&out) && out.seq == 1);
    assert(rt.qrtrTx.flush([](const uint8_t *, uint32_t) { return QcomGlinkOk; }) == 1);
    rt.qrtr.send = send;
    service(kQrtrTypeNewServer, 15); // duplicate, no interruption
    service(kQrtrTypeNewServer, 19); // second endpoint does not revoke the first
    assert(rt.ssc.stage == 3 && gaokun_slpi_als_ready());
    service(kQrtrTypeDelServer, 15);
    assert(!gaokun_slpi_als_ready() && !gaokun_slpi_als_read_sample(&out));
    discover(19);
    tick(19);
    report(rt, peer, 999, 15);
    assert(!gaokun_slpi_als_ready() && !rt.ssc.tracker.hasAlsStamp);
    report(rt, peer, 0, 19, false);
    assert(gaokun_slpi_als_read_sample(&out) && out.seq == 1 && !rt.ssc.tracker.hasAlsStamp);
    slept += gaokun::slpi_als::kStaleTtlMs + 1;
    assert(!gaokun_slpi_als_read_sample(&out));
    report(rt, peer, 0, 19, false); // legacy streams use receipt time
    assert(gaokun_slpi_als_read_sample(&out) && out.seq == 2);
    report(rt, peer, 30, 19);
    assert(gaokun_slpi_als_read_sample(&out) && out.seq == 3);
    slept += gaokun::slpi_als::kStaleTtlMs + 1;
    report(rt, peer, 0, 19, false);
    assert(!gaokun_slpi_als_ready() && rt.ssc.tracker.alsMeasCnt == 3);
    report(rt, peer, 31, 19);
    assert(gaokun_slpi_als_read_sample(&out) && out.seq == 4);
    service(kQrtrTypeNewServer, 19, 2); // directory entry replaced in place
    const bool cleared = !gaokun_slpi_als_ready() && !gaokun_slpi_als_read_sample(&out);
    std::printf("instance replacement: stage=%u cleared=%d\n", rt.ssc.stage, int(cleared));
    if (!cleared || rt.ssc.stage != 0) return false;
    discover(19);
    tick(19);
    report(rt, peer, 0, 19);
    assert(gaokun_slpi_als_read_sample(&out) && out.seq == 1 && rt.ssc.tracker.hasAlsStamp);
    assert(!peer.emitCtrl(kQrtrTypeBye, kQrtrPortCtrl, 1, kQrtrPortCtrl, nullptr));
    assert(!gaokun_slpi_als_ready() && !gaokun_slpi_als_read_sample(&out));
    return clean && gated && recovered;
}

int main() {
    IOLock lock{};
    gSnapLock = &lock;
    SlpiRuntime rt{};
    QrtrRouter peer{};
    rt.qrtr.init(1, nullptr, nullptr);
    assert(rt.qrtr.addClient(kQrtrPortSscAls, sscRxCb, &rt) == 0);
    peer.init(9, [](void *ctx, const uint8_t *p, uint32_t n) {
        ipcrtrRxCb(ctx, nullptr, p, n);
        return 0;
    }, &rt);
    bindStream(rt);
    AlsSample out{};
    assert(!gaokun_slpi_als_ready() && !gaokun_slpi_als_read_sample(&out));
    report(rt, peer, 77);
    assert(gaokun_slpi_als_read_sample(&out) && out.seq == 1 && out.milliLux == 10000);
    assert(out.sampleMs == uptime && out.sampleAbs == mach_absolute_time());
    slept = gaokun::slpi_als::kStaleTtlMs;
    assert(gaokun_slpi_als_ready() && gaokun_slpi_als_read_sample(&out));
    ++slept;
    bool expired = !gaokun_slpi_als_read_sample(&out);
    assert(expired && !gaokun_slpi_als_ready());
    ++uptime;
    publish(&rt); // periodic publication must not extend the lifetime
    report(rt, peer, 77);
    report(rt, peer, 76);
    report(rt, peer, 0, 15, false);
    report(rt, peer, UINT64_MAX, 15, true, true);
    report(rt, peer, 78, 99);
    std::printf("native: expired=%d samples_after_replays=%u\n", int(expired), rt.ssc.tracker.alsMeasCnt);
    assert(rt.ssc.tracker.alsMeasCnt == 1u);
    assert(!gaokun_slpi_als_read_sample(&out));
    assert(!out.seq && out.milliLux == -1);
    report(rt, peer, 78);
    assert(gaokun_slpi_als_read_sample(&out) && out.sampleMs == uptime);
    assert(out.seq == 2u);
    const uint32_t words[] = {qmi::kSscServiceId, 0, 9, 15};
    assert(!peer.emitCtrl(kQrtrTypeDelServer, 15, 1, 3, words));
    assert(!gaokun_slpi_als_ready());
    assert(!gaokun_slpi_als_read_sample(&out));
    capture(&rt);
    publish(&rt);
    bindStream(rt);
    report(rt, peer, 0);
    assert(gaokun_slpi_als_read_sample(&out) && out.seq == 1u);
    ipcrtrStateCb(&rt, nullptr, 0);
    assert(!gaokun_slpi_als_read_sample(&out));
    if (!testServiceChanges(rt, peer)) return 1;
    assert(!lock.held);
    std::puts("PASS native snapshot / expiry / route reset");
}
