// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "Camera/CameraSlots.h"

#include <assert.h>
#include <initializer_list>
#include <stdio.h>

using namespace gkcam::slots;

// Synthetic storage only. No pixel content participates in the decision.
static uint8_t storage[0x400000];
static constexpr Access front{7, 33, 1, true, true, true};
static constexpr Access rear{8, 34, 2, true, true, true};

struct Fixture {
    Sample before, after;
    RawCopy copy;
    Receipt proof;

    Fixture(Access a = front, uint64_t seq = 10, uint64_t ns = 120, uint32_t slot = 0) {
        Control c = {0x4743414d, 1, 3, a.camera, a.camera,
                     1632, 1224, 2040, 2048, 2506752, 0, 0, 0,
                     seq, ns, slot, 1200, 48, 55, 9, 0, 0, 0};
        if (a.camera == 2) {
            c.width = 2104;
            c.height = 1560;
            c.lineBytes = 2630;
            c.stride = 2640;
            c.frameBytes = 4118400;
            c.bayerOrder = c.rotate180 = 1;
        }
        before = {a, ns + 1, c};
        after = {a, ns + 2, c};
        copy = {storage, c.frameBytes};
        proof = {a.generation, a.lease, c, copy, true, true, true, true};
    }

    void mirror() { after.page = proof.published = before.page; }

    void expect(CameraSlots &s, Status wanted, uint64_t missed = 0) const {
        const auto r = s.check(before, after, copy, &proof);
        assert(r.status == wanted && r.missed == missed);
    }
};

static void layoutAndStability() {
    for (Access a : {front, rear}) {
        CameraSlots s;
        assert(s.begin(a, 9, 100));
        for (auto member : {&Control::magic, &Control::version, &Control::width,
                            &Control::height, &Control::lineBytes, &Control::stride,
                            &Control::frameBytes, &Control::bayerOrder, &Control::rotate180,
                            &Control::reserved0, &Control::frameSlot}) {
            Fixture f(a);
            f.before.page.*member = UINT32_MAX;
            f.mirror();
            f.expect(s, Status::Layout);
        }
        Fixture f(a);
        f.before.page.stride = f.before.page.lineBytes;
        f.before.page.frameBytes = f.before.page.stride * f.before.page.height;
        f.mirror();
        f.expect(s, Status::Layout);
        for (auto member : {&Control::frameSlot, &Control::expLines, &Control::againVal,
                            &Control::meanLuma, &Control::pkts, &Control::ecc, &Control::crc}) {
            Fixture changed(a);
            ++(changed.after.page.*member);
            changed.expect(s, Status::Changed);
        }
        for (auto member : {&Control::frameSeq, &Control::frameTimestampNs}) {
            Fixture changed(a);
            ++(changed.after.page.*member);
            changed.expect(s, Status::Changed);
        }
        Fixture ok(a);
        ok.before.page.availMask = a.camera;
        ok.expect(s, Status::Changed);
        ok.mirror();
        ok.expect(s, Status::Accepted);
    }
}

static void provenance() {
    CameraSlots s;
    assert(s.begin(front, 9, 100));
    Fixture ok;
    assert(s.check(ok.before, ok.after, ok.copy, nullptr).status == Status::Unconfirmed);
    for (auto member : {&Receipt::heldThroughCopy, &Receipt::dmaComplete,
                        &Receipt::cpuSynchronized}) {
        Fixture f;
        f.proof.*member = false;
        f.expect(s, Status::Unconfirmed);
    }
    for (auto member : {&Receipt::generation, &Receipt::lease}) {
        Fixture f;
        ++(f.proof.*member);
        f.expect(s, Status::Unconfirmed);
    }
    Fixture f;
    ++f.proof.published.frameSeq;
    f.expect(s, Status::Unconfirmed);
    f = ok;
    ++f.proof.published.frameSlot;
    f.expect(s, Status::Unconfirmed);
    f = ok;
    ++f.proof.published.frameTimestampNs;
    f.expect(s, Status::Unconfirmed);
    f = ok;
    f.copy.data = f.proof.destination.data = nullptr;
    f.expect(s, Status::BadCopy);
    f = ok;
    ++f.proof.destination.data;
    f.expect(s, Status::BadCopy);
    f = ok;
    --f.proof.destination.bytes;
    f.expect(s, Status::BadCopy);
    for (size_t bytes : {size_t(0), ok.copy.bytes - 1, ok.copy.bytes + 1,
                         sizeof(storage), SIZE_MAX}) {
        f = ok;
        f.proof.destination.bytes = f.copy.bytes = bytes;
        f.expect(s, Status::BadCopy);
    }
    ok.expect(s, Status::Accepted);
}

static void lifetime() {
    for (auto member : {&Access::authorized, &Access::exclusive, &Access::ledLit}) {
        Access denied = front;
        denied.*member = false;
        for (int side = 0; side < 2; ++side) {
            CameraSlots s;
            assert(!s.begin(denied, 9, 100));
            assert(s.begin(front, 9, 100));
            Fixture f;
            (side ? f.before : f.after).access = denied;
            f.expect(s, Status::Revoked);
            Fixture().expect(s, Status::Closed);
            assert(!s.begin(front, 9, 100));
        }
    }
    for (unsigned state : {0U, 2U, 3U, 4U, 5U, 8U}) {
        CameraSlots s;
        assert(s.begin(front, 9, 100));
        Fixture f;
        f.after.page.state = state;
        f.expect(s, Status::Inactive);
        Fixture().expect(s, Status::Closed);
    }
    for (unsigned mask : {0U, 2U, 5U}) {
        CameraSlots s;
        assert(s.begin(front, 9, 100));
        Fixture f;
        f.before.page.availMask = mask;
        f.expect(s, Status::Inactive);
    }
    for (unsigned fault = 0; fault < 6; ++fault) {
        CameraSlots s;
        assert(s.begin(front, 9, 100));
        Fixture f;
        switch (fault) {
        case 0: f.after.page.kernelErr = -19; break;
        case 1: f.before.page.activeCam = 2; break;
        case 2: f.after.access.lease++; break;
        case 3: f.before.access.camera = 2; break;
        case 4: f.proof.interlocked = false; f.proof.dmaComplete = false; break;
        case 5: f.after.access.generation++; break;
        }
        f.expect(s, fault < 2 ? Status::Inactive :
                    fault == 5 ? Status::WrongGeneration : Status::Revoked);
        Fixture().expect(s, Status::Closed);
    }
}

static void progression() {
    CameraSlots s;
    Fixture().expect(s, Status::Closed);
    for (auto field : {&Access::generation, &Access::lease}) {
        Access bad = front;
        bad.*field = 0;
        assert(!s.begin(bad, 9, 100));
    }
    Access bad = front;
    bad.camera = 3;
    assert(!s.begin(bad, 9, 100));
    assert(!s.begin(front, 9, 0) && !s.begin(front, UINT64_MAX, 100));
    assert(s.begin(front, 9, 100));
    assert(!s.begin(rear, 9, 100));
    Fixture(front, 9).expect(s, Status::Sequence);
    Fixture(front, 10, 0).expect(s, Status::Timestamp);
    Fixture(front, 10, 100).expect(s, Status::Timestamp);
    Fixture(front, 10, 120, 1).expect(s, Status::WrongSlot);
    Fixture f;
    f.before.observedNs = 119;
    f.expect(s, Status::Timestamp);
    f = Fixture();
    f.after.observedNs = 120;
    f.expect(s, Status::Timestamp);
    Fixture(front, 12, 130).expect(s, Status::Accepted, 2);
    Fixture(front, 12, 140).expect(s, Status::Sequence);
    Fixture(front, 11, 140, 1).expect(s, Status::Sequence);
    Fixture(front, 13, 130, 1).expect(s, Status::Timestamp);
    Fixture(front, 13, 129, 1).expect(s, Status::Timestamp);
    Fixture rollback(front, 13, 131, 1);
    rollback.before.observedNs = 131;
    rollback.expect(s, Status::Timestamp);
    Fixture(front, 13, 140, 1).expect(s, Status::Accepted);
    Fixture(front, 14, 150, 1).expect(s, Status::WrongSlot);
    Fixture(front, 15, 160, 1).expect(s, Status::Accepted, 1);
    s.stop(front.generation);
    assert(!s.begin(front, 15, 170) && !s.begin(rear, 14, 170) && !s.begin(rear, 15, 161));
    assert(s.begin(rear, 16, 170));
    s.stop(front.generation);
    Fixture().expect(s, Status::WrongGeneration);
    Fixture(rear, 16, 180).expect(s, Status::Sequence);
    Fixture(rear, 17, 160).expect(s, Status::Timestamp);
    Fixture(rear, 17, 180).expect(s, Status::Accepted);
    Fixture(rear, 18, 190, 1).expect(s, Status::Accepted);
    CameraSlots limit;
    assert(limit.begin(front, 0, 100));
    Fixture(front, 0).expect(limit, Status::Sequence);
    Fixture(front, UINT64_MAX).expect(limit, Status::Accepted, UINT64_MAX - 1);
    Fixture(front, 0, 150, 1).expect(limit, Status::Sequence);
    Fixture(front, 1, 155).expect(limit, Status::Sequence);
}

int main() {
    layoutAndStability();
    provenance();
    lifetime();
    progression();
    puts("camera slots: layout, publication, copy binding, lifetime and progression passed");
}
