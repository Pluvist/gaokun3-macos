// SPDX-License-Identifier: BSD-2-Clause-Patent
// Deterministic event traces. No threads, device state or image data are needed.
#include "Camera/CameraSlots.h"

#include <stdio.h>
#include <stdlib.h>

using namespace gkcam::slots;

static void require(bool ok, int line) {
    if (!ok) {
        fprintf(stderr, "camera slots counterexample failed at line %d\n", line);
        abort();
    }
}
#define CHECK(test) require((test), __LINE__)

static constexpr Access front{101, 7, 1, true, true, true};
static constexpr Access rear{102, 8, 2, true, true, true};
static uint8_t privateStorage[4118400];

// Separate from the host suite. Explicit publications, no slot prediction here.
struct Transfer {
    Sample first, last;
    Receipt receipt;

    Transfer(Access owner, uint64_t sequence, uint32_t slot, uint64_t ns) {
        const bool back = owner.camera == 2;
        const Control c{0x4743414d, 1, 3, owner.camera, owner.camera,
                        back ? 2104U : 1632U, back ? 1560U : 1224U,
                        back ? 2630U : 2040U, back ? 2640U : 2048U,
                        back ? 4118400U : 2506752U, back ? 1U : 0U, back ? 1U : 0U,
                        0, sequence, ns, slot, 100, 20, 0, 0, 0, 0, 0};
        first = {owner, ns + 1, c};
        last = {owner, ns + 3, c};
        receipt = {owner.generation, owner.lease, c, {privateStorage, c.frameBytes},
                   true, true, true, true};
    }

    void expect(CameraSlots &gate, Status status, uint64_t missed = 0) const {
        const Result r = gate.check(first, last, receipt.destination, &receipt);
        CHECK(r.status == status && r.missed == missed);
    }
};

static void reuseBeforePublication() {
    CameraSlots gate;
    CHECK(gate.begin(front, 40, 100));
    Transfer pending(front, 41, 0, 110);
    // S0 is public. S1 completes and the producer rearms S0 BEFORE publishing S1.
    // Only track write epochs. No DMA or read from an actual buffer.
    uint64_t writes[2] = {1, 1};
    const auto slot = pending.first.page.frameSlot;
    const auto start = writes[slot];
    const unsigned completed = 1;
    ++writes[1 - completed];
    pending.receipt.heldThroughCopy = writes[slot] == start;
    CHECK(!pending.receipt.heldThroughCopy);
    CHECK(samePublication(pending.first.page, pending.last.page));
    pending.expect(gate, Status::Unconfirmed);
    Transfer(front, 42, 1, 120).expect(gate, Status::Accepted, 1);
    // S0 has returned with a different publication. Its old receipt cannot follow it.
    Transfer reused(front, 43, 0, 130);
    reused.receipt.published = pending.receipt.published;
    reused.expect(gate, Status::Unconfirmed);
    Transfer(front, 43, 0, 130).expect(gate, Status::Accepted);
}

static void arrivalAfterStop() {
    CameraSlots gate;
    CHECK(gate.begin(front, 40, 100));
    const Transfer late(front, 41, 0, 110);
    gate.stop(front.generation);
    late.expect(gate, Status::Closed);
    CHECK(!gate.begin(front, 41, 120));
    Access restart = front;
    ++restart.generation;
    ++restart.lease;
    CHECK(gate.begin(restart, 41, 120));
    late.expect(gate, Status::WrongGeneration);
    gate.stop(front.generation);
    Transfer(restart, 42, 0, 130).expect(gate, Status::Accepted);
}

static void switchDuringCopy() {
    CameraSlots gate;
    CHECK(gate.begin(front, 40, 100));
    const Transfer old(front, 41, 0, 110);
    old.expect(gate, Status::Accepted);
    gate.stop(front.generation);
    CHECK(gate.begin(rear, 41, 120));
    // v1 has installed the new mode but has not published a new sequence yet.
    Transfer(rear, 41, 0, 110).expect(gate, Status::Sequence);
    Transfer(rear, 42, 1, 130).expect(gate, Status::WrongSlot);
    const Transfer current(rear, 42, 0, 130);
    current.expect(gate, Status::Accepted);
    Transfer mixed = old;
    mixed.last = current.last;
    mixed.expect(gate, Status::WrongGeneration);
    Transfer(rear, 43, 1, 140).expect(gate, Status::Closed);
}

static void sequenceRegression() {
    CameraSlots gate;
    CHECK(gate.begin(front, 40, 100));
    Transfer(front, 43, 0, 110).expect(gate, Status::Accepted, 2);
    // Correct slot parity, increasing time and complete receipt cannot rescue rollback.
    Transfer(front, 41, 0, 120).expect(gate, Status::Sequence);
    Transfer(front, 43, 0, 130).expect(gate, Status::Sequence);
    Transfer(front, 45, 0, 140).expect(gate, Status::Accepted, 1);
}

static void permissionRevokedAndRestored() {
    CameraSlots gate;
    CHECK(gate.begin(front, 40, 100));
    Transfer pending(front, 41, 0, 110);
    // Model a revocation that disappears from both endpoint snapshots.
    const bool authorizedDuringCopy = false;
    pending.receipt.interlocked = pending.first.access.authorized &&
                                  authorizedDuringCopy && pending.last.access.authorized;
    CHECK(pending.first.access.authorized && pending.last.access.authorized);
    CHECK(samePublication(pending.first.page, pending.last.page));
    pending.expect(gate, Status::Revoked);
    Transfer(front, 42, 1, 120).expect(gate, Status::Closed);
}

static void lostLeaseWithStableMetadata() {
    for (int replaced = 0; replaced < 2; ++replaced) {
        CameraSlots gate;
        CHECK(gate.begin(front, 40, 100));
        Transfer pending(front, 41, 0, 110);
        if (replaced) ++pending.last.access.lease;
        else pending.last.access.exclusive = false;
        CHECK(samePublication(pending.first.page, pending.last.page));
        CHECK(samePublication(pending.first.page, pending.receipt.published));
        pending.expect(gate, Status::Revoked);
        Transfer(front, 42, 1, 120).expect(gate, Status::Closed);
    }
}

int main() {
    reuseBeforePublication();
    arrivalAfterStop();
    switchDuringCopy();
    sequenceRegression();
    permissionRevokedAndRestored();
    lostLeaseWithStableMetadata();
    puts("camera slots: all 6 independent counterexample groups passed");
}
