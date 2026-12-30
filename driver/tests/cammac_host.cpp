// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../tools/camera/CameraSelection.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

static unsigned checks;
static void check(bool value, int line) {
    ++checks;
    if (!value) {
        std::fprintf(stderr, "camera selector check failed at line %d\n", line);
        std::exit(1);
    }
}
#define CHECK(x) check((x), __LINE__)

static bool exact(const char *value, const char *expected) {
    return value && std::strcmp(value, expected) == 0;
}

static void identity() {
    constexpr char front[] = "3ABE9343-10D0-4B39-B7FF-9619B2C71100";
    constexpr char rear[] = "3ABE9343-10D0-4B39-B7FF-9619B2C71101";
    constexpr char alias[] = "3ABE9343-10D0-4B39-B7FF-9619B2C71100-extra";
    const char *ids[] = {front, rear, "other", alias, "", nullptr};
    const char *models[] = {"GK3Front", "GK3Rear", "GK3Front ", "", nullptr};
    const uint32_t transports[] = {0x626c746e, 0x76697274, 0x75736220, 0, UINT32_MAX};
    for (auto id : ids) for (auto model : models) for (auto bus : transports) {
        for (unsigned flags = 0; flags < 8; ++flags) {
            const auto role = gkCameraRole(id, model, bus, flags & 1, flags & 2, flags & 4);
            const bool frontOK = exact(id, front) && exact(model, "GK3Front") &&
                                 ((bus == transports[0] && flags == 5) ||
                                  (bus == transports[1] && flags == 6));
            const bool rearOK = exact(id, rear) && exact(model, "GK3Rear") && bus == transports[1] && flags == 6;
            const bool reserved = exact(id, front) || exact(id, rear) ||
                                  exact(model, "GK3Front") || exact(model, "GK3Rear");
            CHECK(role == (frontOK ? GKFront : rearOK ? GKRear : reserved ? GKRejected : GKUnrelated));
            const auto expected = frontOK ? (flags == 5 ? "GK3Front (built-in transport)" :
                                                           "GK3Front (external, virtual)") :
                                  rearOK ? "GK3Rear (external, virtual)" : "absent or unverified";
            CHECK(exact(gkEndpointLabel(role, bus), expected));
        }
    }
    CHECK(exact(gkEndpointLabel(GKRear, 0x626c746e), "absent or unverified"));
    CHECK(exact(gkEndpointLabel(GKFront, 0x75736220), "absent or unverified"));
    CHECK(exact(gkEndpointLabel(GKRear, UINT32_MAX), "absent or unverified"));
    CHECK(gkSameID(nullptr, nullptr));
    CHECK(!gkSameID(nullptr, ""));
    CHECK(!gkSameID("", nullptr));
    CHECK(!gkSameID(front, rear));
    CHECK(!gkSameID(front, alias));
    CHECK(!gkSameID("old-A", "old-a"));
    CHECK(!gkSameID("caf\xc3\xa9", "cafe\xcc\x81"));
    char longID[4097] = {};
    for (size_t i = 0; i < 4096; ++i) longID[i] = 'x';
    CHECK(gkSameID(longID, longID));
    CHECK(!gkSameID(longID, longID + 1));
    CHECK(gkValidID(longID, 4096));
    CHECK(!gkValidID(longID, 4097));
    CHECK(!gkValidID("a", SIZE_MAX));
    CHECK(!gkValidID(nullptr, 1));
    CHECK(!gkValidID("", 0));
    CHECK(!gkValidID("a\0b", 3));
    const GKCameraRole roles[] = {GKFront, GKRear, GKRejected, GKUnrelated};
    const size_t counts[] = {0, 1, 2, SIZE_MAX};
    for (auto role : roles) for (auto count : counts) {
        CHECK(!gkEligible(role, count, 0));
        CHECK(bool(gkEligible(role, count, 1)) == (count == 1 && role != GKRejected));
    }
}

static void duplicates() {
    struct Endpoint { const char *uid; const char *model; };
    constexpr char lower[] = "3abe9343-10d0-4b39-b7ff-9619b2c71100";
    constexpr char copy[] = GK3_FRONT_UID;
    const Endpoint front{GK3_FRONT_UID, "GK3Front"}, rear{GK3_REAR_UID, "GK3Rear"};
    auto allowed = [](GKCameraRole role, Endpoint pinned, Endpoint extra) {
        const int a = gkClaims(role, pinned.uid, pinned.uid, pinned.model);
        const int b = gkClaims(role, pinned.uid, extra.uid, extra.model);
        return gkEligible(role, a + b, 1);
    };
    CHECK(allowed(GKFront, front, rear));
    CHECK(allowed(GKRear, rear, front));
    CHECK(allowed(GKFront, front, {"other", "Other"}));
    CHECK(!allowed(GKFront, front, front));
    CHECK(!allowed(GKRear, rear, rear));
    CHECK(!allowed(GKFront, front, {copy, "invalid"}));
    CHECK(!allowed(GKFront, front, {"other", "GK3Front"}));
    CHECK(!allowed(GKFront, front, {lower, "invalid"}));
    CHECK(!allowed(GKRear, rear, {copy, "GK3Rear"}));
    CHECK(!allowed(GKRear, rear, {GK3_REAR_UID, nullptr}));
    CHECK(!allowed(GKUnrelated, {"other", "A"}, {"other", "B"}));
    CHECK(gkCameraRole(lower, "GK3Front", 0x626c746e, 1, 0, 1) == GKRejected);
    CHECK(gkCameraRole(lower, "Other", 0x626c746e, 1, 0, 1) == GKRejected);
    CHECK(!gkClaimsUUID("", GK3_FRONT_UID));
    CHECK(!gkClaimsUUID("3ABE", GK3_FRONT_UID));
    CHECK(!gkClaimsUUID(GK3_FRONT_UID "0", GK3_FRONT_UID));
}

static void preference() {
    // Enumerate the entire decision table, including every refusal condition.
    unsigned prefers = 0, restores = 0, unchanged = 0;
    for (int bits = 0; bits < 32; ++bits) {
        const bool restore = bits & 1, saved = bits & 2, front = bits & 4;
        const bool currentFront = bits & 8, originalOK = bits & 16;
        switch (gkChoose(restore, saved, front, currentFront, originalOK)) {
        case GKPrefer:
            CHECK(!saved && !restore && front && !currentFront && originalOK);
            ++prefers;
            break;
        case GKRestore:
            CHECK(saved && restore && front && currentFront && originalOK);
            ++restores;
            break;
        case GKUnchanged:
            CHECK(!restore && front && currentFront);
            ++unchanged;
            break;
        case GKRefuse: break;
        }
    }
    CHECK(prefers == 1 && restores == 1 && unchanged == 4);
    const GKCameraChoice choices[] = {GKRefuse, GKUnchanged, GKPrefer, GKRestore};
    for (auto choice : choices) for (int bits = 0; bits < 32; ++bits) {
        const bool front = bits & 1, stable = bits & 2, originalNil = bits & 4;
        const bool targetNil = bits & 8, matched = bits & 16;
        bool allowed = false;
        if (front && stable && matched) {
            if (choice == GKRestore) allowed = originalNil == targetNil;
            if (choice == GKPrefer) allowed = !targetNil;
        }
        CHECK(bool(gkReady(choice, front, stable, originalNil, targetNil, matched)) == allowed);
    }
    CHECK(gkReady(GKRestore, 1, 1, 1, 1, 1));       // clear original null
    CHECK(!gkReady(GKRestore, 1, 1, 0, 1, 1));      // rear unplugged
    CHECK(!gkReady(GKRestore, 1, 0, 0, 0, 1));      // user changed preference
    CHECK(!gkReady(GKPrefer, 1, 1, 0, 0, 0));       // target changed
    // Indexed by choice then (atTarget, atBefore). An ignored setter cannot
    // authorize restoring over a later user selection of the front camera.
    const GKJournalStep expected[][4] = {
        {GKHold, GKHold, GKHold, GKHold},
        {GKHold, GKHold, GKHold, GKHold},
        {GKHold, GKDiscard, GKPublish, GKHold},
        {GKHold, GKRetry, GKDiscard, GKHold},
    };
    for (auto choice : choices) for (int flags = 0; flags < 4; ++flags)
        CHECK(gkAfterWrite(choice, flags >> 1, flags & 1) == expected[choice][flags]);
    CHECK(gkChoose(1, 0, 1, 1, 1) == GKRefuse);
    CHECK(gkChoose(1, 1, 1, 0, 1) == GKRefuse);
    CHECK(gkChoose(1, 1, 1, 1, 0) == GKRefuse);
    CHECK(gkChoose(0, 1, 1, 0, 1) == GKRefuse);
}

// Exercise the initial choice and the second inventory immediately before
// a write. No AVFoundation objects, preference writes or camera activation.
static void hotplug() {
    enum State { Absent, Suspended, Unique, Conflicting };
    auto pinned = [](bool front, State state) {
        if (state == Absent) return false;
        const char *uid = front ? GK3_FRONT_UID : GK3_REAR_UID;
        const char *model = front ? "GK3Front" : "GK3Rear";
        const bool usable = state != Suspended;
        const auto role = gkCameraRole(uid, model, GK3_TRANSPORT_VIRTUAL, 0, 1, usable);
        size_t claims = gkClaims(role, uid, uid, model);
        if (state == Conflicting) claims += gkClaims(role, uid, "other", model);
        return role == (front ? GKFront : GKRear) && gkEligible(role, claims, usable);
    };
    const State states[] = {Absent, Suspended, Unique, Conflicting};
    for (auto f : states) for (auto r : states) {
        const bool front = pinned(true, f), rear = pinned(false, r);
        const auto fromNone = gkChoose(0, 0, front, 0, 1);
        const auto fromRear = gkChoose(0, 0, front && rear, 0, rear);
        const auto restoreRear = gkChoose(1, 1, front, 1, rear);
        for (auto nextF : states) for (auto nextR : states) {
            const bool freshF = pinned(true, nextF), freshR = pinned(false, nextR);
            const bool frontStable = f == Unique && nextF == Unique;
            const bool bothStable = frontStable && r == Unique && nextR == Unique;
            CHECK(bool(gkReady(fromNone, freshF, 1, 1, !freshF, freshF)) == frontStable);
            CHECK(bool(gkReady(fromRear, freshF, freshR, 0, !freshF, freshF)) == bothStable);
            CHECK(bool(gkReady(restoreRear, freshF, freshF, 0, !freshR, freshR)) == bothStable);
        }
    }
}

int main() {
    identity();
    duplicates();
    preference();
    hotplug();
    std::printf("CAMMAC: %u checks passed\n", checks);
}
