// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef GK3_CAMERA_SELECTION_H
#define GK3_CAMERA_SELECTION_H

#include <stddef.h>
#include <stdint.h>

// CMIO publication contract. Android's Provider.cpp assigns its own numeric
// indices. Neither those indices nor the sensor variants in gaokun-android's
// docs/dev/camera.md identify an AVCaptureDevice.
#define GK3_FRONT_UID "3ABE9343-10D0-4B39-B7FF-9619B2C71100"
#define GK3_REAR_UID  "3ABE9343-10D0-4B39-B7FF-9619B2C71101"
#define GK3_TRANSPORT_BUILTIN 0x626c746eU
#define GK3_TRANSPORT_VIRTUAL 0x76697274U

typedef enum GKCameraRole {
    GKUnrelated, GKRejected, GKFront, GKRear
} GKCameraRole;

typedef enum GKCameraChoice {
    GKRefuse, GKUnchanged, GKPrefer, GKRestore
} GKCameraChoice;

typedef enum GKJournalStep {
    GKHold, GKPublish, GKDiscard, GKRetry
} GKJournalStep;

static inline int gkValidID(const char *value, size_t length) {
    if (!value || length == 0 || length > 4096) return 0;
    for (size_t i = 0; i < length; ++i)
        if (!value[i]) return 0;
    return 1;
}

// Compare opaque UTF-8 identifiers byte for byte, including the distinction
// between no preference and an empty or otherwise invalid identifier.
static inline int gkSameID(const char *a, const char *b) {
    if (!a || !b) return a == b;
    while (*a && *a == *b) { ++a; ++b; }
    return *a == *b;
}

// Casing aliases can invalidate a pin, never establish one.
static inline int gkClaimsUUID(const char *value, const char *canonical) {
    if (!value || !canonical) return 0;
    while (*canonical) {
        char c = *value++;
        if (c >= 'a' && c <= 'f') c -= 'a' - 'A';
        if (c != *canonical++) return 0;
    }
    return *value == 0;
}

// Count every claim, including conflicting, suspended or unusable devices.
static inline int gkClaims(GKCameraRole role, const char *target,
                           const char *uid, const char *model) {
    if (gkSameID(uid, target)) return 1;
    if (role == GKFront)
        return gkClaimsUUID(uid, GK3_FRONT_UID) || gkSameID(model, "GK3Front");
    if (role == GKRear)
        return gkClaimsUUID(uid, GK3_REAR_UID) || gkSameID(model, "GK3Rear");
    return 0;
}

static inline GKCameraRole gkCameraRole(const char *uid, const char *model,
                                        uint32_t transport, int wide, int external,
                                        int usable) {
    const int front = gkSameID(uid, GK3_FRONT_UID);
    const int rear = gkSameID(uid, GK3_REAR_UID);
    const int frontModel = gkSameID(model, "GK3Front");
    const int rearModel = gkSameID(model, "GK3Rear");
    if (!(gkClaims(GKFront, GK3_FRONT_UID, uid, model) ||
          gkClaims(GKRear, GK3_REAR_UID, uid, model))) return GKUnrelated;
    // IOAudioTypes.h transport FourCCs: built-in ('bltn'), virtual ('virt').
    // An external CMIO endpoint need not impersonate physical USB hardware.
    const int native = wide && !external && transport == GK3_TRANSPORT_BUILTIN;
    const int extension = external && !wide && transport == GK3_TRANSPORT_VIRTUAL;
    if (usable && front && frontModel && (native || extension))
        return GKFront;
    if (usable && rear && rearModel && extension)
        return GKRear;
    return GKRejected;
}

// Describe a uniquely pinned endpoint. A role alone cannot establish
// transport, and a transport label cannot establish frame delivery.
static inline const char *gkEndpointLabel(GKCameraRole role, uint32_t transport) {
    if (role == GKFront && transport == GK3_TRANSPORT_BUILTIN)
        return "GK3Front (built-in transport)";
    if (role == GKFront && transport == GK3_TRANSPORT_VIRTUAL)
        return "GK3Front (external, virtual)";
    if (role == GKRear && transport == GK3_TRANSPORT_VIRTUAL)
        return "GK3Rear (external, virtual)";
    return "absent or unverified";
}

// A rear device is eligible only for explicit, exact restoration.
static inline int gkEligible(GKCameraRole role, size_t count, int usable) {
    return usable && count == 1 && (role == GKFront || role == GKRear || role == GKUnrelated);
}

static inline GKCameraChoice gkChoose(int restore, int hasRecord, int frontOK,
                                      int currentIsFront, int originalOK) {
    if (!frontOK) return GKRefuse;
    if (restore)
        return hasRecord && currentIsFront && originalOK ? GKRestore : GKRefuse;
    if (currentIsFront) return GKUnchanged;
    return !hasRecord && originalOK ? GKPrefer : GKRefuse;
}

// An unresolved target must never turn a request to restore a device into
// a request to clear the preference. Re-check both sides before the setter.
static inline int gkReady(GKCameraChoice choice, int frontOK, int currentUnchanged,
                          int originalIsNull, int targetIsNull, int targetMatches) {
    if (!frontOK || !currentUnchanged || !targetMatches) return 0;
    if (choice == GKPrefer) return !targetIsNull;
    return choice == GKRestore && originalIsNull == targetIsNull;
}

// A failed write must not create a restore right. Never write a second
// preference to "undo" a readback that may reflect another user's choice.
static inline GKJournalStep gkAfterWrite(GKCameraChoice choice, int atTarget, int atBefore) {
    if (!!atTarget == !!atBefore) return GKHold;
    if (choice == GKPrefer) return atTarget ? GKPublish : GKDiscard;
    if (choice == GKRestore) return atTarget ? GKDiscard : GKRetry;
    return GKHold;
}

#endif
