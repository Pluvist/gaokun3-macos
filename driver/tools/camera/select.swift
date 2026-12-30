// SPDX-License-Identifier: BSD-2-Clause-Patent
// macOS 27. Build with CameraJournal.swift and import CameraSelection.h.
import AVFoundation
import Darwin
import Foundation

private extension AVCaptureDevice {
    var usable: Bool { isConnected && !isSuspended && hasMediaType(.video) && validID(uniqueID) }
    var role: GKCameraRole {
        guard validID(uniqueID), !modelID.utf8.contains(0) else { return GKRejected }
        return gkCameraRole(uniqueID, modelID, UInt32(truncatingIfNeeded: transportType),
                            deviceType == .builtInWideAngleCamera ? 1 : 0,
                            deviceType == .external ? 1 : 0, usable ? 1 : 0)
    }
}

private struct Inventory {
    let devices = AVCaptureDevice.DiscoverySession(
        deviceTypes: [.builtInWideAngleCamera, .external, .continuityCamera, .deskViewCamera],
        mediaType: .video, position: .unspecified).devices

    func lookup(_ id: String?) -> AVCaptureDevice? {
        guard let id, validID(id) else { return nil }
        guard let item = devices.first(where: { same($0.uniqueID, id) }) else { return nil }
        let role = item.role
        let claims = devices.filter { gkClaims(role, id, $0.uniqueID, $0.modelID) != 0 }
        guard gkEligible(role, claims.count, item.usable ? 1 : 0) != 0 else { return nil }
        return item
    }

    func pinned(_ role: GKCameraRole) -> AVCaptureDevice? {
        guard let candidate = devices.first(where: { $0.role == role }),
              let verified = lookup(candidate.uniqueID), verified.role == role else { return nil }
        return verified
    }

    func matches(_ current: AVCaptureDevice?, _ expected: String?) -> Bool {
        guard same(current?.uniqueID, expected) else { return false }
        guard let current else { return true }
        return current.usable && current.role == lookup(expected)?.role
    }

    func label(_ current: AVCaptureDevice?) -> String {
        guard let current else { return "none" }
        guard matches(current, current.uniqueID) else { return "unverified" }
        return current.role == GKFront ? "front" : current.role == GKRear ? "rear" : "other"
    }

    private func endpointLabel(_ role: GKCameraRole) -> String {
        guard let device = pinned(role) else { return "absent or unverified" }
        return String(cString: gkEndpointLabel(role, UInt32(truncatingIfNeeded: device.transportType)))
    }

    func audit() {
        print("video endpoints:", devices.count)
        print("front:", endpointLabel(GKFront))
        print("rear:", endpointLabel(GKRear))
        print("Discovery only. Sensor identity and frame delivery have not been tested.")
        // The system recommendation is dynamic. Never save it as a user choice.
        print("system recommendation:", label(AVCaptureDevice.systemPreferredCamera))
        print("user preference:", label(AVCaptureDevice.userPreferredCamera))
    }
}

private func change(restore: Bool) throws {
    guard geteuid() != 0, geteuid() == getuid() else { throw Refusal("run as the logged-in user") }
    let journal = try Journal.forUser()
    let saved = try journal.load()
    let inventory = Inventory()
    let front = inventory.pinned(GKFront)
    let current = AVCaptureDevice.userPreferredCamera
    let before = current?.uniqueID
    if let saved, !same(before, saved.applied) {
        try journal.beginRestore() // invalidate a stale receipt without touching the preference
        throw Refusal("user preference changed, old record quarantined")
    }
    let original = restore ? saved?.original : before
    let previous = inventory.lookup(original)
    let currentOK = inventory.matches(current, before)
    let frontOK = front != nil && (saved == nil || same(front?.uniqueID, saved?.applied))
    let choice = gkChoose(restore ? 1 : 0, saved == nil ? 0 : 1, frontOK && currentOK ? 1 : 0,
                          same(before, front?.uniqueID) ? 1 : 0, original == nil || previous != nil ? 1 : 0)
    if choice == GKUnchanged { print("front already preferred"); return }
    guard let front, choice == GKPrefer || choice == GKRestore else {
        throw Refusal("unverified device, missing original, stale preference or conflicting state")
    }
    if choice == GKPrefer {
        try journal.beginPrefer(Record(applied: front.uniqueID, original: before))
    } else {
        try journal.beginRestore()
    }
    // Re-discover after durable save. AVFoundation has no atomic preference CAS.
    let fresh = Inventory()
    let target = choice == GKPrefer ? fresh.pinned(GKFront) : fresh.lookup(original)
    let expected = choice == GKPrefer ? front.uniqueID : original
    let verified = same(fresh.pinned(GKFront)?.uniqueID, front.uniqueID)
    let unchanged = fresh.matches(AVCaptureDevice.userPreferredCamera, before)
    guard gkReady(choice, verified ? 1 : 0, unchanged ? 1 : 0, original == nil ? 1 : 0,
                  target == nil ? 1 : 0, same(target?.uniqueID, expected) ? 1 : 0) != 0 else {
        try journal.finish(choice == GKPrefer ? GKDiscard : unchanged ? GKRetry : GKHold)
        throw Refusal("device or preference changed before write")
    }
    AVCaptureDevice.userPreferredCamera = target
    let after = Inventory()
    let observed = AVCaptureDevice.userPreferredCamera
    let atTarget = after.matches(observed, expected)
    let atBefore = after.matches(observed, before)
    let step = gkAfterWrite(choice, atTarget ? 1 : 0, atBefore ? 1 : 0)
    try journal.finish(step)
    guard atTarget && step != GKHold else {
        throw Refusal(step == GKHold ? "conflicting readback, record quarantined" : "preference unchanged")
    }
    print(choice == GKPrefer ? "front preference verified" : "original preference restored")
}

@main
enum CameraSelect {
    static func main() {
        do {
            switch Array(CommandLine.arguments.dropFirst()) {
            case [], ["--audit"]: Inventory().audit()
            case ["--prefer-front"]: try change(restore: false)
            case ["--restore"]: try change(restore: true)
            default: throw Refusal("usage: camera-select [--audit | --prefer-front | --restore]")
            }
        } catch {
            let reason = (error as? Refusal)?.reason ?? "state I/O or decoding failed"
            FileHandle.standardError.write(Data(("camera-select: " + reason + "\n").utf8))
            exit(EXIT_FAILURE)
        }
    }
}
