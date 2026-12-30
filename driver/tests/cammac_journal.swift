// SPDX-License-Identifier: BSD-2-Clause-Patent
// Darwin metadata and filesystem checks. No AVFoundation or device access.
import Foundation

@main
enum JournalTests {
    static func mustFail(_ operation: () throws -> Void) {
        do { try operation() } catch { return }
        fatalError("unexpectedly accepted invalid journal state")
    }

    static func main() throws {
        precondition(String(cString: gkEndpointLabel(GKFront, 0x626c746e)) == "GK3Front (built-in transport)")
        precondition(String(cString: gkEndpointLabel(GKFront, 0x76697274)) == "GK3Front (external, virtual)")
        precondition(String(cString: gkEndpointLabel(GKRear, 0x76697274)) == "GK3Rear (external, virtual)")
        precondition(String(cString: gkEndpointLabel(GKRear, 0x626c746e)) == "absent or unverified")
        let fm = FileManager.default
        let root = URL(fileURLWithPath: fm.currentDirectoryPath)
            .appendingPathComponent("build/journal-" + UUID().uuidString, isDirectory: true)
        let journal = try Journal(directory: root)
        defer { try? fm.removeItem(at: root) }
        mustFail { _ = try Journal(directory: root) }
        let pending = root.appendingPathComponent("front-v2.pending")
        let active = root.appendingPathComponent("front-v2.json")
        let front = GK3_FRONT_UID
        let originals: [String?] = [nil, GK3_REAR_UID, "Cafe\u{301}/\u{1f4f7}", String(repeating: "x", count: 4096)]
        for original in originals {
            try journal.beginPrefer(Record(applied: front, original: original))
            mustFail { _ = try journal.load() }
            mustFail { try journal.beginPrefer(Record(applied: front, original: nil)) }
            if original == nil {
                let data = try Data(contentsOf: pending)
                precondition(String(decoding: data, as: UTF8.self).hasSuffix(",null]"))
            }
            try journal.finish(GKPublish)
            let restored = try journal.load()
            precondition(restored != nil && same(restored?.original, original))
            try journal.beginRestore()
            try journal.finish(GKRetry)
            let retry = try journal.load()
            precondition(retry != nil && same(retry?.original, original))
            try journal.beginRestore()
            try journal.finish(GKDiscard)
            let empty = try journal.load()
            precondition(empty == nil)
        }
        try journal.beginPrefer(Record(applied: front, original: "old"))
        try journal.finish(gkAfterWrite(GKPrefer, 0, 1))
        let failed = try journal.load()
        precondition(failed == nil)
        try journal.beginPrefer(Record(applied: front, original: "old"))
        try journal.finish(gkAfterWrite(GKPrefer, 0, 0))
        mustFail { _ = try journal.load() }
        try fm.removeItem(at: pending)
        for ids: [String?] in [[front], [front, ""], [front, front], ["wrong", nil],
                               [front, "a\0b"], [front, nil, nil], [front, String(repeating: "y", count: 4097)]] {
            let bytes = try JSONEncoder().encode(ids)
            try bytes.write(to: active)
            try fm.setAttributes([.posixPermissions: 0o600], ofItemAtPath: active.path)
            mustFail { _ = try journal.load() }
            try fm.removeItem(at: active)
        }
        try Data().write(to: root.appendingPathComponent("front-v1.json"))
        mustFail { _ = try journal.load() }
        print("CAMMAC Darwin journal tests passed")
    }
}
