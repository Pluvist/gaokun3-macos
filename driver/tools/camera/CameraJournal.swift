// SPDX-License-Identifier: BSD-2-Clause-Patent
import Darwin
import Foundation

struct Refusal: Error {
    let reason: String
    init(_ reason: String) { self.reason = reason }
}

func validID(_ value: String) -> Bool {
    gkValidID(value, value.utf8.count) != 0
}

func same(_ a: String?, _ b: String?) -> Bool {
    guard let a, let b else { return a == nil && b == nil }
    return validID(a) && validID(b) && gkSameID(a, b) != 0
}

// A fixed two-element JSON array [appliedUID, originalUID|null] makes a
// missing field distinguishable from an explicitly empty preference.
struct Record {
    let applied: String
    let original: String?
}

final class Journal {
    private let active: URL
    private let pending: URL
    private let legacy: URL
    private let lock: Int32

    static func forUser() throws -> Journal {
        let fm = FileManager.default
        let root = try fm.url(for: .applicationSupportDirectory, in: .userDomainMask,
                              appropriateFor: nil, create: true)
        let dir = root.appendingPathComponent("Gaokun3CameraSelector", isDirectory: true)
        return try Journal(directory: dir)
    }

    init(directory dir: URL) throws {
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true,
                               attributes: [.posixPermissions: 0o700])
        var info = stat()
        guard lstat(dir.path, &info) == 0, info.st_uid == geteuid(),
              info.st_mode & mode_t(S_IFMT | 0o077) == mode_t(S_IFDIR)
        else { throw Refusal("unsafe state directory") }
        active = dir.appendingPathComponent("front-v2.json")
        pending = dir.appendingPathComponent("front-v2.pending")
        legacy = dir.appendingPathComponent("front-v1.json")
        lock = open(dir.appendingPathComponent("lock").path,
                    O_RDWR | O_CREAT | O_EXLOCK | O_NONBLOCK | O_NOFOLLOW | O_CLOEXEC, mode_t(0o600))
        guard lock >= 0 else { throw Refusal("state is busy or unavailable") }
    }

    deinit { _ = close(lock) }

    func load() throws -> Record? {
        for path in [pending, legacy] {
            var stale = stat()
            guard lstat(path.path, &stale) != 0, errno == ENOENT else {
                throw Refusal("unconfirmed or legacy preference state, inspect before continuing")
            }
        }
        var info = stat()
        if lstat(active.path, &info) != 0 {
            if errno == ENOENT { return nil }
            throw Refusal("cannot inspect state")
        }
        guard info.st_uid == geteuid(), info.st_mode & mode_t(S_IFMT | 0o077) == mode_t(S_IFREG),
              info.st_nlink == 1, (1...32768).contains(info.st_size) else { throw Refusal("unsafe state") }
        let ids = try JSONDecoder().decode([String?].self, from: Data(contentsOf: active))
        guard ids.count == 2, let applied = ids[0], same(applied, GK3_FRONT_UID),
              !same(applied, ids[1]),
              ids[1].map(validID) ?? true else { throw Refusal("invalid state") }
        return Record(applied: applied, original: ids[1])
    }

    // Every attempted change starts with a non-restorable pending file.
    func beginRestore() throws {
        try FileManager.default.moveItem(at: active, to: pending)
    }

    func beginPrefer(_ record: Record) throws {
        let bytes = try JSONEncoder().encode([record.applied, record.original])
        let fd = open(pending.path, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, mode_t(0o600))
        guard fd >= 0 else { throw Refusal("cannot reserve state") }
        let handle = FileHandle(fileDescriptor: fd, closeOnDealloc: true)
        do {
            try handle.write(contentsOf: bytes)
            try handle.synchronize()
            try handle.close()
        } catch {
            try finish(GKDiscard)
            throw error
        }
    }

    func finish(_ step: GKJournalStep) throws {
        if step == GKPublish || step == GKRetry {
            try FileManager.default.moveItem(at: pending, to: active)
        } else if step == GKDiscard {
            try FileManager.default.removeItem(at: pending)
        }
        // GKHold: preserve evidence, never authorize a later restore.
    }
}
