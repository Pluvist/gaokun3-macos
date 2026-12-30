// SPDX-License-Identifier: BSD-2-Clause-Patent
import Foundation
import CoreMediaIO

extension GKSide {
    var nativeCamera: UInt32 { self == .front ? 1 : 2 }
}

extension GKVideoProvider {
    // On the provider queue let the native producer submit a held copy or
    // a loss event. No escaping raw context or asynchronous frame pointers.
    func withNativeSink(_ use: (GKNativeSink) -> Void) {
        dispatchPrecondition(condition: .onQueue(queue))
        guard broker is GKNativeBroker else { return }
        let sink = GKNativeSink(context: Unmanaged.passUnretained(self).toOpaque(),
            receive: { context, frame, now in
                guard let context, let frame else { return }
                let provider = Unmanaged<GKVideoProvider>.fromOpaque(context).takeUnretainedValue()
                (provider.broker as? GKNativeBroker)?.receive(frame, now: now, provider: provider)
            }, revoke: { context, generation in
                guard let context else { return }
                let provider = Unmanaged<GKVideoProvider>.fromOpaque(context).takeUnretainedValue()
                provider.revokeNative(generation: generation)
            })
        withExtendedLifetime(self) { use(sink) }
    }
}

// One signed host binding for both sides. The owner keeps the native engine,
// callbacks and backend alive. It must drain before destroying the engine.
final class GKNativeBroker: GKCaptureBroker {
    let queue = DispatchQueue(label: "gaokun.camera.native")
    private let owner: AnyObject
    private let engine: OpaquePointer
    private(set) var active: (side: GKSide, id: UUID, generation: UInt64)?

    init(engine: OpaquePointer, owner: AnyObject) {
        self.engine = engine
        self.owner = owner
    }

    private func clientRef(_ client: CMIOExtensionClient) -> UInt {
        UInt(bitPattern: Unmanaged.passUnretained(client).toOpaque())
    }

    func ready(_ side: GKSide) -> Bool {
        dispatchPrecondition(condition: .onQueue(queue))
        return gkNativeReady(engine, side.nativeCamera)
    }

    func allowed(_ client: CMIOExtensionClient, _ side: GKSide) -> Bool {
        dispatchPrecondition(condition: .onQueue(queue))
        return withExtendedLifetime(client) {
            gkNativeAllowed(engine, side.nativeCamera, clientRef(client))
        }
    }

    func begin(_ side: GKSide, id: UUID, clients: [CMIOExtensionClient]) throws -> GKCaptureMode {
        dispatchPrecondition(condition: .onQueue(queue))
        guard active == nil else { throw GKCameraError.busy }
        guard !clients.isEmpty else { throw GKCameraError.unavailable }
        let generation = withExtendedLifetime(clients) {
            clients.map(clientRef).withUnsafeBufferPointer {
                gkNativeBegin(engine, side.nativeCamera, $0.baseAddress, $0.count)
            }
        }
        guard generation != 0 else { throw GKCameraError.unavailable }
        active = (side, id, generation)
        return .raw(generation: generation)
    }

    func end(_ side: GKSide, id: UUID) {
        dispatchPrecondition(condition: .onQueue(queue))
        guard let route = active, route.side == side, route.id == id else { return }
        active = nil
        gkNativeStop(engine, side.nativeCamera, route.generation)
    }

    func withPublication(_ side: GKSide, id: UUID, clients: [CMIOExtensionClient],
                         _ body: () -> Void) -> Bool {
        dispatchPrecondition(condition: .onQueue(queue))
        guard let route = active, route.side == side, route.id == id else { return false }
        return withExtendedLifetime(clients) {
            clients.map(clientRef).withUnsafeBufferPointer { refs in
                guard gkNativeHold(engine, side.nativeCamera, route.generation,
                                   refs.baseAddress, refs.count) else { return false }
                defer { gkNativeRelease(engine) }
                body()
                return true
            }
        }
    }

    func drain() -> Bool {
        dispatchPrecondition(condition: .onQueue(queue))
        return gkNativeDrain(engine)
    }

    // Called synchronously with a borrowed GKNativeFrame on the producer's
    // work loop. Never replace an old completion's generation with a new one.
    func receive(_ frame: OpaquePointer, now: UInt64, provider: GKVideoProvider) {
        dispatchPrecondition(condition: .onQueue(queue))
        let generation = gkNativeGeneration(frame)
        guard provider.broker === self, let route = active,
              generation == route.generation else { return }
        provider.deliverRaw(side: route.side, id: route.id, generation: generation, now: now) {
            gkNativeRender(self.engine, route.side.nativeCamera, generation, frame, $0)
        }
        // A rejected handoff may have torn down the pipeline without a sample.
        provider.checkNativeAccess()
    }
}
