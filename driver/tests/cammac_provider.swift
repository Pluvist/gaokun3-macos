// SPDX-License-Identifier: BSD-2-Clause-Patent
// No CMIO service, discovery or preference writes. Only in-process objects.
import Foundation
import CoreAudio
import CoreMedia
import CoreMediaIO
import CoreVideo

private final class ClosedBroker: GKCaptureBroker {
    var attempts = 0
    var available = false
    var invalidBoundary = false
    var unwinds = 0
    func ready(_ side: GKSide) -> Bool { available }
    func allowed(_ client: CMIOExtensionClient, _ side: GKSide) -> Bool { false }
    func begin(_ side: GKSide, id: UUID, clients: [CMIOExtensionClient]) throws -> GKCaptureMode {
        attempts += 1
        if invalidBoundary { return .raw(generation: 0) }
        throw GKCameraError.unavailable
    }
    func end(_ side: GKSide, id: UUID) {
        precondition(invalidBoundary)
        unwinds += 1
    }
    func withPublication(_ side: GKSide, id: UUID, clients: [CMIOExtensionClient],
                         _ body: () -> Void) -> Bool { fatalError("no publication allowed") }
}

@main
struct CheckProvider {
    // Pure callback order and error propagation. No service or devices.
    static func hotplug() throws {
        struct Fault: Error { let side: GKSide }
        enum Event: Equatable { case detach(GKSide), remove(GKSide), attach(GKSide) }
        let both: [GKSide] = [.front, .rear]
        let sets: [[GKSide]] = [[], [.front], [.rear], both]
        for present in sets {
            let lost = both.filter { !present.contains($0) }
            let expected = lost.map(Event.detach) + lost.map(Event.remove) + present.map(Event.attach)
            for failing in sets {
                var queried: [GKSide] = []
                var events: [Event] = []
                var reported: GKSide?
                func attempt(_ side: GKSide, _ event: Event) throws {
                    events.append(event)
                    if failing.contains(side) { throw Fault(side: side) }
                }
                do {
                    try GKVideoProvider.reconcile(ready: { side in
                        queried.append(side)
                        return present.contains(side)
                    }, detach: { events.append(.detach($0)) },
                       remove: { try attempt($0, .remove($0)) },
                       attach: { try attempt($0, .attach($0)) })
                } catch let fault as Fault { reported = fault.side }
                precondition(queried == both && events == expected)
                precondition(reported == (lost + present).first(where: { failing.contains($0) }))
            }
        }
        print("CMIO hotplug: 16 readiness and error combinations passed")
    }

    // A failed removal leaves an existing stream detached. Even if readiness
    // returns before the next refresh it must not reach begin(). The broker
    // always denies capture; count calls to distinguish the two refusal paths.
    static func hotplugRecovery() throws {
        let broker = ClosedBroker()
        let front = try GKVideoStream(side: .front, broker: broker)
        let rear = try GKVideoStream(side: .rear, broker: broker)
        func stream(_ side: GKSide) -> GKVideoStream { side == .front ? front : rear }
        func probe(_ attached: [GKSide]) throws {
            for side in GKSide.allCases {
                let before = broker.attempts
                do { try stream(side).startStream(); fatalError("capture must stay closed") }
                catch GKCameraError.unavailable {}
                precondition(broker.attempts == before + (attached.contains(side) ? 1 : 0))
            }
        }
        broker.available = true
        for lost in GKSide.allCases {
            let returning: GKSide = lost == .front ? .rear : .front
            stream(lost).attach()
            for _ in 0..<2 {
                do {
                    try GKVideoProvider.reconcile(ready: { $0 == returning },
                        detach: { stream($0).detach() },
                        remove: { side in precondition(side == lost); throw GKCameraError.busy },
                        attach: { stream($0).attach() })
                    fatalError("removal failure was swallowed")
                } catch GKCameraError.busy {}
                try probe([returning])
            }
            try GKVideoProvider.reconcile(ready: { _ in true },
                detach: { _ in fatalError("unexpected detach") },
                remove: { _ in fatalError("unexpected remove") },
                attach: { stream($0).attach() })
            try probe([.front, .rear])
            front.detach()
            rear.detach()
            try probe([])
        }
        precondition(broker.attempts == 8 && broker.unwinds == 0)
    }

    static func pixel(_ side: GKSide, _ type: OSType = GKSide.pixel) -> CVPixelBuffer {
        var result: CVPixelBuffer?
        let rc = CVPixelBufferCreate(kCFAllocatorDefault, side.width, side.height, type, nil, &result)
        precondition(rc == kCVReturnSuccess)
        return result!
    }

    static func surface(_ side: GKSide) throws {
        let token = UUID()
        let pool = try GKSurfacePool(side: side, generation: 1, id: token)
        let cam: UInt32 = side == .front ? 1 : 2
        let denied: (GKCameraPlanes) -> GKCameraSample = { _ in fatalError("unexpected render") }
        precondition(pool.make(id: UUID(), generation: 1, now: 200, render: denied) == nil)
        precondition(pool.make(id: token, generation: 2, now: 200, render: denied) == nil)
        let rendered = pool.make(id: token, generation: 1, now: 200) { planes in
            precondition(pool.make(id: token, generation: 1, now: 200, render: denied) == nil)
            return gkTestSensor(planes, cam)
        }
        guard let (image, ns) = rendered else { fatalError("no C++ surface") }
        precondition(ns == 198 && side.accepts(image))
        var clock = GKFrameClock()
        let capture = try clock.start()
        let sample = clock.sample(image, side: side, id: capture, ns: ns, now: 200)
        precondition(sample != nil)
        precondition(CVPixelBufferLockBaseAddress(image, .readOnly) == kCVReturnSuccess)
        for i in 0..<2 {
            let bytes = CVPixelBufferGetBaseAddressOfPlane(image, i)!.assumingMemoryBound(to: UInt8.self)
            let stride = CVPixelBufferGetBytesPerRowOfPlane(image, i)
            let rows = CVPixelBufferGetHeightOfPlane(image, i)
            precondition(bytes[0] > 0)
            if i == 0 {
                precondition((bytes[0] < bytes[(rows-1)*stride+side.width-1]) == (side == .front))
            }
            for row in 0..<rows {
                for col in side.width..<stride { precondition(bytes[row*stride+col] == 0) }
            }
        }
        precondition(CVPixelBufferUnlockBaseAddress(image, .readOnly) == kCVReturnSuccess)

        func fill(_ seq: UInt64, _ stamp: UInt64, _ camera: UInt32) -> CVPixelBuffer? {
            pool.make(id: token, generation: 1, now: 300) { p in
                memset(p.y!, 91, p.yStride * p.height)
                memset(p.uv!, 128, p.uvStride * (p.height/2))
                return GKCameraSample(generation: 1, sequence: seq, uptimeNs: stamp, camera: camera)
            }?.0
        }
        precondition(fill(1, 199, cam) == nil && fill(2, 198, cam) == nil)
        precondition(fill(2, 301, cam) == nil && fill(2, 199, 3 - cam) == nil)
        var kept: [CVPixelBuffer] = [image, fill(2, 199, cam)!, fill(3, 200, cam)!]
        withExtendedLifetime(kept) {
            precondition(pool.make(id: token, generation: 1, now: 300, render: denied) == nil)
        }
        kept.removeLast()
        precondition(fill(4, 201, cam) != nil)
        pool.invalidate()
        precondition(pool.make(id: token, generation: 1, now: 300, render: denied) == nil)
        print("CMIO \(side.model) RAW10 to retained 420f pixel buffer, padding and pressure passed")
    }

    static func main() throws {
        try hotplug()
        try hotplugRecovery()
        let native = GKNativeBroker(engine: gkTestMissingEngine()!, owner: NSObject())
        let offline = GKVideoProvider(broker: native)
        try offline.queue.sync {
            try offline.refresh()
            for side in GKSide.allCases {
                precondition(!native.ready(side))
                let id = UUID()
                do { _ = try native.begin(side, id: id, clients: []); fatalError("empty clients") }
                catch GKCameraError.unavailable {}
                precondition(!native.withPublication(side, id: id, clients: []) {
                    fatalError("unbound publication")
                })
            }
            var calls = 0
            offline.withNativeSink { sink in
                calls += 1
                gkTestNativeEvents(sink)
            }
            precondition(calls == 1 && native.active == nil)
            offline.checkNativeAccess()
            precondition(offline.shutdownNative())
            // A discovery event queued before shutdown must not reopen
            // registration, even when the sensor snapshot is empty.
            do { try offline.refresh(); fatalError("refresh after shutdown") }
            catch GKCameraError.unavailable {}
            offline.checkNativeAccess()
            precondition(offline.shutdownNative() && native.active == nil)
        }
        print("CMIO unbound native broker refused both routes")
        let broker = ClosedBroker()
        let source = GKVideoProvider(broker: broker)
        try source.queue.sync { try source.refresh() } // no enumeration without a ready sensor
        let ids = Set(GKSide.allCases.flatMap { [$0.streamID.uuidString, $0.uid] })
        precondition(ids.count == 4)
        for side in GKSide.allCases {
            try surface(side)
            let other: GKSide = side == .front ? .rear : .front
            let image = pixel(side)
            let video = try GKVideoStream(side: side, broker: broker)
            let format = video.formats[0].formatDescription
            let dims = CMVideoFormatDescriptionGetDimensions(format)
            precondition(Int(dims.width) == side.width && Int(dims.height) == side.height)
            precondition(CMFormatDescriptionGetMediaSubType(format) == GKSide.pixel)
            let props = try video.streamProperties(forProperties: video.availableProperties)
            precondition(props.activeFormatIndex == 0 && props.frameDuration == GKSide.period)
            try video.setStreamProperties(props)
            props.activeFormatIndex = 1
            do { try video.setStreamProperties(props); fatalError("invalid index") }
            catch GKCameraError.format {}
            props.activeFormatIndex = 0
            props.frameDuration = .zero
            do { try video.setStreamProperties(props); fatalError("invalid period") }
            catch GKCameraError.format {}
            broker.available = true
            let attempts = broker.attempts
            do { try video.startStream(); fatalError("unattached") }
            catch GKCameraError.unavailable {}
            precondition(broker.attempts == attempts)
            video.attach()
            for _ in 0..<2 {
                do { try video.startStream(); fatalError("authorization refused") }
                catch GKCameraError.unavailable {}
            }
            precondition(broker.attempts == attempts + 2)
            broker.invalidBoundary = true
            let unwinds = broker.unwinds
            do { try video.startStream(); fatalError("zero generation") }
            catch GKCameraError.unavailable {}
            precondition(broker.unwinds == unwinds + 1)
            broker.invalidBoundary = false
            video.deliverRaw(id: UUID(), generation: 1, now: 200) { _ in fatalError("stale render") }
            video.detach()
            try video.stopStream()
            broker.available = false

            var clock = GKFrameClock()
            let id = try clock.start()
            do { _ = try clock.start(); fatalError("double start") } catch GKCameraError.busy {}
            precondition(!side.accepts(image))
            CVBufferSetAttachment(image, kCVImageBufferYCbCrMatrixKey,
                kCVImageBufferYCbCrMatrix_ITU_R_709_2, .shouldPropagate)
            precondition(!side.accepts(image))
            CVBufferSetAttachment(image, kCVImageBufferYCbCrMatrixKey,
                kCVImageBufferYCbCrMatrix_ITU_R_601_4, .shouldPropagate)
            precondition(!other.accepts(image))
            let limited = pixel(side, kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange)
            CVBufferSetAttachment(limited, kCVImageBufferYCbCrMatrixKey,
                kCVImageBufferYCbCrMatrix_ITU_R_601_4, .shouldPropagate)
            precondition(!side.accepts(limited))
            func frame(_ ns: UInt64, _ token: UUID) -> CMSampleBuffer? {
                clock.sample(image, side: side, id: token, ns: ns, now: UInt64.max)
            }
            precondition(frame(0, id) == nil && frame(UInt64.max, id) == nil)
            precondition(clock.sample(image, side: side, id: id, ns: 11, now: 10) == nil)
            let sample = frame(10, id)!
            precondition(CMSampleBufferGetPresentationTimeStamp(sample) ==
                         CMTime(value: 10, timescale: 1_000_000_000))
            precondition(CMSampleBufferGetDuration(sample) == GKSide.period)
            precondition(frame(10, id) == nil && frame(9, id) == nil)
            clock.stop()
            precondition(frame(11, id) == nil)
            let next = try clock.start()
            precondition(next != id && frame(12, id) == nil && frame(11, next) != nil)
            clock.stop()
            print("CMIO \(side.model) 420f/601 format, deny, detach and stale frames passed")
        }
    }
}
