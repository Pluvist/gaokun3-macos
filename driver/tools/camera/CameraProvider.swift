// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host-independent CMIO sources. The signed service must supply a real broker.
// No service registration, camera activation or synthetic frame generator here.
import Foundation
import CoreAudio
import CoreMedia
import CoreMediaIO
import CoreVideo

enum GKCameraError: Error { case unavailable, format, readOnly, busy }

enum GKSide: CaseIterable {
    case front, rear
    var uid: String { self == .front ? GK3_FRONT_UID : GK3_REAR_UID }
    var model: String { self == .front ? "GK3Front" : "GK3Rear" }
    var name: String { self == .front ? "Gaokun Front" : "Gaokun Rear (External)" }
    var width: Int { self == .front ? 1632 : 2104 }
    var height: Int { self == .front ? 1224 : 1560 }
    var streamID: UUID {
        // Separate stream and device identities, stable across unplug and reboot.
        UUID(uuidString: String(uid.dropLast(2)) + (self == .front ? "10" : "11"))!
    }
    static let pixel = kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
    static let period = CMTime(value: 1, timescale: 30)

    func description() throws -> CMVideoFormatDescription {
        var result: CMVideoFormatDescription?
        let meta = [kCMFormatDescriptionExtension_YCbCrMatrix as String:
                    kCVImageBufferYCbCrMatrix_ITU_R_601_4] as CFDictionary
        guard CMVideoFormatDescriptionCreate(allocator: kCFAllocatorDefault, codecType: Self.pixel,
               width: Int32(width), height: Int32(height), extensions: meta,
               formatDescriptionOut: &result) == noErr, let result else { throw GKCameraError.format }
        return result
    }

    // Only the owned, already oriented NV12 full-range BT.601 output of the ISP.
    // Reject absent or conflicting matrix metadata instead of silently re-tagging.
    func accepts(_ image: CVPixelBuffer) -> Bool {
        guard CVPixelBufferGetPixelFormatType(image) == Self.pixel,
              CVPixelBufferGetWidth(image) == width, CVPixelBufferGetHeight(image) == height,
              CVPixelBufferGetPlaneCount(image) == 2,
              let matrix = CVBufferCopyAttachment(image, kCVImageBufferYCbCrMatrixKey, nil),
              CFEqual(matrix, kCVImageBufferYCbCrMatrix_ITU_R_601_4) else { return false }
        for i in 0..<2 {
            if CVPixelBufferGetWidthOfPlane(image, i) != width >> i ||
               CVPixelBufferGetHeightOfPlane(image, i) != height >> i ||
               CVPixelBufferGetBytesPerRowOfPlane(image, i) < width { return false }
        }
        return true
    }
}

struct GKFrameClock {
    private(set) var generation: UUID?
    private var last: UInt64 = 0

    mutating func start() throws -> UUID {
        guard generation == nil else { throw GKCameraError.busy }
        let next = UUID()
        generation = next
        last = 0
        return next
    }
    mutating func stop() { generation = nil }

    // Commit the timestamp only if the sample was constructed. A late callback
    // from a previous capture cannot reserve a timestamp in the new capture.
    mutating func sample(_ image: CVPixelBuffer, side: GKSide, id: UUID,
                         ns: UInt64, now: UInt64) -> CMSampleBuffer? {
        guard generation == id, ns > last, ns <= now, ns <= UInt64(Int64.max),
              side.accepts(image) else { return nil }
        var description: CMVideoFormatDescription?
        guard CMVideoFormatDescriptionCreateForImageBuffer(allocator: kCFAllocatorDefault,
            imageBuffer: image, formatDescriptionOut: &description) == noErr,
            let description else { return nil }
        var timing = CMSampleTimingInfo(duration: GKSide.period,
            presentationTimeStamp: CMTime(value: Int64(ns), timescale: 1_000_000_000),
            decodeTimeStamp: .invalid)
        var sample: CMSampleBuffer?
        guard CMSampleBufferCreateReadyWithImageBuffer(allocator: kCFAllocatorDefault,
            imageBuffer: image, formatDescription: description, sampleTiming: &timing,
            sampleBufferOut: &sample) == noErr, let sample else { return nil }
        last = ns
        return sample
    }
}

// Driver events, discovery changes and CMIO callbacks share the provider's
// serial queue. begin must atomically acquire the exclusive route, recheck the
// authorized client set and indicator, and unwind on failure. No synchronous
// callbacks from begin/end. The broker owns the frame until the last CV retain
// is released. It must not expose a reused DMA slot to clients.
enum GKCaptureMode {
    case processed
    case raw(generation: UInt64)
}

protocol GKCaptureBroker: AnyObject {
    func ready(_ side: GKSide) -> Bool
    func allowed(_ client: CMIOExtensionClient, _ side: GKSide) -> Bool
    func begin(_ side: GKSide, id: UUID, clients: [CMIOExtensionClient]) throws -> GKCaptureMode
    func end(_ side: GKSide, id: UUID)
    // Invoke body synchronously once only while the generation, clients, LED,
    // ownership and privacy checks remain locked. Return false on revocation.
    func withPublication(_ side: GKSide, id: UUID, clients: [CMIOExtensionClient],
                         _ body: () -> Void) -> Bool
}

final class GKVideoStream: NSObject, CMIOExtensionStreamSource {
    let side: GKSide
    let broker: GKCaptureBroker
    let formats: [CMIOExtensionStreamFormat]
    private var clock = GKFrameClock()
    private var attached = false
    private var surfaces: GKSurfacePool?
    private(set) lazy var stream = CMIOExtensionStream(localizedName: side.name,
        streamID: side.streamID, direction: .source, clockType: .hostTime, source: self)

    init(side: GKSide, broker: GKCaptureBroker) throws {
        self.side = side
        self.broker = broker
        formats = [CMIOExtensionStreamFormat(formatDescription: try side.description(),
            maxFrameDuration: GKSide.period, minFrameDuration: GKSide.period,
            validFrameDurations: [GKSide.period])]
        super.init()
    }
    var availableProperties: Set<CMIOExtensionProperty> { [.streamActiveFormatIndex, .streamFrameDuration] }
    func streamProperties(forProperties keys: Set<CMIOExtensionProperty>) throws -> CMIOExtensionStreamProperties {
        let props = CMIOExtensionStreamProperties(dictionary: [:])
        if keys.contains(.streamActiveFormatIndex) { props.activeFormatIndex = 0 }
        if keys.contains(.streamFrameDuration) { props.frameDuration = GKSide.period }
        return props
    }
    func setStreamProperties(_ props: CMIOExtensionStreamProperties) throws {
        if let index = props.activeFormatIndex, index != 0 { throw GKCameraError.format }
        if let time = props.frameDuration, CMTimeCompare(time, GKSide.period) != 0 {
            throw GKCameraError.format
        }
    }
    func attach() { attached = true }
    func detach() { attached = false; close() }
    func authorizedToStartStream(for client: CMIOExtensionClient) -> Bool {
        attached && broker.ready(side) && broker.allowed(client, side)
    }
    func startStream() throws {
        guard attached, broker.ready(side) else { throw GKCameraError.unavailable }
        let id = try clock.start()
        let mode: GKCaptureMode
        do { mode = try broker.begin(side, id: id, clients: stream.streamingClients) }
        catch { clock.stop(); throw error }
        if case .raw(let generation) = mode {
            do { surfaces = try GKSurfacePool(side: side, generation: generation, id: id) }
            catch { close(); throw error }
        }
    }
    func stopStream() throws { close() }
    func revoke(_ id: UUID) {
        if clock.generation == id { close() }
    }
    private func close() {
        guard let id = clock.generation else { return }
        clock.stop()
        surfaces?.invalidate()
        surfaces = nil
        broker.end(side, id: id)
    }
    func deliver(_ image: CVPixelBuffer, id: UUID, ns: UInt64, now: UInt64) {
        guard surfaces == nil else { return }
        publish(image, id: id, ns: ns, now: now)
    }
    func deliverRaw(id: UUID, generation: UInt64, now: UInt64,
                    render: (GKCameraPlanes) -> GKCameraSample) {
        guard attached, clock.generation == id, let surfaces else { return }
        // Check before doing expensive work. Acquire the publication interlock
        // after conversion and check the then-current client set again.
        let clients = stream.streamingClients
        guard !clients.isEmpty, broker.ready(side), clients.allSatisfy({ broker.allowed($0, side) }) else {
            close()
            return
        }
        guard let (image, stamp) = surfaces.make(id: id, generation: generation, now: now,
                                                render: render) else { return }
        publish(image, id: id, ns: stamp, now: now)
    }
    private func publish(_ image: CVPixelBuffer, id: UUID, ns: UInt64, now: UInt64) {
        guard attached, clock.generation == id else { return }
        let clients = stream.streamingClients
        guard !clients.isEmpty, clients.allSatisfy({ broker.allowed($0, side) }) else {
            close()
            return
        }
        let held = broker.withPublication(side, id: id, clients: clients) {
            guard let buffer = clock.sample(image, side: side, id: id, ns: ns, now: now) else { return }
            stream.send(buffer, discontinuity: [], hostTimeInNanoseconds: ns)
        }
        if !held { revoke(id) }
    }
}

final class GKVideoDevice: NSObject, CMIOExtensionDeviceSource {
    let video: GKVideoStream
    private(set) lazy var device = CMIOExtensionDevice(localizedName: video.side.name,
        deviceID: UUID(uuidString: video.side.uid)!, legacyDeviceID: video.side.uid, source: self)
    init(side: GKSide, broker: GKCaptureBroker) throws {
        video = try GKVideoStream(side: side, broker: broker)
        super.init()
        try device.addStream(video.stream)
    }
    var availableProperties: Set<CMIOExtensionProperty> { [.deviceTransportType, .deviceModel] }
    func deviceProperties(forProperties keys: Set<CMIOExtensionProperty>) throws -> CMIOExtensionDeviceProperties {
        let props = CMIOExtensionDeviceProperties(dictionary: [:])
        if keys.contains(.deviceTransportType) { props.transportType = Int(kAudioDeviceTransportTypeVirtual) }
        if keys.contains(.deviceModel) { props.model = video.side.model }
        return props
    }
    func setDeviceProperties(_ props: CMIOExtensionDeviceProperties) throws { throw GKCameraError.readOnly }
}

final class GKVideoProvider: NSObject, CMIOExtensionProviderSource {
    let queue: DispatchQueue
    private var monitor: DispatchSourceTimer?
    private var registrationRetry = GKRegistrationRetry()
    let broker: GKCaptureBroker
    private var devices: [GKSide: GKVideoDevice] = [:]
    private(set) lazy var provider = CMIOExtensionProvider(source: self, clientQueue: queue)
    init(broker: GKCaptureBroker) {
        self.broker = broker
        let native = broker as? GKNativeBroker
        queue = native?.queue ?? DispatchQueue(label: "gaokun.camera.provider")
        super.init()
        if native != nil {
            let timer = DispatchSource.makeTimerSource(queue: queue)
            timer.setEventHandler { [weak self] in self?.monitorNative() }
            timer.schedule(deadline: .now() + .milliseconds(100), repeating: .milliseconds(100))
            timer.resume()
            monitor = timer
        }
    }
    deinit { monitor?.cancel() }

    private func monitorNative() {
        checkNativeAccess()
        // A single discovery edge may be followed by silence. Retry only
        // failed passes, re-reading both sides without starting any streams.
        if gkRegistrationTick(&registrationRetry) { try? refresh() }
    }

    // A loss event names the submission generation even if permission has
    // returned by the time the event reaches the provider queue.
    func revokeNative(generation: UInt64) {
        dispatchPrecondition(condition: .onQueue(queue))
        guard let native = broker as? GKNativeBroker, let route = native.active,
              route.generation == generation else { return }
        devices[route.side]?.video.revoke(route.id)
        native.end(route.side, id: route.id)
    }

    // Terminal for this provider. Keep the provider and its backend alive
    // until this returns true. A normal stream stop still permits restarts.
    func shutdownNative() -> Bool {
        dispatchPrecondition(condition: .onQueue(queue))
        guard let native = broker as? GKNativeBroker else { return false }
        guard monitor != nil else { return true }
        gkRegistrationClose(&registrationRetry)
        for device in devices.values { device.video.detach() }
        if let route = native.active { native.end(route.side, id: route.id) }
        guard native.drain() else { return false }
        monitor?.cancel()
        monitor = nil
        return true
    }

    // The host must also call this immediately on authorization, lease,
    // LED or connection events. The timer covers silence and deferred drains.
    func checkNativeAccess() {
        dispatchPrecondition(condition: .onQueue(queue))
        guard monitor != nil, let native = broker as? GKNativeBroker else { return }
        guard let route = native.active else { _ = native.drain(); return }
        guard let video = devices[route.side]?.video else {
            native.end(route.side, id: route.id)
            return
        }
        if !native.withPublication(route.side, id: route.id, clients: video.stream.streamingClients, {}) {
            revokeNative(generation: route.generation)
        }
    }

    // Stop all lost devices first. A CMIO failure for one side must not
    // suppress the other side's only discovery event. Report the first
    // error after attempting both sides so the host can retry refresh().
    static func reconcile(ready: (GKSide) -> Bool, detach: (GKSide) -> Void,
                          remove: (GKSide) throws -> Void, attach: (GKSide) throws -> Void) throws {
        let present = GKSide.allCases.filter(ready)
        let lost = GKSide.allCases.filter { !present.contains($0) }
        for side in lost { detach(side) }
        var failure: Error?
        for side in lost {
            do { try remove(side) }
            catch { if failure == nil { failure = error } }
        }
        for side in present {
            do { try attach(side) }
            catch { if failure == nil { failure = error } }
        }
        if let failure { throw failure }
    }

    // Call on queue for initial enumeration and every sensor readiness change.
    func refresh() throws {
        dispatchPrecondition(condition: .onQueue(queue))
        guard !registrationRetry.closed else { throw GKCameraError.unavailable }
        var complete = false
        defer { gkRegistrationResult(&registrationRetry, complete) }
        try Self.reconcile(ready: broker.ready, detach: { side in
            devices[side]?.video.detach()
        }, remove: { side in
            guard let entry = devices[side] else { return }
            // On failure keep the stopped object for retry.
            try provider.removeDevice(entry.device)
            devices.removeValue(forKey: side)
        }, attach: { side in
            // Front first. Only camera-select changes the user preference.
            if let entry = devices[side] { entry.video.attach(); return }
            let entry = try GKVideoDevice(side: side, broker: broker)
            try provider.addDevice(entry.device)
            devices[side] = entry
            entry.video.attach()
        })
        complete = true
    }
    func deliver(_ image: CVPixelBuffer, side: GKSide, id: UUID, ns: UInt64, now: UInt64) {
        dispatchPrecondition(condition: .onQueue(queue))
        devices[side]?.video.deliver(image, id: id, ns: ns, now: now)
    }
    // Render through submitRawToSurface with the original submission's
    // identity, using a held copy. Never schedule raw pointers asynchronously.
    func deliverRaw(side: GKSide, id: UUID, generation: UInt64, now: UInt64,
                    render: (GKCameraPlanes) -> GKCameraSample) {
        dispatchPrecondition(condition: .onQueue(queue))
        devices[side]?.video.deliverRaw(id: id, generation: generation, now: now, render: render)
    }
    func connect(to client: CMIOExtensionClient) throws {}
    func disconnect(from client: CMIOExtensionClient) { checkNativeAccess() }
    var availableProperties: Set<CMIOExtensionProperty> { [.providerManufacturer, .providerName] }
    func providerProperties(forProperties keys: Set<CMIOExtensionProperty>) throws -> CMIOExtensionProviderProperties {
        let props = CMIOExtensionProviderProperties(dictionary: [:])
        if keys.contains(.providerManufacturer) { props.manufacturer = "Gaokun" }
        if keys.contains(.providerName) { props.name = "Gaokun Cameras" }
        return props
    }
    func setProviderProperties(_ props: CMIOExtensionProviderProperties) throws { throw GKCameraError.readOnly }
}
