// SPDX-License-Identifier: BSD-2-Clause-Patent
import Foundation
import CoreVideo

// One bounded pool per active route on the serialized provider queue.
// Rendering is synchronous and confined to owned buffers. A slow client
// can retain the entire pool. In that case skip input instead of blocking.
final class GKSurfacePool {
    let side: GKSide
    private let pool: CVPixelBufferPool
    private let limits: CFDictionary
    private let generation: UInt64
    private let id: UUID
    private var active = true
    private var rendering = false
    private var lastSequence: UInt64 = 0
    private var lastTime: UInt64 = 0

    init(side: GKSide, generation: UInt64, id: UUID) throws {
        guard generation > 0 else { throw GKCameraError.unavailable }
        self.side = side
        self.generation = generation
        self.id = id
        let pixels: [String: Any] = [
            kCVPixelBufferWidthKey as String: side.width,
            kCVPixelBufferHeightKey as String: side.height,
            kCVPixelBufferPixelFormatTypeKey as String: GKSide.pixel,
            kCVPixelBufferIOSurfacePropertiesKey as String: [String: Any](),
        ]
        var created: CVPixelBufferPool?
        guard CVPixelBufferPoolCreate(kCFAllocatorDefault, nil, pixels as CFDictionary,
                                      &created) == kCVReturnSuccess, let created else {
            throw GKCameraError.unavailable
        }
        pool = created
        limits = [kCVPixelBufferPoolAllocationThresholdKey as String: 3] as CFDictionary
    }

    func invalidate() {
        active = false
        CVPixelBufferPoolFlush(pool, .excessBuffers)
    }

    private func lockedRender(_ image: CVPixelBuffer,
                              _ render: (GKCameraPlanes) -> GKCameraSample) -> GKCameraSample? {
        guard CVPixelBufferGetPlaneCount(image) == 2,
              let y = CVPixelBufferGetBaseAddressOfPlane(image, 0),
              let uv = CVPixelBufferGetBaseAddressOfPlane(image, 1) else { return nil }
        let ys = CVPixelBufferGetBytesPerRowOfPlane(image, 0)
        let us = CVPixelBufferGetBytesPerRowOfPlane(image, 1)
        guard ys >= side.width, us >= side.width,
              ys <= Int.max / side.height, us <= Int.max / side.height else { return nil }
        let planes = GKCameraPlanes(width: side.width, height: side.height,
            y: y.assumingMemoryBound(to: UInt8.self), uv: uv.assumingMemoryBound(to: UInt8.self),
            yStride: ys, uvStride: us)
        let stamp = render(planes)
        guard active, stamp.generation == generation,
              stamp.camera == (side == .front ? 1 : 2),
              stamp.sequence > lastSequence, stamp.uptimeNs > lastTime else { return nil }
        // The renderer only writes active pixels. Zero the padding before
        // exposing the surface to a different process.
        for (base, stride, rows) in [(y, ys, side.height), (uv, us, side.height / 2)] {
            if stride == side.width { continue }
            for row in 0..<rows {
                memset(base.advanced(by: row * stride + side.width), 0, stride - side.width)
            }
        }
        return stamp
    }

    // Pass the original CMIO UUID and capture generation, never the current
    // route's values in place of a queued completion. No buffer escapes on error.
    func make(id: UUID, generation: UInt64, now: UInt64,
              render: (GKCameraPlanes) -> GKCameraSample) -> (CVPixelBuffer, UInt64)? {
        guard active, !rendering, id == self.id, generation == self.generation else { return nil }
        rendering = true
        defer { rendering = false }
        var output: CVPixelBuffer?
        guard CVPixelBufferPoolCreatePixelBufferWithAuxAttributes(kCFAllocatorDefault, pool,
                limits, &output) == kCVReturnSuccess, let image = output else { return nil }
        CVBufferRemoveAllAttachments(image)
        CVBufferSetAttachment(image, kCVImageBufferYCbCrMatrixKey,
                            kCVImageBufferYCbCrMatrix_ITU_R_601_4, .shouldPropagate)
        guard side.accepts(image), CVPixelBufferLockBaseAddress(image, []) == kCVReturnSuccess else {
            return nil
        }
        let stamp = lockedRender(image, render)
        let unlocked = CVPixelBufferUnlockBaseAddress(image, [])
        guard unlocked == kCVReturnSuccess, let stamp, stamp.uptimeNs <= now,
              stamp.uptimeNs <= UInt64(Int64.max), active else { return nil }
        lastSequence = stamp.sequence
        lastTime = stamp.uptimeNs
        return (image, stamp.uptimeNs)
    }
}
