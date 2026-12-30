// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adapted from NativeMetal's nmv2_objc_runtime_test.mm IOSurface seed tests.
// Run on A690. Only locally created surfaces are read or written.
#import <Foundation/Foundation.h>
#import <IOSurface/IOSurface.h>
#import <Metal/Metal.h>
#include <stdio.h>
#include <string.h>

@protocol NativeMetalStats
- (NSDictionary<NSString *, NSNumber *> *)nmTelemetrySnapshot;
@end

static int check(id<MTLDevice, NativeMetalStats> device, id<MTLCommandQueue> queue,
                 unsigned width, unsigned height, unsigned depth, BOOL fp16, BOOL shared) {
    const unsigned bpp = fp16 ? 8 : 4, pitch = width * bpp, size = pitch * height;
    const MTLPixelFormat fmt = fp16 ? MTLPixelFormatRGBA16Float : MTLPixelFormatBGRA8Unorm;
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:fmt
        width:width height:height mipmapped:NO];
    td.storageMode = MTLStorageModeShared;
    td.usage = MTLTextureUsageShaderRead | MTLTextureUsagePixelFormatView;
    IOSurfaceRef surface = NULL;
    id<MTLBuffer> source = nil;
    id<MTLTexture> root = nil;
    if (shared) {
        source = [device newBufferWithLength:size options:MTLResourceStorageModeShared];
        root = [source newTextureWithDescriptor:td offset:0 bytesPerRow:pitch];
    } else {
        NSDictionary *props = @{
            (id)kIOSurfaceWidth: @(width), (id)kIOSurfaceHeight: @(height),
            (id)kIOSurfaceBytesPerElement: @(bpp), (id)kIOSurfaceBytesPerRow: @(pitch),
            (id)kIOSurfacePixelFormat: @(fp16 ? 'RGhA' : 'BGRA')
        };
        surface = IOSurfaceCreate((__bridge CFDictionaryRef)props);
        if (!surface) return 1;
        root = [device newTextureWithDescriptor:td iosurface:surface plane:0];
    }
    id<MTLTexture> tex = root;
    for (unsigned i = 0; i < depth; i++) {
        MTLPixelFormat view = !fp16 && !(i % 2) ? MTLPixelFormatBGRA8Unorm_sRGB : fmt;
        tex = [tex newTextureViewWithPixelFormat:view];
    }
    id<MTLBuffer> dst = [device newBufferWithLength:size options:MTLResourceStorageModeShared];
    int failed = !tex || !dst.contents || (shared ? !source.contents :
        (root.iosurface != surface || IOSurfaceGetBytesPerRow(surface) != pitch));
    uint64_t previous = 0, repeated = 0;
    unsigned copies = 0;
    for (unsigned j = 0; j < 9 && !failed; ++j) @autoreleasepool {
        // Three distinct CPU updates. Reusing a view must see the new seed and
        // must not clean the same unchanged imported surface twice more.
        const uint32_t v = 0x01010101U * (13 + (j / 3) * 47);
        if (!(j % 3)) {
            if (surface && IOSurfaceLock(surface, 0, NULL)) { failed = 1; break; }
            uint32_t *pixels = surface ? IOSurfaceGetBaseAddress(surface) : source.contents;
            if (!pixels) failed = 1;
            else for (unsigned k = 0; k < size / 4; ++k) pixels[k] = v ^ (k * 2654435761U);
            if (surface && IOSurfaceUnlock(surface, 0, NULL)) failed = 1;
            if (failed) break;
        }
        memset(dst.contents, 0xff, size);
        id<MTLCommandBuffer> cb = [queue commandBuffer];
        id<MTLBlitCommandEncoder> b = [cb blitCommandEncoder];
        [b copyFromTexture:tex sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0)
                sourceSize:MTLSizeMake(width, height, 1) toBuffer:dst destinationOffset:0
                destinationBytesPerRow:pitch destinationBytesPerImage:size];
        [b endEncoding];
        [cb commit];
        [cb waitUntilCompleted];
        if (cb.status != MTLCommandBufferStatusCompleted || cb.error) {
            fprintf(stderr, "copy failed %s\n", cb.error.localizedDescription.UTF8String ?: "(unknown)");
            failed = 1;
            break;
        }
        const uint32_t *data = dst.contents;
        for (unsigned k = 0; k < size / 4; ++k) {
            if (data[k] != (v ^ (k * 2654435761U))) { failed = 1; break; }
        }
        NSNumber *value = [device nmTelemetrySnapshot][@"cache_clean_bytes"];
        uint64_t clean = value.unsignedLongLongValue;
        if (!value || clean < previous) failed = 1;
        if (j % 3) repeated += clean - previous;
        previous = clean;
        copies++;
    }
    if (surface) CFRelease(surface);
    // Shared CPU pointers can change without IOSurface seeds. Preserve their
    // existing maintenance on every read, including views over MTLBuffer.
    if (shared ? repeated < 6ULL * size : repeated != 0) failed = 1;
    printf("%s %ux%u views=%u copies=%u repeated_clean=%llu %s\n", shared ? "buffer" :
           fp16 ? "RGhA" : "BGRA", width, height, depth, copies, repeated, failed ? "FAIL" : "PASS");
    return failed;
}

int main(int argc, char **argv) {
    @autoreleasepool {
        if (argc > 2 || (argc == 2 && strcmp(argv[1], "--panel"))) return 2;
        id<MTLDevice, NativeMetalStats> dev = (id)MTLCreateSystemDefaultDevice();
        if (![dev respondsToSelector:@selector(nmTelemetrySnapshot)]) return 3;
        id<MTLCommandQueue> queue = [dev newCommandQueue];
        if (!queue) return 4;
        const unsigned w = argc == 2 ? 2560 : 640, h = argc == 2 ? 1600 : 384;
        int failed = 0;
        for (unsigned fmt = 0; fmt < 2; ++fmt)
            for (unsigned n = 0; n <= 2; ++n) @autoreleasepool {
                failed |= check(dev, queue, w, h, n, fmt == 1, NO);
            }
        return failed | check(dev, queue, 640, 384, 1, NO, YES);
    }
}
