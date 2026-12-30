// SPDX-License-Identifier: BSD-2-Clause-Patent
// PR #12. Adapted from UniXNU/NativeMetal's nmv2_objc_runtime_test.mm
// staging tests. Exercise the installed Metal device and compare every
// returned pixel, with aligned readback to isolate the upload's pitch.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <stdio.h>
#include <string.h>

static int check(id<MTLDevice> device, id<MTLCommandQueue> queue, unsigned mode,
                 unsigned offset, unsigned width, unsigned height, unsigned pitch) {
    const unsigned stride = (width * 4 + 255u) & ~255u;
    const unsigned bytes = height * pitch + offset;
    MTLTextureDescriptor *desc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:width height:height mipmapped:NO];
    desc.storageMode = mode == 1 ? MTLStorageModeShared : MTLStorageModePrivate;
    desc.usage = MTLTextureUsageShaderRead | (mode == 2 ? MTLTextureUsageRenderTarget : 0);
    id<MTLTexture> texture = [device newTextureWithDescriptor:desc];
    id<MTLBuffer> src = [device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
    id<MTLBuffer> dst = [device newBufferWithLength:stride * height + 256 options:MTLResourceStorageModeShared];
    if (!texture || !src.contents || !dst.contents) return 1;
    memset(src.contents, 0xad, bytes);
    memset(dst.contents, 0xcd, dst.length);
    for (unsigned y = 0; y < height; y++) {
        uint32_t *line = (uint32_t *)((uint8_t *)src.contents + offset + y * pitch);
        for (unsigned x = 0; x < width; x++)
            line[x] = 0xff000000u | (x << 16) | (y << 8) | ((x * 11 + y * 13) & 0xff);
    }
    id<MTLCommandBuffer> cb = [queue commandBuffer];
    id<MTLBlitCommandEncoder> blit = [cb blitCommandEncoder];
    if (!blit) return 1;
    const MTLSize size = MTLSizeMake(width, height, 1);
    const MTLOrigin start = MTLOriginMake(0, 0, 0);
    [blit copyFromBuffer:src sourceOffset:offset sourceBytesPerRow:pitch sourceBytesPerImage:pitch * height
              sourceSize:size toTexture:texture destinationSlice:0 destinationLevel:0 destinationOrigin:start];
    [blit copyFromTexture:texture sourceSlice:0 sourceLevel:0 sourceOrigin:start sourceSize:size
                toBuffer:dst destinationOffset:0 destinationBytesPerRow:stride destinationBytesPerImage:stride * height];
    [blit endEncoding];
    [cb commit];
    [cb waitUntilCompleted];
    if (cb.status != MTLCommandBufferStatusCompleted || cb.error) {
        fprintf(stderr, "command failed %s\n", cb.error.localizedDescription.UTF8String ?: "(unknown)");
        return 1;
    }
    unsigned bad = 0;
    for (unsigned y = 0; y < height; y++) {
        const uint32_t *line = (uint32_t *)((uint8_t *)src.contents + offset + y * pitch);
        const uint32_t *got = (uint32_t *)((uint8_t *)dst.contents + y * stride);
        for (unsigned x = 0; x < width; x++) bad += got[x] != line[x];
    }
    unsigned guard = 0;
    for (unsigned i = 0; i < 256; i++)
        guard += ((uint8_t *)dst.contents)[stride * height + i] != 0xcd;
    printf("%-7s %ux%u offset=%u pitch=%u bad=%u/%u guard=%u\n",
           mode == 0 ? "private" : mode == 1 ? "shared" : "rt", width, height, offset,
           pitch, bad, width * height, guard);
    return bad || guard;
}

int main(void) {
    @autoreleasepool {
        setbuf(stdout, NULL);
        id<MTLDevice> device = MTLCreateSystemDefaultDevice();
        id<MTLCommandQueue> queue = [device newCommandQueue];
        if (!device || !queue) return 2;
        printf("device=%s\n", device.name.UTF8String);
        const unsigned offsets[] = {0, 4, 16};
        const unsigned layouts[][3] = {{100, 100, 400}, {100, 100, 448}, {93, 36, 388}, {13, 11, 52}};
        unsigned total = 0, errors = 0;
        for (unsigned l = 0; l < sizeof layouts / sizeof layouts[0]; l++)
            for (unsigned i = 0; i < sizeof offsets / sizeof offsets[0]; i++)
                for (unsigned mode = 0; mode < 3; mode++) @autoreleasepool {
                    errors += check(device, queue, mode, offsets[i], layouts[l][0], layouts[l][1], layouts[l][2]);
                    total++;
                }
        printf("B2T %u/%u passed\n", total - errors, total);
        return errors != 0;
    }
}
