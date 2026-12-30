// SPDX-License-Identifier: BSD-2-Clause-Patent
// Build nm_a690_color.metal as nm_a690_color.metallib. Run this test on the board
// with NATIVE_METAL_FORCE_SYSMEM=1 and NATIVE_METAL_DISABLE_UBWC=0.
#import <Metal/Metal.h>
#include <cstdio>
#include <cstdlib>

static void require(bool ok, NSString *operation, NSError *error = nil) {
    if (ok) return;
    NSLog(@"%@ failed %@", operation, error);
    std::exit(2);
}

int main() {
    @autoreleasepool {
        constexpr NSUInteger width = 320, height = 256, rowBytes = width * 4;
        constexpr auto format = MTLPixelFormatRGBA8Unorm;
        auto device = MTLCreateSystemDefaultDevice();
        auto queue = [device newCommandQueue];
        require(queue != nil, @"command queue");
        NSError *error = nil;
        auto library = [device newLibraryWithURL:[NSURL fileURLWithPath:@"nm_a690_color.metallib"]
                                         error:&error];
        require(library != nil, @"shader library", error);
        auto pipeline = [&](NSString *name) {
            auto *desc = [MTLRenderPipelineDescriptor new];
            desc.vertexFunction = [library newFunctionWithName:@"fullscreen"];
            desc.fragmentFunction = [library newFunctionWithName:name];
            desc.colorAttachments[0].pixelFormat = format;
            NSError *err = nil;
            auto result = [device newRenderPipelineStateWithDescriptor:desc error:&err];
            require(result != nil, name, err);
            return result;
        };

        auto *desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                                                       width:width
                                                                      height:height
                                                                   mipmapped:NO];
        desc.storageMode = MTLStorageModePrivate;
        desc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        desc.allowGPUOptimizedContents = NO;
        auto linear = [device newTextureWithDescriptor:desc];
        desc.allowGPUOptimizedContents = YES;
        auto optimized = [device newTextureWithDescriptor:desc];
        auto readback = [device newBufferWithLength:rowBytes * height options:MTLResourceStorageModeShared];
        require(linear && optimized && readback, @"resources");

        auto face = pipeline(@"face");
        auto accumulate = pipeline(@"accumulate");
        auto copyColor = pipeline(@"copyColor");
        auto render = [&] {
            auto commands = [queue commandBuffer];
            auto begin = [&](id<MTLTexture> target, id<MTLRenderPipelineState> shader) {
                auto *pass = [MTLRenderPassDescriptor renderPassDescriptor];
                pass.colorAttachments[0].texture = target;
                pass.colorAttachments[0].loadAction = MTLLoadActionDontCare;
                pass.colorAttachments[0].storeAction = MTLStoreActionStore;
                auto encoder = [commands renderCommandEncoderWithDescriptor:pass];
                require(encoder != nil, @"render encoder");
                [encoder setRenderPipelineState:shader];
                return encoder;
            };
            auto first = begin(linear, face);
            for (NSUInteger i = 0; i < 4; ++i) {
                [first setFrontFacingWinding:i % 2 ? MTLWindingClockwise : MTLWindingCounterClockwise];
                [first setScissorRect:MTLScissorRect{i * width / 4, 0, width / 4, height}];
                [first drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:i < 2 ? 0 : 3 vertexCount:3];
            }
            [first setScissorRect:MTLScissorRect{0, 0, width, height}];
            [first setRenderPipelineState:accumulate];
            // The second triangle must see the first triangle's update within this draw.
            [first drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:6];
            [first endEncoding];

            // Keep the two single-MRT passes adjacent. A clear would mask stale FLAG_MRTS.
            auto second = begin(optimized, copyColor);
            [second setFragmentTexture:linear atIndex:0];
            [second drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
            [second endEncoding];
            return commands;
        };

        // The first submission primes the flag plane. Reuse the same targets
        // before reading back to catch the fault on the next submission.
        auto warmup = render();
        [warmup commit];
        [warmup waitUntilCompleted];
        require(warmup.status == MTLCommandBufferStatusCompleted, @"warmup", warmup.error);

        auto commands = render();
        auto blit = [commands blitCommandEncoder];
        require(blit != nil, @"readback encoder");
        [blit copyFromTexture:optimized sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0)
                   sourceSize:MTLSizeMake(width, height, 1) toBuffer:readback destinationOffset:0
       destinationBytesPerRow:rowBytes destinationBytesPerImage:rowBytes * height];
        [blit endEncoding];
        [commands commit];
        [commands waitUntilCompleted];
        require(commands.status == MTLCommandBufferStatusCompleted, @"render", commands.error);

        const auto *pixels = static_cast<const uint8_t *>(readback.contents);
        unsigned mismatches = 0;
        for (NSUInteger y = 0; y < height; ++y) {
            for (NSUInteger x = 0; x < width; ++x) {
                const auto *rgba = pixels + y * rowBytes + x * 4;
                const bool front = x < width / 4 || x >= width * 3 / 4;
                if (rgba[0] != (front ? 255 : 0) || std::abs(rgba[1] - 128) > 1 ||
                    rgba[2] != (front ? 0 : 255) || rgba[3] != 255) {
                    ++mismatches;
                }
            }
        }
        std::printf("A690 color mismatches %u/%lu\n", mismatches, width * height);
        return mismatches ? 1 : 0;
    }
}
