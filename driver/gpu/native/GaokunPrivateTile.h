// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

// Used only by newTextureWithDescriptor: in the A690 WindowServer plugin.
// Never reinterpret a linear IOSurface, buffer view or heap allocation.
static inline bool gk_private_2d_target(MTLTextureDescriptor *desc, uint32_t chip,
                                        bool enabled, bool compositor) {
    return enabled && compositor && chip == 0x06090000u && desc &&
           desc.textureType == MTLTextureType2D && desc.storageMode == MTLStorageModePrivate &&
           desc.sampleCount == 1 && desc.mipmapLevelCount == 1 && desc.arrayLength == 1 &&
           desc.depth == 1 && desc.allowGPUOptimizedContents;
}

static inline bool gk_fp16_usage(MTLTextureUsage usage) {
    return usage == MTLTextureUsageRenderTarget ||
           usage == (MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
}

// The M8 tiled path stays restricted to the original full-screen extent.
static inline bool gk_private_target(MTLTextureDescriptor *desc, uint16_t format,
                                    uint32_t chip, bool enabled, bool compositor) {
    return gk_private_2d_target(desc, chip, enabled, compositor) &&
           format == NM_FMT_RGBA16_FLOAT && desc.pixelFormat == MTLPixelFormatRGBA16Float &&
           desc.width == 2560 && desc.height == 1600 && gk_fp16_usage(desc.usage);
}

// M9 uses the existing UBWC allocator. WindowServer sets a private usage
// bit on 26C62. Match only the measured FP16 render-and-sample combination.
static inline bool gk_m9_ubwc_target(MTLTextureDescriptor *desc, uint16_t format,
                                     uint32_t chip, bool enabled, bool compositor) {
    if (!gk_private_2d_target(desc, chip, enabled, compositor) || desc.width < 256) return false;
    // The menu bar and narrow glass backdrops use 128- or 192-row
    // allocations. The render area can be smaller than the allocation.
    if (format == NM_FMT_RGBA16_FLOAT && desc.pixelFormat == MTLPixelFormatRGBA16Float) {
        return desc.height >= 128 && (gk_fp16_usage(desc.usage) || desc.usage == 0x10005u);
    }
    // The brim passes render and sample integer coordinates at the glass edge.
    return format == NM_FMT_RG16_UINT && desc.pixelFormat == MTLPixelFormatRG16Uint &&
           desc.height >= 256 && desc.usage == (MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
}
