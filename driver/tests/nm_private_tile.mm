// SPDX-License-Identifier: BSD-2-Clause-Patent
#import <Metal/Metal.h>
#include <cassert>
#include <cstdio>
#include "pm4_a740/ubwc_a740.h"
#include "GaokunPrivateTile.h"

int main() {
    @autoreleasepool {
        constexpr uint32_t chip = 0x06090000;
        constexpr uint16_t format = NM_FMT_RGBA16_FLOAT;
        MTLTextureDescriptor *d = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float width:2560 height:1600 mipmapped:NO];
        d.storageMode = MTLStorageModePrivate;
        d.allowGPUOptimizedContents = YES;
        d.usage = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
        auto allowed = [&](MTLTextureDescriptor *x) { return gk_private_target(x, format, chip, true, true); };
        auto m9 = [&](MTLTextureDescriptor *x, uint16_t fmt = NM_FMT_RGBA16_FLOAT) {
            return gk_m9_ubwc_target(x, fmt, chip, true, true);
        };
        assert(allowed(d));
        assert(!allowed(nil));
        assert(!gk_private_target(d, format, chip, true, false));
        assert(!gk_private_target(d, format, chip, false, true));
        assert(!gk_private_target(d, format, 0x43050a01, true, true));
        assert(!gk_private_target(d, NM_FMT_RGBA8_UNORM, chip, true, true));
        assert(!m9(nil));
        assert(!gk_m9_ubwc_target(d, format, chip, false, true));
        assert(!gk_m9_ubwc_target(d, format, chip, true, false));
        assert(!gk_m9_ubwc_target(d, format, 0x43050a01, true, true));
        assert(!m9(d, NM_FMT_RG16_UINT));
        MTLTextureDescriptor *rg = [d copy];
        rg.pixelFormat = MTLPixelFormatRG16Uint;
        for (NSUInteger i = 0; i < 64; ++i) {
            d.usage = (MTLTextureUsage)i;
            assert(allowed(d) == (i == 4 || i == 5));
            assert(m9(d) == (i == 4 || i == 5));
            rg.usage = d.usage;
            assert(m9(rg, NM_FMT_RG16_UINT) == (i == 5));
            assert(!m9(rg));
            d.usage = (MTLTextureUsage)(i | 0x10000u);
            assert(!allowed(d));
            assert(m9(d) == (i == 5));
            rg.usage = d.usage;
            assert(!m9(rg, NM_FMT_RG16_UINT));
        }
        d.usage = (MTLTextureUsage)0x30005;
        assert(!m9(d));
        d.usage = MTLTextureUsageRenderTarget;
#define DENY(field, value) do { MTLTextureDescriptor *changed = [d copy]; \
    changed.field = value; assert(!allowed(changed) && !m9(changed)); } while (0)
        DENY(storageMode, MTLStorageModeShared);
        DENY(storageMode, MTLStorageModeMemoryless);
        DENY(pixelFormat, MTLPixelFormatBGRA8Unorm);
        DENY(textureType, MTLTextureType2DArray);
        DENY(sampleCount, 2);
        DENY(mipmapLevelCount, 2);
        DENY(arrayLength, 2);
        DENY(depth, 2);
        DENY(width, 255);
        DENY(height, 127);
        DENY(allowGPUOptimizedContents, NO);
#undef DENY
        rg.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        rg.height = 255;
        assert(!m9(rg, NM_FMT_RG16_UINT));
        rg.height = 256;
        assert(m9(rg, NM_FMT_RG16_UINT));
        d.height = 192;
        d.usage = (MTLTextureUsage)0x10005;
        assert(m9(d) && !allowed(d));
        d.width = 256;
        d.height = 128;
        d.usage = MTLTextureUsageRenderTarget;
        assert(m9(d) && !allowed(d));
        d.height = 256;
        assert(m9(d) && !allowed(d));
        d.width = 2624;
        d.height = 1408;
        assert(m9(d) && !allowed(d));
        // Actual staged NativeMetal layout, Mesa 85fda3b fd6_layout.c.
        NmA740Tiled63Layout result{};
        assert(nm_a740_compute_tiled63_layout(2560, 1600, format, 1, 1, &result) == NM_EMIT_OK);
        assert(result.cpp == 8 && result.pitch_align_bytes == 512);
        assert(result.pixel_pitch == 20480 && result.pixel_height_aligned == 1600);
        assert(result.layer_size == 32768000 && result.total_bo_bytes == 32768000);
        NmA740Ubwc4Layout ubwc{};
        assert(nm_a740_compute_ubwc4_layout(384, 192, format, 1, 1, 1, &ubwc) == NM_EMIT_OK);
        assert(ubwc.cpp == 8 && ubwc.pixel_pitch >= 384 * 8 && ubwc.flag_total_bytes);
        assert(nm_a740_compute_ubwc4_layout(1703, 1169, NM_FMT_RG16_UINT, 1, 1, 1, &ubwc) == NM_EMIT_OK);
        assert(ubwc.cpp == 4 && ubwc.pixel_pitch >= 1703 * 4 && ubwc.pixel_height_aligned >= 1169);
        assert(ubwc.flag_total_bytes && ubwc.pixel_offset >= ubwc.flag_total_bytes);
        std::puts("PASS private targets: M8 full-screen tile, M9 FP16 and RG16Uint UBWC");
    }
}
