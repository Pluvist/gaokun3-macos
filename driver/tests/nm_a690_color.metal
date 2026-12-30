// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <metal_stdlib>
using namespace metal;

vertex float4 fullscreen(uint id [[vertex_id]]) {
    uint i = id < 3 ? id : 5 - id;
    return float4(i == 1 ? 3 : -1, i == 2 ? 3 : -1, 0.5, 1);
}

fragment half4 face(bool front [[front_facing]]) {
    return front ? half4(1, 0, 0, 1) : half4(0, 0, 1, 1);
}

fragment half4 copyColor(float4 position [[position]], texture2d<half, access::read> src [[texture(0)]]) {
    return src.read(uint2(position.xy));
}

fragment half4 accumulate(half4 previous [[color(0)]]) {
    previous.g += 0.25h;
    return previous;
}
