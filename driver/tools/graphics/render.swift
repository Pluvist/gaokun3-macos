// SPDX-License-Identifier: BSD-2-Clause-Patent
// Explicit off-screen draw and readback. No desktop capture, network or pixel files.
import Foundation
import Metal
import IOKit

func fail(_ reason: String, _ code: Int32 = 3) -> Never {
    print("render=\(reason)")
    exit(code)
}
let width = 256, height = 128
func mismatch(_ bytes: [UInt8], _ odd: Bool) -> Int {
    if bytes.count != width * height * 4 { return width * height }
    var errors = 0
    for p in 0..<(width * height) {
        let left = (p % width < width / 2) != odd
        let i = p * 4
        if bytes[i] != (left ? 255 : 0) || bytes[i+1] != (left ? 0 : 255) ||
           bytes[i+2] != 0 || bytes[i+3] != 255 { errors += 1 }
    }
    return errors
}

let args = CommandLine.arguments.dropFirst()
guard args.count <= 1, ["--render","--audit","--self-test"].contains(args.first ?? "--audit") else {
    print("Usage: gk3-gpu [--audit | --render | --self-test]")
    exit(64)
}
if args.first == "--self-test" {
    var data = [UInt8](repeating:0,count:width*height*4)
    for i in 0..<(width*height) {
        data[i*4 + ((i%width < width/2) ? 0 : 1)] = 255
        data[i*4+3] = 255
    }
    precondition(mismatch(data,false) == 0 && mismatch(data,true) == width*height)
    data[width*2] ^= 1
    precondition(mismatch(data,false) == 1 && mismatch([],false) != 0)
    print("PASS split-frame comparison, including one-byte corruption and stale frame")
    exit(0)
}
let service = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceNameMatching("NativeAdrenoGPU"))
print("adreno_service=\(service != IO_OBJECT_NULL ? 1 : 0)")
if service != IO_OBJECT_NULL { IOObjectRelease(service) }
guard let device = MTLCreateSystemDefaultDevice() else {
    print("metal_default=0")
    exit(args.first == "--render" ? 2 : 0)
}
print("metal_default=1 default_name_adreno=\(device.name.lowercased().contains("adreno") ? 1 : 0)")
guard args.first == "--render" else { exit(0) }
let shader = """
#include <metal_stdlib>
using namespace metal;
vertex float4 quad(uint v [[vertex_id]]) {
    float2 p = float2(float((v<<1)&2), float(v&2));
    return float4(p*2.0f-1.0f, 0.0f, 1.0f);
}
fragment float4 split(float4 p [[position]], constant uint &flip [[buffer(0)]]) {
    return ((p.x < 128.0f) != (flip != 0u)) ? float4(1,0,0,1) : float4(0,1,0,1);
}
"""
guard let lib = try? device.makeLibrary(source:shader,options:nil) else { fail("shader_unavailable") }
let desc = MTLRenderPipelineDescriptor()
desc.vertexFunction = lib.makeFunction(name:"quad")
desc.fragmentFunction = lib.makeFunction(name:"split")
desc.colorAttachments[0].pixelFormat = .rgba8Unorm
guard let pipeline = try? device.makeRenderPipelineState(descriptor:desc) else { fail("pipeline_failed") }
let td = MTLTextureDescriptor.texture2DDescriptor(pixelFormat:.rgba8Unorm,width:width,height:height,mipmapped:false)
td.storageMode = .shared
td.usage = .renderTarget
guard let tex = device.makeTexture(descriptor:td), let queue = device.makeCommandQueue() else { fail("resources_unavailable") }
let pass = MTLRenderPassDescriptor()
pass.colorAttachments[0].texture = tex
pass.colorAttachments[0].loadAction = .clear
pass.colorAttachments[0].storeAction = .store
pass.colorAttachments[0].clearColor = MTLClearColorMake(0,0,1,1)
for frame in 0..<4 {
    guard let cmd = queue.makeCommandBuffer(), let encoder = cmd.makeRenderCommandEncoder(descriptor:pass) else { fail("encoder_failed") }
    var flip = UInt32(frame % 2)
    encoder.setRenderPipelineState(pipeline)
    encoder.setFragmentBytes(&flip,length:MemoryLayout<UInt32>.size,index:0)
    encoder.drawPrimitives(type:.triangle,vertexStart:0,vertexCount:3)
    encoder.endEncoding()
    let done = DispatchSemaphore(value:0)
    cmd.addCompletedHandler { _ in done.signal() }
    cmd.commit()
    if done.wait(timeout:.now()+5) != .success { fail("timeout") }
    guard cmd.status == .completed, cmd.error == nil else { fail("command_failed") }
    var bytes = [UInt8](repeating:0,count:width*height*4)
    bytes.withUnsafeMutableBytes {
        tex.getBytes($0.baseAddress!,bytesPerRow:width*4,from:MTLRegionMake2D(0,0,width,height),mipmapLevel:0)
    }
    let errors = mismatch(bytes,flip != 0)
    guard errors == 0 else { fail("mismatch frame=\(frame) pixels=\(errors)") }
}
print("render=readback_passed frames=4 pixels=131072")
