// SPDX-License-Identifier: BSD-2-Clause-Patent
// In-process fixture exclusively for the Mac test. Never linked to camera-select.
#include "cammac_bridge.h"
#include "camera_raw_fixture.h"

extern "C" GKNativeEngine *gkTestMissingEngine(void) {
    static GKNativeEngine offline{{}, nullptr, nullptr, nullptr, 0};
    return &offline;
}

extern "C" void gkTestNativeEvents(GKNativeSink sink) {
    assert(sink.context && sink.receive && sink.revoke);
    RawPublication old{};
    old.before.access.generation = 7;
    const GKNativeFrame frame{old};
    sink.receive(sink.context, &frame, 100);
    sink.revoke(sink.context, 7);
}

extern "C" GKCameraSample gkTestSensor(GKCameraPlanes planes, uint32_t camera) {
    if (camera != 1 && camera != 2) return {};
    Backend b;
    dcci::HudStats hud{};
    hud.stage = 9;
    hud.front_hi846 = 0x846;
    hud.front_s5k4h7 = -1;
    hud.rear_ov13b10 = 0x560d42;
    hud.rear_s5k3l6 = -1;
    b.camera.setAwake(true);
    b.camera.setConnected(true);
    auto id = b.camera.startRawHud(hud, camera == 1 ? Position::Front : Position::Rear);
    assert(id == 1);
    b.frame(0);
    const Nv12Buffer destination{planes.width, planes.height, {planes.y, planes.yStride, 0},
                                {planes.uv, planes.uvStride, 0}};
    b.target = &destination;
    auto stamp = submitRawToSurface(b.camera, b.publication, id, planes);
    // Invalid or aliased output storage may close the stream synchronously.
    if (b.camera.id()) assert(b.camera.stop(id));
    else assert(!stamp.generation && b.stopped == 1);
    assert(!b.owned && !b.lit);
    return stamp;
}
