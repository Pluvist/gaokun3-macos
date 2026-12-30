// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "../tools/camera/CameraSelection.h"
#include "../tools/camera/CameraNative.h"
#ifdef __cplusplus
extern "C" {
#endif
GKNativeEngine *gkTestMissingEngine(void);
void gkTestNativeEvents(GKNativeSink sink);
GKCameraSample gkTestSensor(GKCameraPlanes planes, uint32_t camera);
#ifdef __cplusplus
}
#endif
