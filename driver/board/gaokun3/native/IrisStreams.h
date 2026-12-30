// SPDX-License-Identifier: MIT
#pragma once
// The GPU links sc8280xp-streams.patch, which deliberately accepts only
// Adreno SIDs 0/1/5 on CB0/1 and adds a masked match. Video uses the
// original ArmSmmu4K kit with exact SIDs in the separate apps SMMU.
#define ArmSmmu4KCheckFaultedStreams IrisCheckFaultedStreams
#define ArmSmmu4KAttachStreams IrisAttachStreams
#define ArmSmmu4KObserveStreams IrisObserveStreams
#define ArmSmmu4KObserveOwnedStreams IrisObserveOwnedStreams
#define ArmSmmu4KFaultStreams IrisFaultStreams
#include "ArmSmmu4KStreams.h"
