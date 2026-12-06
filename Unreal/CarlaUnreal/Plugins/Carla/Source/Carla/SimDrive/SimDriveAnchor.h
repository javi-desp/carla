// SimDrive (Robix Technologies): Meta spatial anchor for the cockpit calibrated in the headset.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.
//
// The calibration (window openings, reference eye, marks) is stored in the headset's tracking space.
// If that space moves between sessions (recentre, new boundary, another PC), an anchor saved in the
// headset at calibration time tells where the cabin is now: the calibration moves by the anchor's
// displacement. Built only with the project's Meta XR plugin (WITH_SIMDRIVE_ANCHORS); otherwise every
// call answers "not available" and the three fixed marks are the way to re-align (simdrive.Calib 2).

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include <util/ue-header-guard-end.h>

class UWorld;

namespace SimDriveAnchor
{
  /// bOk, anchor UUID (32 hex chars), anchor pose in tracking space (cm) and a message for the log.
  using FDone = TFunction<void(bool bOk, const FString &Uuid, const FTransform &PoseTracking, const FString &Message)>;

  /// Built with the Meta XR plugin and running in a headset.
  CARLA_API bool IsAvailable();

  /// Creates an anchor at WorldPose, saves it in the headset (local storage) and answers with its
  /// UUID and its real pose in tracking space, read back from the runtime.
  CARLA_API void CreateAndSave(UWorld &World, const FTransform &WorldPose, FDone Done);

  /// Loads a saved anchor and answers with its current pose in tracking space (waits up to 10 s for
  /// the headset to locate it).
  CARLA_API void Locate(const FString &Uuid, FDone Done);

  /// Transform that moves a calibration made when the anchor was at Saved to where it is Now (both
  /// in tracking space): T(p) = Now(Saved^-1(p)).
  CARLA_API FTransform Displacement(const FTransform &Saved, const FTransform &Now);
}
