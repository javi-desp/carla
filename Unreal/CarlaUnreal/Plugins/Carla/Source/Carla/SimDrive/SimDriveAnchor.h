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

  /// Creates an anchor at TargetTracking (a pose in tracking space, cm), saves it in the headset (local
  /// storage) and answers with its UUID and its real pose in tracking space, read back from the runtime.
  /// The runtime's world -> tracking conversion is not trusted (in editor builds the Meta plugin re-bases
  /// the pose on the player camera): the anchor is read back before saving and, when it landed more than
  /// 10 cm from the target, destroyed and created again with that error compensated (up to 2 retries).
  CARLA_API void CreateAndSave(UWorld &World, const FTransform &TargetTracking, FDone Done);

  /// Loads a saved anchor and answers with its current pose in tracking space (waits up to 10 s for
  /// the headset to locate it).
  CARLA_API void Locate(const FString &Uuid, FDone Done);

  /// bOk, runtime handle of the loaded anchor (0 if none), its pose in tracking space and a message.
  using FLocated = TFunction<void(bool bOk, uint64 Handle, const FTransform &PoseTracking, const FString &Message)>;

  /// Like Locate, but keeps the anchor loaded: its pose can then be read every frame with PoseNow
  /// (the cabin follows the tracking space live). The caller releases it with Release.
  CARLA_API void LocateAndKeep(const FString &Uuid, FLocated Done);

  /// Current pose of a loaded anchor in tracking space; false while the headset does not locate it.
  CARLA_API bool PoseNow(uint64 Handle, FTransform &OutTracking);

  /// Frees the runtime handle of a loaded anchor (the anchor stays saved in the headset).
  CARLA_API void Release(uint64 Handle);

  /// Transform that moves a calibration made when the anchor was at Saved to where it is Now (both
  /// in tracking space): T(p) = Now(Saved^-1(p)), reduced to a turn about the vertical plus a shift
  /// (both spaces are gravity-aligned) that keeps the anchor's position exact.
  CARLA_API FTransform Displacement(const FTransform &Saved, const FTransform &Now);
}
