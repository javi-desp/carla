// SimDrive (Robix Technologies): mixed-reality cabin mask.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include <util/ue-header-guard-end.h>

#include "SimDriveCabin.generated.h"

class UProceduralMeshComponent;

/// The real cockpit's openings (windscreen and side windows) as invisible polygons attached to the
/// ego vehicle. They are rendered only into the custom depth/stencil buffer (stencil 1), which the
/// post-process material M_SimDrive_CabinMask turns into the mixed-reality mask: simulation where a
/// line of sight crosses an opening, transparent (passthrough of the real cabin) everywhere else.
///
/// The geometry comes from a cabin JSON (metres, CARLA vehicle frame: x forward, y right, z up):
///   {"windows": {"front": [[x,y,z], ...], "left": [...], "right": [...]}}
/// produced by SimDrive's measure_cabin.py for a CARLA car, or by calibration for the real cockpit.
UCLASS(NotPlaceable)
class CARLA_API ASimDriveCabin : public AActor
{
  GENERATED_BODY()

public:

  ASimDriveCabin(const FObjectInitializer &ObjectInitializer);

  /// Builds the opening polygons from a cabin JSON file. Returns the number of openings loaded.
  int32 LoadFromFile(const FString &Path);

  UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "SimDrive")
  TObjectPtr<UProceduralMeshComponent> Openings;
};
