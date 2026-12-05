// SimDrive (Robix Technologies): mixed-reality cabin mask.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include <util/ue-header-guard-end.h>

#include "Carla/SimDrive/SimDriveCalibration.h"

#include "SimDriveCabin.generated.h"

class UProceduralMeshComponent;
class USceneCaptureComponent2D;
class UTextureRenderTarget2D;
class UMaterialInstanceDynamic;

/// One driving mirror: a quad over the real mirror glass showing a reflection camera.
USTRUCT()
struct FSimDriveMirror
{
  GENERATED_BODY()

  FString Name;
  /// Corners in the vehicle frame (cm): top-left, top-right, bottom-right, bottom-left as seen by the driver.
  TArray<FVector> Corners;
  UPROPERTY()
  TObjectPtr<UProceduralMeshComponent> Quad;
  UPROPERTY()
  TObjectPtr<USceneCaptureComponent2D> Capture;
  UPROPERTY()
  TObjectPtr<UTextureRenderTarget2D> Target;
  UPROPERTY()
  TObjectPtr<UMaterialInstanceDynamic> Material;
};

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

  /// Builds the opening polygons (and the mirrors, if the file has "mirrors") from a cabin JSON file.
  /// Returns the number of openings loaded.
  int32 LoadFromFile(const FString &Path);

  /// Re-aims every mirror's reflection camera for the driver's eye at EyeWorld (world space, cm):
  /// the camera sits at the eye reflected across the mirror plane and its off-axis frustum passes
  /// exactly through the mirror's corners, so the quad shows a correct, drivable reflection.
  void UpdateMirrors(const FVector &EyeWorld);

  int32 NumMirrors() const { return Mirrors.Num(); }

  /// Replaces the openings (live preview while calibrating). Stage-space openings grow by MarginCm.
  int32 SetOpenings(const TArray<FSimDriveShape> &Windows, bool bStage, double MarginCm);

  /// Takes a calibration made in the headset (openings only; mirrors keep their current state).
  void SetCalibration(const FSimDriveCalibration &NewCalibration);

  /// The loaded cabin file: "vehicle" frame (virtual car) or "stage" (real cockpit calibrated in the
  /// headset, points in tracking space: the cabin must then hang from the driver view's origin).
  const FSimDriveCalibration &GetCalibration() const { return Calibration; }

  UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "SimDrive")
  TObjectPtr<UProceduralMeshComponent> Openings;

private:

  void AddMirror(const FString &Name, const TArray<FVector> &CornersCm);

  UPROPERTY()
  TArray<FSimDriveMirror> Mirrors;

  FSimDriveCalibration Calibration;
};
