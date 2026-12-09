// SimDrive (Robix Technologies): driver's-seat view attached to the ego vehicle.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Subsystems/WorldSubsystem.h"
#include <util/ue-header-guard-end.h>

#include "SimDriveDriverView.generated.h"

class UCameraComponent;

/// Camera rig placed at the driver's eyes and attached to the ego vehicle, so it moves with the
/// car in the same frame (no client round trip). The camera is locked to the HMD: in VR the
/// headset pose is added on top of the seat, so the user can look around the cabin.
UCLASS(NotPlaceable)
class CARLA_API ASimDriveDriverView : public AActor
{
  GENERATED_BODY()

public:

  ASimDriveDriverView(const FObjectInitializer &ObjectInitializer);

  UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "SimDrive")
  TObjectPtr<UCameraComponent> Camera;
};

/// While the console variable `simdrive.DriverView` is 1, finds the vehicle whose CARLA
/// `role_name` equals `simdrive.DriverView.RoleName` (default "hero"), attaches an
/// ASimDriveDriverView at its driver's seat and makes it the first player's view target.
/// When the vehicle disappears or the variable goes back to 0, the normal spectator view returns.
UCLASS()
class CARLA_API USimDriveDriverViewSubsystem : public UTickableWorldSubsystem
{
  GENERATED_BODY()

public:

  virtual bool ShouldCreateSubsystem(UObject *Outer) const override;
  virtual void Deinitialize() override;
  virtual void Tick(float DeltaTime) override;
  virtual TStatId GetStatId() const override;

  /// Driver's eye position relative to the vehicle actor (cm), from its CARLA bounding box.
  static FVector SeatLocation(const AActor &Vehicle);

private:

  AActor *FindEgoVehicle(const FString &RoleName) const;
  void Attach(AActor &Vehicle);
  void Release();

  /// Mixed-reality cabin (simdrive.Cabin): openings mask, mask material and hidden ego vehicle.
  void AttachCabin(AActor &Target, ASimDriveDriverView &NewView, APlayerController &Player);

  /// Hides the ego car from the driver and adds the mask post-process (shared by file and calibration).
  void SetupMask(AActor &Target, ASimDriveDriverView &NewView, APlayerController &Player);

  /// Hides or shows the ego car from the driver following simdrive.DriverView.HideEgo (only once the mask
  /// is set up); called again every tick so the variable can be changed live.
  void ApplyEgoVisibility(AActor &Target, APlayerController &Player);
  bool bMaskActive = false;
  int32 AppliedHideEgo = -1;

  /// Calibration mode (simdrive.Calib 1 / F8) and re-alignment with the marks (simdrive.Calib 2 / F10):
  /// starts or ends the in-headset calibrator.
  void UpdateCalibration();

  /// Once the headset tracks: finds the calibration's Meta spatial anchor and moves the cabin by
  /// however much the tracking space moved since calibrating (simdrive.Anchor 0 turns it off).
  void TryAnchorAlignment();
  void ApplyAnchor(bool bOk, const FTransform &AnchorNow, const FString &Why, bool bLive = false);
  /// Every second, reads the kept anchor's pose and re-aligns the cabin as soon as the headset's tracking
  /// space moves (a system recentre, a new boundary): otherwise the windows stay turned against the real
  /// glass until the next attach (12/9 demo: 17, 84 and 73 degrees within one session).
  void FollowAnchor(float DeltaTime);

  /// Without a headset calibration of the cockpit: once the headset tracks (and on F7), puts the real
  /// head on the virtual driver's eyes, facing forward. The runtime's tracking origin is usually the
  /// floor, so without this the driver floats a standing height above the seat.
  void TryRecenter();
  bool bRecentered = false;

  /// Meta's persistent passthrough (real cabin behind the mask), via reflection: no build dependency
  /// on the Meta XR plugin. Does nothing without it or without a headset.
  void StartPassthrough();
  void UpdateCabinDebug();

  TWeakObjectPtr<AActor> Vehicle;
  TWeakObjectPtr<ASimDriveDriverView> View;
  TWeakObjectPtr<class ASimDriveCabin> Cabin;
  TWeakObjectPtr<class ASimDriveCalibrator> Calibrator;
  /// F6: simulation menu in the headset (talks to the instructor panel).
  TWeakObjectPtr<class ASimDriveSimMenu> SimMenu;
  TWeakObjectPtr<class ASimDriveCalibrator> SimView;
  void UpdateSimMenu();
  bool bPassthroughStarted = false;
  bool bStereoRequested = false;
  bool bAnchorTried = false;
  int32 TrackedFrames = 0;
  /// runtime handle of the cabin's anchor while it is followed (0: none), its UUID, and whether the
  /// calibration file was already backed up in this attach before the first re-alignment
  uint64 AnchorHandle = 0;
  FString AnchorHandleUuid;
  float AnchorClock = 0.0f;
  bool bAnchorBackedUp = false;
  UPROPERTY()
  TObjectPtr<class UMaterialInstanceDynamic> MaskMaterial;

  /// In the headset, until there is a car to sit in: the company logo on a face-locked runtime layer
  /// (instead of the view from the map origin, usually under the ground). simdrive.Logo.
  void UpdateLogo(bool bWanted);
  /// Runs the lines of Saved/SimDrive/consola.txt as console commands (then deletes it).
  void RunConsoleFile(float DeltaTime);
  float ConsoleClock = 0.0f;
  UPROPERTY()
  TObjectPtr<AActor> LogoActor;
  UPROPERTY()
  TObjectPtr<class UStereoLayerComponent> LogoLayer;
  UPROPERTY()
  TArray<TObjectPtr<class UTexture2D>> LogoFrames;
  TArray<float> LogoDurations;
  int32 LogoLoopStart = INDEX_NONE;
  int32 LogoFrame = 0;
  float LogoClock = 0.0f;
  bool bLogoFailed = false;
};
