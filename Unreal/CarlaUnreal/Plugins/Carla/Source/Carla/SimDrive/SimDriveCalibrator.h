// SimDrive (Robix Technologies): in-headset calibration of the real cockpit's windows.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include <util/ue-header-guard-end.h>

#include "Carla/SimDrive/SimDriveCalibration.h"

#include "SimDriveCalibrator.generated.h"

class UMotionControllerComponent;
class UTextRenderComponent;
class UStaticMeshComponent;
class UStaticMesh;
class UWidgetComponent;
class UWidgetInteractionComponent;
class USimDriveCalibMenu;
class ASimDriveCabin;
class ASimDriveDriverView;

/// Calibration mode (simdrive.Calib 1 or F8): the driver touches the corners of each window with the
/// right controller; each finished window shows the simulation through it at once. Then the reference
/// eye (sit normally), three fixed marks, and save to Saved/SimDrive/cabina.json. Saving also leaves a
/// Meta spatial anchor in the headset (SimDriveAnchor) that re-aligns the cabin on later starts.
///
/// Re-alignment mode (simdrive.Calib 2 or F9): only touch the three fixed marks again, in the same
/// order; the whole calibration moves onto them and is saved (after a tracking reset, without anchor).
///
/// Controls (Quest controllers / keyboard):
///   trigger / Space      add a point at the controller tip (keyboard: 60 cm in front of the view)
///   B / Backspace        undo the last point
///   A / Enter            finish the step (window, eye, marks, save)
///   X / PageDown         next step (skip)        Y / PageUp     previous step
///   right stick / + -    margin of the openings  (±0.5 cm)
///
/// Attached to the driver view's root, i.e. the tracking origin: every point is in tracking space.
UCLASS(NotPlaceable)
class CARLA_API ASimDriveCalibrator : public AActor
{
  GENERATED_BODY()

public:

  ASimDriveCalibrator(const FObjectInitializer &ObjectInitializer);

  void Begin(ASimDriveDriverView &View, ASimDriveCabin &Cabin, const FSimDriveCalibration &Start, bool bRealign = false);

  virtual void Tick(float DeltaSeconds) override;

  virtual void EndPlay(const EEndPlayReason::Type Reason) override;

  /// Saved to disk in the last "save" step (the owner reloads the cabin and ends the mode).
  bool IsFinished() const { return bFinished; }

  /// "Salir sin guardar" pressed in the menu.
  bool WantsToLeave() const { return bLeft; }

  const FSimDriveCalibration &GetCalibration() const { return Calib; }

  UPROPERTY(VisibleAnywhere)
  TObjectPtr<UMotionControllerComponent> RightHand;

  UPROPERTY(VisibleAnywhere)
  TObjectPtr<UMotionControllerComponent> LeftHand;

  UPROPERTY(VisibleAnywhere)
  TObjectPtr<UTextRenderComponent> Text;

  /// 3D menu beside the instructions, clicked with the right controller's ray (trigger).
  UPROPERTY(VisibleAnywhere)
  TObjectPtr<UWidgetComponent> Menu;

  UPROPERTY(VisibleAnywhere)
  TObjectPtr<UWidgetInteractionComponent> Pointer;

  /// Right controller's aim pose (tracking space), driven by UpdateAim.
  UPROPERTY(VisibleAnywhere)
  TObjectPtr<USceneComponent> RightAim;

  /// Visible ray from the right controller (the pointer's debug line is hidden by the passthrough mask).
  UPROPERTY(VisibleAnywhere)
  TObjectPtr<UStaticMeshComponent> Beam;

private:

  void UpdateBeam();

  /// Configurations page (first page of F8): saved cockpit calibrations, use / new / delete.
  void RefreshProfiles();
  void UseProfile(int32 Index);
  void DeleteProfile(int32 Index);
  void StartSteps(bool bNew);
  void TickProfilesPage();
  static void SetCabinPath(const FString &Path);
  bool bProfilesPage = false;
  TArray<FString> ProfileNames;
  int32 ProfileInUse = INDEX_NONE;
  int32 PendingDelete = INDEX_NONE;
  /// Set when the calibration started from "new configuration": saved under this name.
  FString NewProfileName;
  void UpdateAim(float DeltaSeconds);
  void UpdateTipAxes();
  void PlaceMenu();
  void UpdateMenuLayer();
  UPROPERTY()
  TObjectPtr<class UStereoLayerComponent> MenuLayer;
  UPROPERTY()
  TArray<TObjectPtr<UStaticMeshComponent>> TipAxes;
  UPROPERTY()
  TObjectPtr<UStaticMeshComponent> TipDot;
  bool StickCentred = true;
  bool bAimTracked = false;
  float AimLogClock = 0.0f;
  FString AimSource;

  enum class EStep : uint8 { Window, Eye, Marks, Save, Realign };

  struct FStep
  {
    EStep Kind;
    FString Name;
  };

  bool Pressed(const TArray<FName> &Keys) const;
  FVector PointerTip() const;
  FVector HeadPosition() const;
  void AddPoint();
  void Finish();
  void GoTo(int32 Index);
  void UpdateText();
  void PlaceText(bool bForce);
  void UpdateMarkers();
  void Preview();
  /// Leaves a Meta spatial anchor in the headset and writes its UUID and pose into the saved file.
  void SaveAnchor(const FString &Path);
  /// Menu: buttons and status from the current state; true while the ray points at it.
  void UpdateMenu();
  void UpdateMenuWidget(USimDriveCalibMenu &Widget);
  bool PointingAtMenu() const;

  TWeakObjectPtr<ASimDriveDriverView> View;
  TWeakObjectPtr<ASimDriveCabin> Cabin;
  TArray<FStep> Steps;
  int32 Current = 0;
  TArray<FVector> Points;
  FSimDriveCalibration Calib;
  FString Message;
  bool bFinished = false;
  /// The user left from the menu without saving (the owner ends the mode).
  bool bLeft = false;
  bool bMenuPress = false;
  /// Fresh calibration: the reference eye is (re)taken from the real head once VR is on and tracking.
  bool bEyeFromHead = false;
  int32 TrackedFrames = 0;

  UPROPERTY()
  TArray<TObjectPtr<UStaticMeshComponent>> Markers;

  UPROPERTY()
  TObjectPtr<UStaticMesh> SphereMesh;

  /// "Ancla A" and its coordinates beside each touched point, in the point's colour.
  UPROPERTY()
  TArray<TObjectPtr<UTextRenderComponent>> Labels;

  /// Unlit emissive material (Color parameter) for the coloured points and the ray.
  UPROPERTY()
  TObjectPtr<class UMaterialInterface> EmissiveMaterial;

  void TurnLabels();

  /// simdrive.Calib.MenuOnScreen: the same menu flat on the screen (monitor check).
  UPROPERTY()
  TObjectPtr<USimDriveCalibMenu> ScreenMenu;
};
