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
/// Re-alignment mode (simdrive.Calib 2 or F10): only touch the three fixed marks again, in the same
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

  /// F6: the same menu on its simulation page, with the rows and actions of a simulation menu
  /// (no calibration, no cabin needed). B or "Cerrar" leaves (WantsToLeave).
  void BeginSim(ASimDriveDriverView &View, class ASimDriveSimMenu &Sim);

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

  /// Right controller's aim pose (tracking space), driven by UpdateAim: the tip that places points.
  UPROPERTY(VisibleAnywhere)
  TObjectPtr<USceneComponent> RightAim;

  /// Left controller's aim pose: the menu goes with it (driven with the left joystick and trigger).
  UPROPERTY(VisibleAnywhere)
  TObjectPtr<USceneComponent> LeftAim;

  /// A controller's aim pose (then grip) in tracking space, straight from the XR system (over Link the
  /// motion-controller component reports "not tracked"). False without a headset or tracking.
  static bool ControllerPose(UObject *Context, bool bRight, FTransform &OutPose, FString *OutSource = nullptr);

  /// Thumbstick to menu steps (OpenXR sends axes, not the direction keys). Only a clearly horizontal or
  /// vertical push counts (within ~30 degrees of the axis: a sideways push that drifts down is not
  /// "down"), one step when it passes 70 %, then again only after coming back near the centre or,
  /// held, every 0.2 s after 0.5 s. Writes -1/0/1 per axis, at most one of them (Y: up = -1).
  struct FStick
  {
    bool bCentred = true;
    float Held = 0.0f;
    int32 X = 0;
    int32 Y = 0;
  };
  static void StickSteps(const FVector2D &Stick, FStick &State, float DeltaSeconds, int32 &OutX, int32 &OutY);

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
  bool bSimPage = false;
  TWeakObjectPtr<class ASimDriveSimMenu> Sim;
  void TickSimPage();
  void ShowScreenMenuIfNoHeadset();
  TArray<FString> ProfileNames;
  int32 ProfileInUse = INDEX_NONE;
  int32 PendingDelete = INDEX_NONE;
  /// Name the calibration is saved under: a new configuration ("Cabina N") or the one being edited.
  FString NewProfileName;
  bool bLeftTracked = false;
  FStick MenuStick;
  /// Fine shift of the windows (and marks) since the page opened, in the car's axes (cm).
  FVector ShiftCm = FVector::ZeroVector;
  void ShiftWindows(int32 Axis, double DeltaCm);
  void OnMenu(int32 Row, int32 Action);
  void OnMenuSide(int32 Row, int32 Delta);
  /// Menu input shared by both pages (left joystick / trigger / X, keyboard arrows / Enter).
  void MenuInput();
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
