// SimDrive (Robix Technologies): 3D menu of the in-headset cockpit calibration.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Blueprint/UserWidget.h"
#include <util/ue-header-guard-end.h>

#include "SimDriveCalibMenu.generated.h"

/// Floating panel (shown by a WidgetComponent that goes with the right controller): built in Slate from
/// C++, no editor asset. Two pages:
/// - Configurations (first): the saved cockpit calibrations, the one in use in dark blue, "new" and leave.
/// - Calibration: one button per step with its state, margin -/+, finish step and leave.
/// The joystick moves a light-blue highlight (black text) and A runs it; the calibrator fills the page
/// with SetProfiles / SetState and hears the choices through the callbacks.
UCLASS(NotBlueprintable)
class CARLA_API USimDriveCalibMenu : public UUserWidget
{
  GENERATED_BODY()

public:

  struct FItem
  {
    FString Label;
    bool bDone = false;
  };

  /// Calibration page: steps (in order) and which one is active; Status is a line under the buttons.
  void SetState(const TArray<FItem> &Steps, int32 Current, const FString &Status);

  /// Configurations page: saved calibrations by name and the one in use (INDEX_NONE: none).
  void SetProfiles(const TArray<FString> &Names, int32 InUse, const FString &Status);

  bool IsProfilesPage() const { return bProfiles; }

  /// Configuration under the highlight (INDEX_NONE if the highlight is on "new" or "leave").
  int32 HighlightedProfile() const { return bProfiles && Highlight < Profiles.Num() ? Highlight : INDEX_NONE; }

  /// Touched points ("Ancla A  x y z"), one coloured line each, in the panel's bottom-right corner.
  struct FAnchorLine
  {
    FString Text;
    FLinearColor Colour;
  };
  void SetAnchors(const TArray<FAnchorLine> &Lines);

  /// Joystick navigation (Meta anchors sample style). Calibration page: the steps, then margin -,
  /// margin +, finish step and leave. Configurations page: the configurations, new, leave.
  /// Activate runs an entry (also what a ray click does).
  int32 NumEntries() const;
  void MoveHighlight(int32 Delta);
  void HighlightFinish();
  void SetHighlight(int32 Entry) { Highlight = Entry; }
  void ActivateHighlight() { Activate(Highlight); }
  void Activate(int32 Entry);

  TFunction<void(int32 Step)> OnStep;
  TFunction<void(double DeltaCm)> OnMargin;
  TFunction<void()> OnFinishStep;
  TFunction<void()> OnLeave;
  TFunction<void(int32 Profile)> OnProfile;
  TFunction<void()> OnNewProfile;

protected:

  virtual TSharedRef<SWidget> RebuildWidget() override;

private:

  void Rebuild();
  void RebuildAnchors();

  TArray<FItem> Items;
  int32 Active = 0;
  FString StatusLine;
  int32 Highlight = 0;
  bool bProfiles = false;
  TArray<FString> Profiles;
  int32 ProfileInUse = INDEX_NONE;
  TSharedPtr<class SVerticalBox> StepBox;
  TArray<FAnchorLine> Anchors;
  TSharedPtr<class SVerticalBox> AnchorBox;
};
