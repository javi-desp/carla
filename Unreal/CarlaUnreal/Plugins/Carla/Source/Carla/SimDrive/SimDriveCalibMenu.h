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

/// Floating panel (shown by a WidgetComponent, clicked with the controller's ray): one button per
/// calibration step with its state, margin -/+ and leave. Built in Slate from C++, no editor asset.
/// The calibrator fills it with SetState and hears the clicks through the callbacks.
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

  /// Steps (in order) and which one is active; Status is a line under the buttons.
  void SetState(const TArray<FItem> &Steps, int32 Current, const FString &Status);

  /// Touched points ("Ancla A  x y z"), one coloured line each, in the panel's bottom-right corner.
  struct FAnchorLine
  {
    FString Text;
    FLinearColor Colour;
  };
  void SetAnchors(const TArray<FAnchorLine> &Lines);

  /// Joystick navigation (Meta anchors sample style): entries are the steps, then margin -, margin +,
  /// finish step and leave. Activate runs an entry (also what a ray click does).
  int32 NumEntries() const;
  void MoveHighlight(int32 Delta);
  void HighlightFinish();
  void ActivateHighlight() { Activate(Highlight); }
  void Activate(int32 Entry);

  TFunction<void(int32 Step)> OnStep;
  TFunction<void(double DeltaCm)> OnMargin;
  TFunction<void()> OnFinishStep;
  TFunction<void()> OnLeave;

protected:

  virtual TSharedRef<SWidget> RebuildWidget() override;

private:

  void Rebuild();
  void RebuildAnchors();

  TArray<FItem> Items;
  int32 Active = 0;
  FString StatusLine;
  int32 Highlight = 0;
  TSharedPtr<class SVerticalBox> StepBox;
  TArray<FAnchorLine> Anchors;
  TSharedPtr<class SVerticalBox> AnchorBox;
};
