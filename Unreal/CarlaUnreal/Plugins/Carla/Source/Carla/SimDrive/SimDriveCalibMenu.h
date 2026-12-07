// SimDrive (Robix Technologies): the headset menus (cockpit configurations and calibration, F8;
// simulation, F2).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Blueprint/UserWidget.h"
#include <util/ue-header-guard-end.h>

#include "SimDriveCalibMenu.generated.h"

/// Floating panel (a WidgetComponent that goes with the left controller, or flat on the screen), built
/// in Slate from C++ with no editor asset. A page is a title, a list of rows, a status line and a help
/// footer. A row has a label, an optional value (changed with the joystick left/right) and optional
/// action buttons (chosen with left/right). The joystick's row is light blue with black text (on rows
/// with actions, the chosen action); a row marked current is dark blue. A runs the row (OnActivate).
UCLASS(NotBlueprintable)
class CARLA_API USimDriveCalibMenu : public UUserWidget
{
  GENERATED_BODY()

public:

  struct FRow
  {
    FString Label;
    FString Value;
    FLinearColor Colour = FLinearColor::White;
    bool bCurrent = false;
    TArray<FString> Actions;

    bool operator==(const FRow &O) const
    {
      return Label == O.Label && Value == O.Value && Colour == O.Colour && bCurrent == O.bCurrent && Actions == O.Actions;
    }
  };

  void SetPage(const FString &Title, const TArray<FRow> &Rows, const FString &Status, const FString &Footer);

  /// Touched points ("Ancla A  x y z"), one coloured line each, in the panel's bottom-right corner.
  struct FAnchorLine
  {
    FString Text;
    FLinearColor Colour;
  };
  void SetAnchors(const TArray<FAnchorLine> &Lines);

  int32 GetHighlight() const { return Highlight; }
  int32 GetAction() const { return Action; }
  void SetHighlight(int32 Row, int32 InAction = 0);
  /// Up/down through the rows (wraps).
  void Move(int32 Delta);
  /// Left/right: changes the chosen action on a row with actions (true). False when the row has no
  /// actions: the caller changes the row's value.
  bool Side(int32 Delta);
  void ActivateHighlight();

  /// A on a row (or a click of the ray): the row and, on rows with actions, which one.
  TFunction<void(int32 Row, int32 Action)> OnActivate;

protected:

  virtual TSharedRef<SWidget> RebuildWidget() override;

private:

  void Rebuild();
  void RebuildAnchors();

  FString Title;
  TArray<FRow> Rows;
  FString StatusLine;
  FString Footer;
  int32 Highlight = 0;
  int32 Action = 0;
  TSharedPtr<class SVerticalBox> RowBox;
  TArray<FAnchorLine> Anchors;
  TSharedPtr<class SVerticalBox> AnchorBox;
};
