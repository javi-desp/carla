// SimDrive (Robix Technologies): the headset menus (cockpit configurations and calibration, F8;
// simulation, F2).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveCalibMenu.h"

#include <util/ue-header-guard-begin.h>
#include "Styling/CoreStyle.h"
#include "Styling/SlateTypes.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"
#include <util/ue-header-guard-end.h>

namespace
{
  const FLinearColor Panel(0.03f, 0.05f, 0.09f, 1.0f);
  const FLinearColor Accent(1.0f, 0.86f, 0.3f);
  const FLinearColor RowIdle(0.13f, 0.15f, 0.19f, 1.0f);
  /// Joystick's row / action: light blue with black text. Painted with a flat white brush tinted by
  /// this colour: the default button texture is grey and darkened the tint (seen in the Quest, 12/7).
  const FLinearColor RowHighlight(0.35f, 0.8f, 1.0f, 1.0f);
  /// The configuration in use: dark blue.
  const FLinearColor RowCurrent(0.02f, 0.12f, 0.55f, 1.0f);
  const FLinearColor ActionIdle(0.24f, 0.27f, 0.33f, 1.0f);

  FSlateFontInfo Font(int32 Size)
  {
    return FCoreStyle::GetDefaultFontStyle("Regular", Size);
  }

  const FSlateBrush *White()
  {
    return FCoreStyle::Get().GetBrush("WhiteBrush");
  }

  /// A clickable area with no look of its own (the row's border paints it).
  const FButtonStyle &Plain()
  {
    static const FButtonStyle Style = FButtonStyle()
        .SetNormal(FSlateNoResource()).SetHovered(FSlateNoResource()).SetPressed(FSlateNoResource())
        .SetDisabled(FSlateNoResource()).SetNormalPadding(FMargin(0.0f)).SetPressedPadding(FMargin(0.0f));
    return Style;
  }
} // namespace

TSharedRef<SWidget> USimDriveCalibMenu::RebuildWidget()
{
  TSharedRef<SWidget> Root = SNew(SBorder)
    .BorderImage(White())
    .BorderBackgroundColor(Panel)
    .Padding(FMargin(14.0f))
    [
      SNew(SVerticalBox)
      + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
        [
          SNew(STextBlock).Font(Font(23)).ColorAndOpacity(Accent)
            .Text_Lambda([this]() { return FText::FromString(Title); })
        ]
      + SVerticalBox::Slot().AutoHeight()
        [
          SAssignNew(RowBox, SVerticalBox)
        ]
      + SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
        [
          SNew(SHorizontalBox)
          + SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Bottom)
            [
              SNew(STextBlock).Text_Lambda([this]() { return FText::FromString(StatusLine); })
                .Font(Font(16)).ColorAndOpacity(FLinearColor(0.85f, 0.85f, 0.85f)).AutoWrapText(true)
            ]
          // corner: the coordinates of the anchors touched in this step (cm, tracking space)
          + SHorizontalBox::Slot().AutoWidth().HAlign(HAlign_Right).VAlign(VAlign_Bottom).Padding(12, 0, 0, 0)
            [
              SAssignNew(AnchorBox, SVerticalBox)
            ]
        ]
      // footer like Meta's anchors sample: how to drive the menu
      + SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
        [
          SNew(SBorder).BorderImage(White())
            .BorderBackgroundColor(FLinearColor(0.2f, 0.22f, 0.26f, 1.0f)).Padding(FMargin(8.0f, 5.0f))
            .HAlign(HAlign_Center)
            [
              SNew(STextBlock).Justification(ETextJustify::Center).Font(Font(14))
                .ColorAndOpacity(FLinearColor(0.92f, 0.92f, 0.92f))
                .Text_Lambda([this]() { return FText::FromString(Footer); })
            ]
        ]
    ];
  Rebuild();
  RebuildAnchors();
  return Root;
}

void USimDriveCalibMenu::SetPage(const FString &InTitle, const TArray<FRow> &InRows, const FString &Status, const FString &InFooter)
{
  StatusLine = Status;
  Footer = InFooter;
  const bool bChanged = InTitle != Title || InRows.Num() != Rows.Num() || !(InRows == Rows);
  if (InTitle != Title)
  {
    Highlight = 0;
    Action = 0;
  }
  Title = InTitle;
  Rows = InRows;
  Highlight = Rows.Num() > 0 ? FMath::Clamp(Highlight, 0, Rows.Num() - 1) : 0;
  if (Rows.IsValidIndex(Highlight))
  {
    Action = Rows[Highlight].Actions.Num() > 0 ? FMath::Clamp(Action, 0, Rows[Highlight].Actions.Num() - 1) : 0;
  }
  if (bChanged)
  {
    Rebuild();
  }
}

void USimDriveCalibMenu::SetHighlight(int32 Row, int32 InAction)
{
  Highlight = Rows.Num() > 0 ? FMath::Clamp(Row, 0, Rows.Num() - 1) : 0;
  Action = InAction;
}

void USimDriveCalibMenu::Move(int32 Delta)
{
  const int32 N = Rows.Num();
  if (N == 0)
  {
    return;
  }
  Highlight = ((Highlight + Delta) % N + N) % N;
  Action = 0;
}

bool USimDriveCalibMenu::Side(int32 Delta)
{
  if (!Rows.IsValidIndex(Highlight) || Rows[Highlight].Actions.Num() == 0)
  {
    return false;
  }
  const int32 N = Rows[Highlight].Actions.Num();
  Action = ((Action + Delta) % N + N) % N;
  return true;
}

void USimDriveCalibMenu::ActivateHighlight()
{
  if (Rows.IsValidIndex(Highlight) && OnActivate)
  {
    OnActivate(Highlight, Action);
  }
}

void USimDriveCalibMenu::SetAnchors(const TArray<FAnchorLine> &Lines)
{
  bool bChanged = Lines.Num() != Anchors.Num();
  for (int32 I = 0; !bChanged && I < Lines.Num(); ++I)
  {
    bChanged = Lines[I].Text != Anchors[I].Text;
  }
  Anchors = Lines;
  if (bChanged)
  {
    RebuildAnchors();
  }
}

void USimDriveCalibMenu::RebuildAnchors()
{
  if (!AnchorBox.IsValid())
  {
    return;
  }
  AnchorBox->ClearChildren();
  for (const FAnchorLine &L : Anchors)
  {
    AnchorBox->AddSlot().AutoHeight().HAlign(HAlign_Right)
      [
        SNew(STextBlock).Text(FText::FromString(L.Text)).Font(Font(14)).ColorAndOpacity(L.Colour)
      ];
  }
}

void USimDriveCalibMenu::Rebuild()
{
  if (!RowBox.IsValid())
  {
    return;
  }
  RowBox->ClearChildren();
  for (int32 R = 0; R < Rows.Num(); ++R)
  {
    const FRow &Row = Rows[R];
    const bool bHasActions = Row.Actions.Num() > 0;
    // whole row lit only when it has no actions (on rows with actions the chosen action is lit)
    auto RowLit = [this, R, bHasActions]() { return Highlight == R && !bHasActions; };
    TSharedRef<SHorizontalBox> Line = SNew(SHorizontalBox)
      + SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center)
        [
          SNew(SButton).ButtonStyle(&Plain()).VAlign(VAlign_Center)
            .OnClicked_Lambda([this, R]() { Highlight = R; Action = 0; if (OnActivate) { OnActivate(R, 0); } return FReply::Handled(); })
            [
              SNew(STextBlock).Text(FText::FromString(Row.Label)).Font(Font(19))
                .ColorAndOpacity_Lambda([RowLit, Colour = Row.Colour]() { return FSlateColor(RowLit() ? FLinearColor::Black : Colour); })
            ]
        ];
    if (!Row.Value.IsEmpty())
    {
      Line->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(8, 0, 4, 0)
        [
          SNew(STextBlock).Text(FText::FromString(TEXT("◀ ") + Row.Value + TEXT(" ▶"))).Font(Font(19))
            .ColorAndOpacity_Lambda([RowLit]() { return FSlateColor(RowLit() ? FLinearColor::Black : Accent); })
        ];
    }
    for (int32 A = 0; A < Row.Actions.Num(); ++A)
    {
      auto ActionLit = [this, R, A]() { return Highlight == R && Action == A; };
      Line->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(4, 0, 0, 0)
        [
          SNew(SBorder).BorderImage(White()).Padding(FMargin(10.0f, 4.0f))
            .BorderBackgroundColor_Lambda([ActionLit]() { return FSlateColor(ActionLit() ? RowHighlight : ActionIdle); })
            [
              SNew(SButton).ButtonStyle(&Plain())
                .OnClicked_Lambda([this, R, A]() { Highlight = R; Action = A; if (OnActivate) { OnActivate(R, A); } return FReply::Handled(); })
                [
                  SNew(STextBlock).Text(FText::FromString(Row.Actions[A])).Font(Font(17))
                    .ColorAndOpacity_Lambda([ActionLit]() { return FSlateColor(ActionLit() ? FLinearColor::Black : FLinearColor::White); })
                ]
            ]
        ];
    }
    RowBox->AddSlot().AutoHeight().Padding(0, 2)
      [
        SNew(SBox).HeightOverride(42.0f)
        [
          SNew(SBorder).BorderImage(White()).Padding(FMargin(10.0f, 2.0f)).VAlign(VAlign_Center)
            .BorderBackgroundColor_Lambda([RowLit, bCurrent = Row.bCurrent]()
            {
              return FSlateColor(RowLit() ? RowHighlight : (bCurrent ? RowCurrent : RowIdle));
            })
            [
              Line
            ]
        ]
      ];
  }
}
