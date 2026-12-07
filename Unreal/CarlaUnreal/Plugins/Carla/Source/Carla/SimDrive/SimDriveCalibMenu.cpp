// SimDrive (Robix Technologies): 3D menu of the in-headset cockpit calibration.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveCalibMenu.h"

#include <util/ue-header-guard-begin.h>
#include "Styling/CoreStyle.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"
#include <util/ue-header-guard-end.h>

namespace
{
  const FLinearColor Panel(0.03f, 0.05f, 0.09f, 0.9f);
  const FLinearColor Accent(1.0f, 0.86f, 0.3f);
  const FLinearColor Done(0.45f, 0.9f, 0.5f);

  FSlateFontInfo Font(int32 Size)
  {
    return FCoreStyle::GetDefaultFontStyle("Regular", Size);
  }

  const FLinearColor ButtonIdle(0.12f, 0.14f, 0.18f, 1.0f);
  const FLinearColor ButtonHighlight(0.22f, 0.36f, 0.55f, 1.0f);

  /// IsHighlighted: the entry the joystick is on (lit like the sample's selected menu item).
  TSharedRef<SWidget> MenuButton(const FText &Label, const FLinearColor &Colour, TFunction<void()> Click,
      TFunction<bool()> IsHighlighted)
  {
    return SNew(SBox).Padding(FMargin(3.0f)).HeightOverride(48.0f)
      [
        SNew(SButton)
          .ButtonColorAndOpacity_Lambda([IsHighlighted]()
          {
            return FSlateColor(IsHighlighted && IsHighlighted() ? ButtonHighlight : ButtonIdle);
          })
          .HAlign(HAlign_Center).VAlign(VAlign_Center)
          .OnClicked_Lambda([Click]() { if (Click) { Click(); } return FReply::Handled(); })
          [
            SNew(STextBlock).Text(Label).Font(Font(20)).ColorAndOpacity(Colour)
          ]
      ];
  }
} // namespace

TSharedRef<SWidget> USimDriveCalibMenu::RebuildWidget()
{
  TSharedRef<SWidget> Root = SNew(SBorder)
    .BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
    .BorderBackgroundColor(Panel)
    .Padding(FMargin(16.0f))
    [
      SNew(SVerticalBox)
      + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 8)
        [
          SNew(STextBlock).Text(FText::FromString(TEXT("SIMDRIVE · Calibración de la cabina")))
            .Font(Font(24)).ColorAndOpacity(Accent)
        ]
      + SVerticalBox::Slot().AutoHeight()
        [
          SAssignNew(StepBox, SVerticalBox)
        ]
      + SVerticalBox::Slot().AutoHeight().Padding(0, 6, 0, 0)
        [
          SNew(SHorizontalBox)
          + SHorizontalBox::Slot().FillWidth(1.0f)
            [ MenuButton(FText::FromString(TEXT("Margen −")), FLinearColor::White, [this]() { Activate(Items.Num() + 0); },
                [this]() { return Highlight == Items.Num() + 0; }) ]
          + SHorizontalBox::Slot().FillWidth(1.0f)
            [ MenuButton(FText::FromString(TEXT("Margen +")), FLinearColor::White, [this]() { Activate(Items.Num() + 1); },
                [this]() { return Highlight == Items.Num() + 1; }) ]
        ]
      + SVerticalBox::Slot().AutoHeight()
        [ MenuButton(FText::FromString(TEXT("Terminar paso")), Accent, [this]() { Activate(Items.Num() + 2); },
            [this]() { return Highlight == Items.Num() + 2; }) ]
      + SVerticalBox::Slot().AutoHeight()
        [ MenuButton(FText::FromString(TEXT("Salir sin guardar")), FLinearColor(1.0f, 0.5f, 0.45f), [this]() { Activate(Items.Num() + 3); },
            [this]() { return Highlight == Items.Num() + 3; }) ]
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
          SNew(SBorder).BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
            .BorderBackgroundColor(FLinearColor(0.2f, 0.22f, 0.26f, 1.0f)).Padding(FMargin(8.0f, 6.0f))
            .HAlign(HAlign_Center)
            [
              SNew(STextBlock).Justification(ETextJustify::Center).Font(Font(15))
                .ColorAndOpacity(FLinearColor(0.9f, 0.9f, 0.9f))
                .Text(FText::FromString(TEXT("Joystick ↑↓: elegir · A: aceptar\nGatillo: punto en la punta · B: deshacer")))
            ]
        ]
    ];
  Rebuild();
  RebuildAnchors();
  return Root;
}

void USimDriveCalibMenu::SetState(const TArray<FItem> &Steps, int32 Current, const FString &Status)
{
  StatusLine = Status;
  bool bChanged = Steps.Num() != Items.Num() || Current != Active;
  for (int32 I = 0; !bChanged && I < Steps.Num(); ++I)
  {
    bChanged = Steps[I].Label != Items[I].Label || Steps[I].bDone != Items[I].bDone;
  }
  Items = Steps;
  Active = Current;
  if (bChanged)
  {
    Rebuild();
  }
}

int32 USimDriveCalibMenu::NumEntries() const
{
  return Items.Num() + 4;  // steps, margin -, margin +, finish step, leave
}

void USimDriveCalibMenu::MoveHighlight(int32 Delta)
{
  const int32 N = NumEntries();
  Highlight = ((Highlight + Delta) % N + N) % N;
}

void USimDriveCalibMenu::HighlightFinish()
{
  Highlight = Items.Num() + 2;
}

void USimDriveCalibMenu::Activate(int32 Entry)
{
  Highlight = Entry;
  const int32 N = Items.Num();
  if (Entry < N) { if (OnStep) { OnStep(Entry); } }
  else if (Entry == N + 0) { if (OnMargin) { OnMargin(-0.5); } }
  else if (Entry == N + 1) { if (OnMargin) { OnMargin(0.5); } }
  else if (Entry == N + 2) { if (OnFinishStep) { OnFinishStep(); } }
  else if (Entry == N + 3) { if (OnLeave) { OnLeave(); } }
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
  if (!StepBox.IsValid())
  {
    return;
  }
  StepBox->ClearChildren();
  // two columns of step buttons: ✔ done, ▶ active, ○ pending
  TSharedPtr<SHorizontalBox> Row;
  for (int32 I = 0; I < Items.Num(); ++I)
  {
    if (I % 2 == 0)
    {
      StepBox->AddSlot().AutoHeight()[SAssignNew(Row, SHorizontalBox)];
    }
    const FString Mark = I == Active ? TEXT("▶ ") : (Items[I].bDone ? TEXT("✔ ") : TEXT("○ "));
    const FLinearColor Colour = I == Active ? Accent : (Items[I].bDone ? Done : FLinearColor::White);
    Row->AddSlot().FillWidth(1.0f)
      [
        MenuButton(FText::FromString(Mark + Items[I].Label), Colour, [this, I]() { Activate(I); },
            [this, I]() { return Highlight == I; })
      ];
  }
  if (Items.Num() % 2 == 1 && Row.IsValid())
  {
    Row->AddSlot().FillWidth(1.0f)[SNullWidget::NullWidget];
  }
}
