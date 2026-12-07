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

  TSharedRef<SWidget> MenuButton(const FText &Label, const FLinearColor &Colour, TFunction<void()> Click)
  {
    return SNew(SBox).Padding(FMargin(4.0f)).HeightOverride(56.0f)
      [
        SNew(SButton)
          .ButtonColorAndOpacity(FLinearColor(0.12f, 0.14f, 0.18f, 1.0f))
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
      + SVerticalBox::Slot().AutoHeight().Padding(0, 8, 0, 0)
        [
          SNew(SHorizontalBox)
          + SHorizontalBox::Slot().FillWidth(1.0f)
            [ MenuButton(FText::FromString(TEXT("Margen −")), FLinearColor::White, [this]() { if (OnMargin) { OnMargin(-0.5); } }) ]
          + SHorizontalBox::Slot().FillWidth(1.0f)
            [ MenuButton(FText::FromString(TEXT("Margen +")), FLinearColor::White, [this]() { if (OnMargin) { OnMargin(0.5); } }) ]
        ]
      + SVerticalBox::Slot().AutoHeight()
        [
          SNew(SHorizontalBox)
          + SHorizontalBox::Slot().FillWidth(1.0f)
            [ MenuButton(FText::FromString(TEXT("Terminar paso (A)")), Accent, [this]() { if (OnFinishStep) { OnFinishStep(); } }) ]
          + SHorizontalBox::Slot().FillWidth(1.0f)
            [ MenuButton(FText::FromString(TEXT("Salir sin guardar")), FLinearColor(1.0f, 0.5f, 0.45f), [this]() { if (OnLeave) { OnLeave(); } }) ]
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
        MenuButton(FText::FromString(Mark + Items[I].Label), Colour, [this, I]() { if (OnStep) { OnStep(I); } })
      ];
  }
  if (Items.Num() % 2 == 1 && Row.IsValid())
  {
    Row->AddSlot().FillWidth(1.0f)[SNullWidget::NullWidget];
  }
}
