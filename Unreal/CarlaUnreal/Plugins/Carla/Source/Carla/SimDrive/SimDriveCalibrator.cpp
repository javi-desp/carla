// SimDrive (Robix Technologies): in-headset calibration of the real cockpit's windows.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveCalibrator.h"
#include "Carla/SimDrive/SimDriveAnchor.h"
#include "Carla/SimDrive/SimDriveCabin.h"
#include "Carla/SimDrive/SimDriveCalibMenu.h"
#include "Carla/SimDrive/SimDriveDriverView.h"
#include "Carla/SimDrive/SimDriveSimMenu.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/StereoLayerComponent.h"
#include "Components/TextRenderComponent.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "InputCoreTypes.h"
#include "HeadMountedDisplayTypes.h"
#include "IXRTrackingSystem.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "UObject/ConstructorHelpers.h"
#include "Components/WidgetComponent.h"
#include "Components/WidgetInteractionComponent.h"
#include "Engine/TextureRenderTarget2D.h"
#include "MotionControllerComponent.h"
#include <util/ue-header-guard-end.h>

namespace
{
  TAutoConsoleVariable<FString> CVarCalibWindows(
      TEXT("simdrive.Calib.Windows"), TEXT("delantera,izquierda,derecha,trasera"),
      TEXT("Windows to calibrate, in order (comma separated names)."));

  TAutoConsoleVariable<float> CVarMenuBrightness(
      TEXT("simdrive.Calib.MenuBrightness"), 800.0f,  // chosen in the Quest over Link, 12/7
      TEXT("Brightness of the 3D calibration menu: the panel goes through the scene's exposure, which in daylight ")
      TEXT("makes an unlit panel dark (1 = as drawn)."));

  TAutoConsoleVariable<float> CVarPointBrightness(
      TEXT("simdrive.Calib.PointBrightness"), 300.0f,
      TEXT("Brightness of the coloured points, the tip dot and axes and the ray (emissive, also darkened by the exposure)."));

  TAutoConsoleVariable<int32> CVarRay(
      TEXT("simdrive.Calib.Ray"), 0,
      TEXT("1: draw the 1.5 m ray from the right controller (by default only the tip dot and its axes)."));

  TAutoConsoleVariable<int32> CVarMenuOnController(
      TEXT("simdrive.Calib.MenuOnController"), 1,
      TEXT("1: the calibration menu goes with the right controller (joystick + A). 0: beside the instructions."));

  TAutoConsoleVariable<int32> CVarMenuLayer(
      TEXT("simdrive.Calib.MenuLayer"), 0,
      TEXT("1: in the headset the menu is a stereo layer composited by the runtime (sharp, its own ")
      TEXT("brightness, not touched by the exposure or the passthrough mask). 0: the 3D widget."));

  TAutoConsoleVariable<int32> CVarMenuLayerFlip(
      TEXT("simdrive.Calib.MenuLayerFlip"), 1,
      TEXT("1: turn the stereo-layer quad 180 degrees to face the driver (0 if the menu shows mirrored or from behind)."));

  TAutoConsoleVariable<int32> CVarMenuOnScreen(
      TEXT("simdrive.Calib.MenuOnScreen"), 0,
      TEXT("1: also show the calibration menu flat on the screen (to check it on a monitor)."));

  TAutoConsoleVariable<FString> CVarCalibTip(
      TEXT("simdrive.Calib.Tip"), TEXT("4,0,0"),
      TEXT("Controller tip offset in the controller's aim frame (cm, x forward)."));

  FVector ParseVector(const FString &Text, const FVector &Default)
  {
    TArray<FString> Parts;
    Text.ParseIntoArray(Parts, TEXT(","));
    if (Parts.Num() != 3)
    {
      return Default;
    }
    return FVector(FCString::Atod(*Parts[0]), FCString::Atod(*Parts[1]), FCString::Atod(*Parts[2]));
  }

  /// Visible through the mixed-reality mask: the mask shows the scene only where stencil == 1.
  void ShowThroughMask(UPrimitiveComponent *Primitive)
  {
    Primitive->SetRenderCustomDepth(true);
    Primitive->SetCustomDepthStencilValue(1);
    Primitive->SetCastShadow(false);
    Primitive->SetCollisionEnabled(ECollisionEnabled::NoCollision);
  }
} // namespace

ASimDriveCalibrator::ASimDriveCalibrator(const FObjectInitializer &ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = true;
  RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("TrackingOrigin"));
  RightHand = CreateDefaultSubobject<UMotionControllerComponent>(TEXT("RightHand"));
  RightHand->SetupAttachment(RootComponent);
  RightHand->SetTrackingMotionSource(FName(TEXT("RightAim")));
  LeftHand = CreateDefaultSubobject<UMotionControllerComponent>(TEXT("LeftHand"));
  LeftHand->SetupAttachment(RootComponent);
  LeftHand->SetTrackingMotionSource(FName(TEXT("LeftAim")));
  // the right controller's aim, set every frame from the XR system (UpdateAim): over Link the
  // motion-controller component reported "not tracked", so the ray stayed hidden and points fell back
  // to 60 cm in front of the head whatever the hand did (12/7)
  RightAim = CreateDefaultSubobject<USceneComponent>(TEXT("RightAim"));
  RightAim->SetupAttachment(RootComponent);
  LeftAim = CreateDefaultSubobject<USceneComponent>(TEXT("LeftAim"));
  LeftAim->SetupAttachment(RootComponent);
  Text = CreateDefaultSubobject<UTextRenderComponent>(TEXT("Instructions"));
  Text->SetupAttachment(RootComponent);
  Text->SetHorizontalAlignment(EHTA_Center);
  Text->SetVerticalAlignment(EVRTA_TextCenter);
  Text->SetWorldSize(1.6f);
  Text->SetTextRenderColor(FColor(255, 230, 80));
  ShowThroughMask(Text);
  // the menu hangs beside the instructions and turns with them; 640x520 px at 0.05 cm/px = 32x26 cm
  Menu = CreateDefaultSubobject<UWidgetComponent>(TEXT("Menu"));
  Menu->SetupAttachment(Text);
  Menu->SetWidgetSpace(EWidgetSpace::World);
  Menu->SetDrawSize(FVector2D(640.0, 820.0));  // 12 rows on the calibration page + the coordinates corner
  Menu->SetRelativeScale3D(FVector(0.05));
  Menu->SetRelativeLocation(FVector(0.0, 36.0, -4.0));
  // opaque: a translucent panel does not write the custom-depth stencil, so the passthrough mask let
  // the real room show through the text (seen on the Quest over Link, 12/7)
  Menu->SetBlendMode(EWidgetBlendMode::Opaque);
  Menu->SetWidgetClass(USimDriveCalibMenu::StaticClass());
  Menu->SetTickWhenOffscreen(true);  // keep drawing the render target while only the stereo layer shows it
  Menu->SetTwoSided(false);
  Menu->SetRenderCustomDepth(true);  // visible through the mixed-reality mask (stencil 1)
  Menu->SetCustomDepthStencilValue(1);
  Menu->SetCastShadow(false);
  Menu->SetCollisionEnabled(ECollisionEnabled::QueryOnly);  // the ray traces against it
  // the menu as the headset sees it: the widget's render target on a runtime quad layer, in
  // tracking space (the calibrator hangs from the tracking origin)
  MenuLayer = CreateDefaultSubobject<UStereoLayerComponent>(TEXT("MenuLayer"));
  MenuLayer->SetupAttachment(RootComponent);
  MenuLayer->bLiveTexture = true;
  MenuLayer->SetPriority(10);
  MenuLayer->SetVisibility(false);
  if (FProperty *Type = UStereoLayerComponent::StaticClass()->FindPropertyByName(TEXT("StereoLayerType")))
  {
    *Type->ContainerPtrToValuePtr<uint8>(MenuLayer) = static_cast<uint8>(SLT_TrackerLocked);
  }
  Pointer = CreateDefaultSubobject<UWidgetInteractionComponent>(TEXT("Pointer"));
  Pointer->SetupAttachment(RightAim);
  Pointer->InteractionDistance = 300.0f;
  Pointer->bShowDebug = false;  // debug lines do not pass the passthrough mask: the Beam mesh draws the ray
  static ConstructorHelpers::FObjectFinder<UStaticMesh> Sphere(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
  SphereMesh = Sphere.Object;
  // the ray: an engine cylinder (100 cm tall along Z, 100 cm wide) laid along the controller's aim (X)
  static ConstructorHelpers::FObjectFinder<UStaticMesh> Cylinder(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
  // opaque unlit with a Color parameter (unreal/create_unlit_material.py): a translucent material does
  // not write the custom stencil, so the passthrough covered the points outside the windows (12/7)
  static ConstructorHelpers::FObjectFinder<UMaterialInterface> Unlit(TEXT("/Game/SimDrive/M_SimDrive_Unlit.M_SimDrive_Unlit"));
  static ConstructorHelpers::FObjectFinder<UMaterialInterface> Emissive(TEXT("/Engine/EngineMaterials/EmissiveMeshMaterial.EmissiveMeshMaterial"));
  Beam = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Beam"));
  Beam->SetupAttachment(RightAim);
  Beam->SetStaticMesh(Cylinder.Object);
  EmissiveMaterial = Unlit.Object != nullptr ? Unlit.Object : Emissive.Object;
  // three axes at the controller tip (red forward, green right, blue up), like Meta's anchors sample:
  // where the next point goes and how the controller is turned
  const TCHAR *AxisNames[] = {TEXT("TipAxisX"), TEXT("TipAxisY"), TEXT("TipAxisZ")};
  TipDot = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("TipDot"));
  TipDot->SetupAttachment(RightAim);
  TipDot->SetStaticMesh(Sphere.Object);
  TipDot->SetRelativeScale3D(FVector(0.015));  // 1.5 cm: exactly where the point goes
  ShowThroughMask(TipDot);
  for (int32 A = 0; A < 3; ++A)
  {
    UStaticMeshComponent *Axis = CreateDefaultSubobject<UStaticMeshComponent>(AxisNames[A]);
    Axis->SetupAttachment(RightAim);
    Axis->SetStaticMesh(Cylinder.Object);
    ShowThroughMask(Axis);
    TipAxes.Add(Axis);
  }
  Beam->SetRelativeRotation(FRotator(-90.0, 0.0, 0.0));
  ShowThroughMask(Beam);
}

namespace
{
  /// Colour of the I-th touched point (A red, B green, C blue, ...), also its label and corner line.
  FLinearColor AnchorColour(int32 I)
  {
    static const FLinearColor Palette[] = {
      FLinearColor(1.0f, 0.0f, 0.0f), FLinearColor(0.0f, 1.0f, 0.0f), FLinearColor(0.0f, 0.25f, 1.0f),
      FLinearColor(1.0f, 0.85f, 0.0f), FLinearColor(1.0f, 0.0f, 1.0f), FLinearColor(0.0f, 1.0f, 1.0f),
      FLinearColor(1.0f, 0.4f, 0.0f), FLinearColor(0.6f, 0.0f, 1.0f)};
    return Palette[I % UE_ARRAY_COUNT(Palette)];
  }

  FString AnchorName(int32 I)
  {
    FString Name = FString::Chr(TCHAR('A' + I % 26));
    return I < 26 ? Name : Name + FString::FromInt(I / 26);
  }

  FString AnchorCoords(const FVector &P)
  {
    return FString::Printf(TEXT("x %.1f  y %.1f  z %.1f cm"), P.X, P.Y, P.Z);
  }

  /// Emissive tint: the scene's exposure darkens unlit things just like the menu, so the same knob.
  void Tint(UStaticMeshComponent *Mesh, UMaterialInterface *Base, const FLinearColor &Colour, float Brightness)
  {
    if (Base == nullptr)
    {
      return;
    }
    UMaterialInstanceDynamic *Mid = Cast<UMaterialInstanceDynamic>(Mesh->GetMaterial(0));
    if (Mid == nullptr || Mid->Parent != Base)
    {
      Mid = UMaterialInstanceDynamic::Create(Base, Mesh);
      Mesh->SetMaterial(0, Mid);
    }
    Mid->SetVectorParameterValue(TEXT("Color"), Colour * Brightness);
  }
} // namespace

void ASimDriveCalibrator::Begin(ASimDriveDriverView &InView, ASimDriveCabin &InCabin, const FSimDriveCalibration &Start, bool bRealign)
{
  View = &InView;
  Cabin = &InCabin;
  AttachToActor(&InView, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
  Calib = Start;
  if (bRealign && Calib.IsStage() && Calib.Marks.Num() == 3)
  {
    // only the three marks, touched again: the saved calibration moves onto them
    Steps.Reset();
    Steps.Add({EStep::Realign, TEXT("marcas")});
    GoTo(0);
    UE_LOG(LogCarla, Log, TEXT("SimDrive calib: re-alignment with the 3 marks started"));
    return;
  }
  // first the saved configurations: use one, edit one, delete one or create one (StartSteps)
  bProfilesPage = true;
  NewProfileName.Reset();
  RefreshProfiles();
  if (CVarMenuOnScreen.GetValueOnGameThread() != 0)
  {
    if (APlayerController *Player = GetWorld()->GetFirstPlayerController())
    {
      if (USimDriveCalibMenu *Flat = CreateWidget<USimDriveCalibMenu>(Player, USimDriveCalibMenu::StaticClass()))
      {
        Flat->AddToViewport(10);
        Flat->SetPositionInViewport(FVector2D(20.0, 60.0));
        Flat->SetDesiredSizeInViewport(FVector2D(640.0, 520.0));
        ScreenMenu = Flat;
      }
    }
  }
  PlaceText(true);
  UE_LOG(LogCarla, Log, TEXT("SimDrive calib: configurations page (%d saved, in use '%s')"),
      ProfileNames.Num(), *FSimDriveCalibration::ActiveProfile());
}

void ASimDriveCalibrator::BeginSim(ASimDriveDriverView &InView, ASimDriveSimMenu &InSim)
{
  View = &InView;
  AttachToActor(&InView, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
  bSimPage = true;
  Sim = &InSim;
  ShowScreenMenuIfNoHeadset();
  PlaceText(true);
}

void ASimDriveCalibrator::ShowScreenMenuIfNoHeadset()
{
  if (ScreenMenu != nullptr || (GEngine != nullptr && GEngine->IsStereoscopic3D()))
  {
    return;
  }
  if (APlayerController *Player = GetWorld()->GetFirstPlayerController())
  {
    if (USimDriveCalibMenu *Flat = CreateWidget<USimDriveCalibMenu>(Player, USimDriveCalibMenu::StaticClass()))
    {
      Flat->AddToViewport(10);
      Flat->SetPositionInViewport(FVector2D(20.0, 60.0));
      Flat->SetDesiredSizeInViewport(FVector2D(640.0, 820.0));
      ScreenMenu = Flat;
    }
  }
}

void ASimDriveCalibrator::TickSimPage()
{
  PlaceText(false);
  Text->SetText(FText::FromString(TEXT("SIMDRIVE · SIMULACIÓN\nMenú en el mando derecho  ·  B para salir")));
  MenuInput();
  if (Pressed({TEXT("OculusTouch_Right_B_Click"), TEXT("Escape"), TEXT("BackSpace")}))
  {
    bLeft = true;  // B: out of the menu
  }
  UpdateMenu();
  TipDot->SetVisibility(false);
  for (UStaticMeshComponent *Axis : TipAxes)
  {
    Axis->SetVisibility(false);
  }
  Beam->SetVisibility(false);
  PlaceMenu();
  UpdateMenuLayer();
  const float Brightness = CVarMenuBrightness.GetValueOnGameThread();
  Menu->SetTintColorAndOpacity(FLinearColor(Brightness, Brightness, Brightness, 1.0f));
}

void ASimDriveCalibrator::RefreshProfiles()
{
  FSimDriveCalibration::DefaultPath();  // moves an old single calibration into the configurations
  ProfileNames = FSimDriveCalibration::ListProfiles();
  ProfileInUse = ProfileNames.Find(FSimDriveCalibration::ActiveProfile());
}

void ASimDriveCalibrator::SetCabinPath(const FString &Path)
{
  if (IConsoleVariable *Var = IConsoleManager::Get().FindConsoleVariable(TEXT("simdrive.Cabin")))
  {
    Var->Set(*Path, ECVF_SetByConsole);
  }
}

void ASimDriveCalibrator::UseProfile(int32 Index)
{
  if (!ProfileNames.IsValidIndex(Index))
  {
    return;
  }
  const FString Path = FSimDriveCalibration::ProfilePath(ProfileNames[Index]);
  FSimDriveCalibration Loaded;
  if (!Loaded.Load(Path) || !Loaded.IsStage())
  {
    Message = TEXT("No se pudo cargar ") + ProfileNames[Index];
    return;
  }
  // the windows change at once: this calibration is now the cabin and the one loaded at start
  Calib = Loaded;
  FSimDriveCalibration::SetActiveProfile(ProfileNames[Index]);
  SetCabinPath(Path);
  Preview();
  RefreshProfiles();
  PendingDelete = INDEX_NONE;
  Message = TEXT("En uso: ") + ProfileNames[Index];
  UE_LOG(LogCarla, Log, TEXT("SimDrive calib: configuration '%s' in use (%d windows)"), *ProfileNames[Index], Calib.Windows.Num());
}

void ASimDriveCalibrator::DeleteProfile(int32 Index)
{
  if (!ProfileNames.IsValidIndex(Index))
  {
    return;
  }
  const FString Name = ProfileNames[Index];
  if (PendingDelete != Index)
  {
    PendingDelete = Index;  // asks for a second B
    Message = FString::Printf(TEXT("Pulsa B otra vez para borrar '%s'"), *Name);
    return;
  }
  PendingDelete = INDEX_NONE;
  const bool bInUse = Index == ProfileInUse;
  IFileManager::Get().Delete(*FSimDriveCalibration::ProfilePath(Name));
  if (bInUse)
  {
    // it was the one on screen: its windows go too, and nothing is loaded at the next start
    FSimDriveCalibration::SetActiveProfile(FString());
    SetCabinPath(FString());
    FSimDriveCalibration None;
    None.Space = TEXT("stage");
    None.Eye = Calib.Eye;
    None.Forward = Calib.Forward;
    Calib = None;
    Preview();
  }
  RefreshProfiles();
  Message = FString::Printf(TEXT("'%s' borrada%s"), *Name, bInUse ? TEXT(" (era la que estaba en uso)") : TEXT(""));
  UE_LOG(LogCarla, Log, TEXT("SimDrive calib: configuration '%s' deleted%s"), *Name, bInUse ? TEXT(" (in use)") : TEXT(""));
}

void ASimDriveCalibrator::StartSteps(bool bNew)
{
  ASimDriveDriverView *V = View.Get();
  if (V == nullptr)
  {
    return;
  }
  bProfilesPage = false;
  PendingDelete = INDEX_NONE;
  ShiftCm = FVector::ZeroVector;
  Message.Reset();
  if (bNew || !Calib.IsStage() || Calib.Eye.IsNearlyZero())
  {
    // new calibration: no windows in the way, and the head where it is now is the reference eye
    // (refined in the "eye" step); it is saved as a new configuration
    NewProfileName = FSimDriveCalibration::NextProfileName();
    Calib = FSimDriveCalibration();
    Calib.Space = TEXT("stage");
    bEyeFromHead = true;
    Calib.Eye = HeadPosition();
    const FVector Look = V->Camera->GetRelativeRotation().Vector();
    Calib.Forward = FVector(Look.X, Look.Y, 0.0).GetSafeNormal();
    if (Calib.Forward.IsNearlyZero())
    {
      Calib.Forward = FVector::ForwardVector;
    }
  }
  Steps.Reset();
  TArray<FString> Names;
  CVarCalibWindows.GetValueOnGameThread().ParseIntoArray(Names, TEXT(","));
  for (const FString &Name : Names)
  {
    Steps.Add({EStep::Window, Name.TrimStartAndEnd()});
  }
  Steps.Add({EStep::Eye, TEXT("ojo")});
  Steps.Add({EStep::Marks, TEXT("marcas")});
  Steps.Add({EStep::Save, TEXT("guardar")});
  Preview();
  GoTo(0);
  UE_LOG(LogCarla, Log, TEXT("SimDrive calib: started (%d steps)%s"), Steps.Num(),
      NewProfileName.IsEmpty() ? TEXT("") : *(TEXT(", new configuration ") + NewProfileName));
}

bool ASimDriveCalibrator::Pressed(const TArray<FName> &Keys) const
{
  const APlayerController *Player = GetWorld() != nullptr ? GetWorld()->GetFirstPlayerController() : nullptr;
  if (Player == nullptr)
  {
    return false;
  }
  for (const FName &Key : Keys)
  {
    if (Player->WasInputKeyJustPressed(FKey(Key)))
    {
      return true;
    }
  }
  return false;
}

FVector ASimDriveCalibrator::HeadPosition() const
{
  const ASimDriveDriverView *V = View.Get();
  return V != nullptr ? V->Camera->GetRelativeLocation() : FVector::ZeroVector;
}

FVector ASimDriveCalibrator::PointerTip() const
{
  const bool bHmd = GEngine != nullptr && GEngine->IsStereoscopic3D();
  if (bHmd && bAimTracked)
  {
    // RightAim's relative transform is the controller's aim pose in tracking space
    return RightAim->GetRelativeTransform().TransformPosition(
        ParseVector(CVarCalibTip.GetValueOnGameThread(), FVector(4, 0, 0)));
  }
  // monitor: 60 cm in front of the view (to try the flow without a headset)
  const ASimDriveDriverView *V = View.Get();
  if (V == nullptr)
  {
    return FVector::ZeroVector;
  }
  return V->Camera->GetRelativeLocation() + V->Camera->GetRelativeRotation().Vector() * 60.0;
}

void ASimDriveCalibrator::AddPoint()
{
  const FStep &Step = Steps[Current];
  if (Step.Kind == EStep::Eye || Step.Kind == EStep::Save)
  {
    return;
  }
  if ((Step.Kind == EStep::Marks || Step.Kind == EStep::Realign) && Points.Num() >= 3)
  {
    Message = TEXT("Ya hay 3 marcas: X para guardarlas");
    return;
  }
  Points.Add(PointerTip());
  Message = FString::Printf(TEXT("Punto %d"), Points.Num());
  UpdateMarkers();
}

void ASimDriveCalibrator::Finish()
{
  const FStep &Step = Steps[Current];
  switch (Step.Kind)
  {
    case EStep::Window:
    {
      if (Points.Num() < 3)
      {
        Message = TEXT("Faltan puntos: al menos 3 (mejor 4-8 por el borde)");
        return;
      }
      const TArray<FVector> Clean = SimDriveCalibrationMath::CleanOpening(Points, 0.0);
      if (Clean.Num() < 3)
      {
        Message = TEXT("Los puntos están en línea: tócalos alrededor de la luna");
        return;
      }
      Calib.Windows.RemoveAll([&](const FSimDriveShape &S) { return S.Name == Step.Name; });
      Calib.Windows.Add({Step.Name, Clean});
      Message = FString::Printf(TEXT("Luna %s guardada (%d vértices)"), *Step.Name, Clean.Num());
      Preview();
      GoTo(Current + 1);
      return;
    }
    case EStep::Eye:
    {
      Calib.Eye = HeadPosition();
      // "forward": out through the windscreen, if there is one; else where the head looks
      const FSimDriveShape *Front = Calib.Windows.FindByPredicate(
          [&](const FSimDriveShape &S) { return Steps.Num() > 0 && S.Name == Steps[0].Name; });
      FVector Centroid, Normal;
      if (Front != nullptr && SimDriveCalibrationMath::FitPlane(Front->Points, Centroid, Normal))
      {
        if (FVector::DotProduct(Normal, Centroid - Calib.Eye) < 0)
        {
          Normal = -Normal;
        }
        Calib.Forward = FVector(Normal.X, Normal.Y, 0.0).GetSafeNormal();
      }
      else if (const ASimDriveDriverView *V = View.Get())
      {
        const FVector Look = V->Camera->GetRelativeRotation().Vector();
        Calib.Forward = FVector(Look.X, Look.Y, 0.0).GetSafeNormal();
      }
      Message = TEXT("Ojo de referencia guardado");
      Preview();
      GoTo(Current + 1);
      return;
    }
    case EStep::Marks:
    {
      if (Points.Num() != 3)
      {
        Message = TEXT("Toca las 3 marcas (pegatinas) en orden");
        return;
      }
      const FString Problem = FSimDriveCalibration::CheckMarks(Points);
      if (!Problem.IsEmpty())
      {
        // usable but risky for re-alignment: say so; A again keeps them anyway
        if (Message != Problem)
        {
          Message = Problem;
          return;
        }
      }
      Calib.Marks = Points;
      Message = Problem.IsEmpty() ? TEXT("Marcas guardadas") : TEXT("Marcas guardadas (con aviso)");
      GoTo(Current + 1);
      return;
    }
    case EStep::Save:
    {
      if (Calib.Windows.Num() == 0)
      {
        Message = TEXT("No hay ninguna luna calibrada");
        return;
      }
      Calib.Space = TEXT("stage");
      Calib.Calibrated = FDateTime::Now().ToIso8601();
      // a new calibration is measured in today's tracking space: an old anchor no longer matches it
      Calib.AnchorUuid.Reset();
      Calib.AnchorPose = FTransform::Identity;
      const FString Path = NewProfileName.IsEmpty() ? FSimDriveCalibration::DefaultPath()
                                                    : FSimDriveCalibration::ProfilePath(NewProfileName);
      if (Calib.Save(Path))
      {
        if (!NewProfileName.IsEmpty())
        {
          FSimDriveCalibration::SetActiveProfile(NewProfileName);
        }
        UE_LOG(LogCarla, Log, TEXT("SimDrive calib: saved %s (%d windows)"), *Path, Calib.Windows.Num());
        Message = NewProfileName.IsEmpty() ? TEXT("Guardado. Al reiniciar se cargará solo.")
                                           : TEXT("Guardada como '") + NewProfileName + TEXT("' y en uso");
        SaveAnchor(Path);
        bFinished = true;
      }
      else
      {
        Message = TEXT("No se pudo guardar ") + Path;
      }
      return;
    }
    case EStep::Realign:
    {
      if (Points.Num() != 3)
      {
        Message = TEXT("Toca las 3 marcas en el mismo orden que al calibrar");
        return;
      }
      double ErrorCm = 0.0;
      FString Why;
      if (!Calib.RealignWithMarks(Points, 3.0, ErrorCm, &Why))
      {
        Message = ErrorCm < 0.0
            ? TEXT("Las marcas están en línea: vuelve a tocarlas (B deshacer)")
            : TEXT("No encajan: ¿el orden es el mismo que al calibrar? ¿se ha movido una marca? (B deshacer)");
        UE_LOG(LogCarla, Warning, TEXT("SimDrive calib: re-alignment refused: %s"), *Why);
        return;
      }
      Preview();
      const FString Path = FSimDriveCalibration::DefaultPath();
      if (Calib.Save(Path))
      {
        UE_LOG(LogCarla, Log, TEXT("SimDrive calib: re-aligned with the marks (residual %.1f cm), saved %s"), ErrorCm, *Path);
        Message = FString::Printf(TEXT("Realineado (error %.1f cm) y guardado"), ErrorCm);
        bFinished = true;
      }
      else
      {
        Message = TEXT("No se pudo guardar ") + Path;
      }
      return;
    }
  }
}

void ASimDriveCalibrator::SaveAnchor(const FString &Path)
{
  ASimDriveDriverView *V = View.Get();
  if (V == nullptr || !SimDriveAnchor::IsAvailable())
  {
    UE_LOG(LogCarla, Log, TEXT("SimDrive calib: no spatial anchor (no headset or no Meta XR plugin); the marks re-align (F10)"));
    return;
  }
  // in the middle of the cabin, facing forward: the centre of the marks, or 40 cm ahead of the eye
  FVector Centre = Calib.Eye + Calib.Forward * 40.0;
  if (Calib.Marks.Num() == 3)
  {
    Centre = (Calib.Marks[0] + Calib.Marks[1] + Calib.Marks[2]) / 3.0;
  }
  const FTransform PoseTracking(FRotator(0.0, Calib.Forward.Rotation().Yaw, 0.0), Centre);
  // in tracking space: CreateAndSave converts it with the XR system's own tracking-to-world and checks
  // where the anchor landed (12/9: the anchor of "Cabina 2" ended up 4.8 m away, under the floor,
  // so every realignment turned the windows around a far point)
  SimDriveAnchor::CreateAndSave(*GetWorld(), PoseTracking,
      [Path](bool bOk, const FString &Uuid, const FTransform &Pose, const FString &Why)
      {
        if (!bOk)
        {
          UE_LOG(LogCarla, Warning, TEXT("SimDrive calib: spatial anchor not saved (%s); the marks re-align (F10)"), *Why);
          return;
        }
        // the calibrator may be gone by now: write straight into the saved file
        FSimDriveCalibration Saved;
        if (Saved.Load(Path))
        {
          Saved.AnchorUuid = Uuid;
          Saved.AnchorPose = Pose;
          Saved.Save(Path, false);
          UE_LOG(LogCarla, Log, TEXT("SimDrive calib: spatial anchor %s saved at %s (tracking space)"), *Uuid, *Pose.GetLocation().ToString());
        }
      });
}

void ASimDriveCalibrator::EndPlay(const EEndPlayReason::Type Reason)
{
  if (ScreenMenu != nullptr)
  {
    ScreenMenu->RemoveFromParent();
    ScreenMenu = nullptr;
  }
  Super::EndPlay(Reason);
}

bool ASimDriveCalibrator::PointingAtMenu() const
{
  return Pointer != nullptr && bAimTracked && Pointer->IsOverInteractableWidget();
}

void ASimDriveCalibrator::UpdateMenu()
{
  for (USimDriveCalibMenu *Widget : {Menu != nullptr ? Cast<USimDriveCalibMenu>(Menu->GetUserWidgetObject()) : nullptr, ScreenMenu.Get()})
  {
    if (Widget != nullptr)
    {
      UpdateMenuWidget(*Widget);
    }
  }
}

void ASimDriveCalibrator::UpdateMenuWidget(USimDriveCalibMenu &Widget)
{
  if (!Widget.OnActivate)
  {
    TWeakObjectPtr<ASimDriveCalibrator> Self = this;
    Widget.OnActivate = [Self](int32 Row, int32 Action) { if (Self.IsValid()) { Self->OnMenu(Row, Action); } };
  }
  TArray<USimDriveCalibMenu::FRow> Rows;
  if (bSimPage)
  {
    const ASimDriveSimMenu *S = Sim.Get();
    Widget.SetPage(TEXT("SIMDRIVE · Simulación"), S != nullptr ? S->Rows() : Rows, S != nullptr ? S->GetStatus() : FString(),
        TEXT("Joystick dcho. ↑↓ elegir · ←→ cambiar el valor\nGatillo dcho. o A: aplicar · B: salir"));
    return;
  }
  if (bProfilesPage)
  {
    // saved configurations (use / edit / delete), new, leave
    for (int32 I = 0; I < ProfileNames.Num(); ++I)
    {
      USimDriveCalibMenu::FRow Row;
      Row.Label = (I == ProfileInUse ? TEXT("● ") : TEXT("")) + ProfileNames[I];
      Row.bCurrent = I == ProfileInUse;
      Row.Actions = {TEXT("Usar"), TEXT("Editar"), PendingDelete == I ? TEXT("¿Borrar?") : TEXT("Borrar")};
      Rows.Add(Row);
    }
    USimDriveCalibMenu::FRow New;
    New.Label = TEXT("+ Nueva configuración");
    New.Colour = FLinearColor(1.0f, 0.86f, 0.3f);
    Rows.Add(New);
    USimDriveCalibMenu::FRow Leave;
    Leave.Label = TEXT("Salir");
    Leave.Colour = FLinearColor(1.0f, 0.5f, 0.45f);
    Rows.Add(Leave);
    Widget.SetPage(TEXT("SIMDRIVE · Configuraciones de cabina"), Rows,
        Message.IsEmpty() ? FString::Printf(TEXT("%d guardada(s)"), ProfileNames.Num()) : Message,
        TEXT("Joystick dcho. ↑↓ elegir · ←→ Usar / Editar / Borrar") TEXT("\n") TEXT("Gatillo dcho. o A: aceptar · B: salir"));
    return;
  }
  for (int32 I = 0; I < Steps.Num(); ++I)
  {
    const FStep &S = Steps[I];
    bool bDone = false;
    FString Label;
    switch (S.Kind)
    {
      case EStep::Window:
        Label = TEXT("Luna ") + S.Name;
        bDone = Calib.Windows.ContainsByPredicate([&](const FSimDriveShape &W) { return W.Name == S.Name; });
        break;
      case EStep::Eye:
        Label = TEXT("Ojo de referencia");
        bDone = !Calib.Eye.IsNearlyZero() && !bEyeFromHead;
        break;
      case EStep::Marks:
        Label = TEXT("3 marcas de referencia");
        bDone = Calib.Marks.Num() == 3;
        break;
      case EStep::Save:
        Label = TEXT("Guardar");
        bDone = bFinished;
        break;
      case EStep::Realign:
        Label = TEXT("Realinear con las marcas");
        break;
    }
    USimDriveCalibMenu::FRow Row;
    Row.Label = (I == Current ? TEXT("▶ ") : (bDone ? TEXT("✔ ") : TEXT("○ "))) + Label;
    Row.Colour = I == Current ? FLinearColor(1.0f, 0.86f, 0.3f) : (bDone ? FLinearColor(0.45f, 0.9f, 0.5f) : FLinearColor::White);
    Rows.Add(Row);
  }
  // fine shift of the windows along the car's axes (joystick left/right), finish, leave
  const TCHAR *Axes[] = {TEXT("Ajuste X (delante)"), TEXT("Ajuste Y (derecha)"), TEXT("Ajuste Z (arriba)")};
  for (int32 A = 0; A < 3; ++A)
  {
    USimDriveCalibMenu::FRow Row;
    Row.Label = Axes[A];
    Row.Value = FString::Printf(TEXT("%+.1f cm"), ShiftCm[A]);
    Rows.Add(Row);
  }
  USimDriveCalibMenu::FRow Finish;
  Finish.Label = TEXT("Terminar paso");
  Finish.Colour = FLinearColor(1.0f, 0.86f, 0.3f);
  Rows.Add(Finish);
  USimDriveCalibMenu::FRow Leave;
  Leave.Label = TEXT("Salir sin guardar");
  Leave.Colour = FLinearColor(1.0f, 0.5f, 0.45f);
  Rows.Add(Leave);
  const FString Title = NewProfileName.IsEmpty() ? TEXT("SIMDRIVE · Calibración")
                                                 : TEXT("SIMDRIVE · Calibración: ") + NewProfileName;
  Widget.SetPage(Title, Rows,
      FString::Printf(TEXT("Paso %d/%d · puntos %d%s%s"), Current + 1, Steps.Num(), Points.Num(),
          Message.IsEmpty() ? TEXT("") : TEXT(" · "), *Message),
      TEXT("Mando dcho. (menú): joystick ↑↓ elegir, ←→ ajustar · gatillo o A aceptar · B atrás") TEXT("\n")
      TEXT("Mando izq. (puntero): gatillo punto · X OK, terminar paso · Y atrás, deshacer"));
}

void ASimDriveCalibrator::OnMenu(int32 Row, int32 Action)
{
  if (bSimPage)
  {
    ASimDriveSimMenu *S = Sim.Get();
    if (S == nullptr || !S->OnMenu(Row))
    {
      bLeft = true;  // "Cerrar"
    }
    return;
  }
  if (bProfilesPage)
  {
    const int32 N = ProfileNames.Num();
    if (Row < N)
    {
      if (Action == 0)
      {
        UseProfile(Row);
      }
      else if (Action == 1)
      {
        // edit: that configuration on screen, then its calibration steps; saved over it
        UseProfile(Row);
        if (ProfileNames.IsValidIndex(Row))
        {
          NewProfileName = ProfileNames[Row];
          StartSteps(false);
        }
      }
      else
      {
        DeleteProfile(Row);
      }
    }
    else if (Row == N)
    {
      StartSteps(true);
    }
    else
    {
      bLeft = true;
    }
    return;
  }
  const int32 N = Steps.Num();
  if (Row < N)
  {
    GoTo(Row);
    Message.Reset();
  }
  else if (Row == N + 3)
  {
    Finish();
  }
  else if (Row == N + 4)
  {
    bLeft = true;
  }
}

void ASimDriveCalibrator::OnMenuSide(int32 Row, int32 Delta)
{
  if (bSimPage)
  {
    if (ASimDriveSimMenu *S = Sim.Get())
    {
      S->OnSide(Row, Delta);
    }
    return;
  }
  const int32 N = Steps.Num();
  if (!bProfilesPage && Row >= N && Row < N + 3)
  {
    ShiftWindows(Row - N, 0.5 * Delta);
  }
}

void ASimDriveCalibrator::ShiftWindows(int32 Axis, double DeltaCm)
{
  // along the car: forward is the calibration's forward, right is up x forward
  const FVector Forward = Calib.Forward.IsNearlyZero() ? FVector::ForwardVector : Calib.Forward.GetSafeNormal();
  const FVector Right = FVector::CrossProduct(FVector::UpVector, Forward).GetSafeNormal();
  const FVector Dir = Axis == 0 ? Forward : (Axis == 1 ? Right : FVector::UpVector);
  const FVector Delta = Dir * DeltaCm;
  // the windows (and the marks, part of the same cabin) move; the reference eye and the car stay
  for (FSimDriveShape &W : Calib.Windows)
  {
    for (FVector &P : W.Points)
    {
      P += Delta;
    }
  }
  for (FVector &M : Calib.Marks)
  {
    M += Delta;
  }
  ShiftCm[Axis] += DeltaCm;
  Preview();
}

void ASimDriveCalibrator::MenuInput()
{
  const APlayerController *Player = GetWorld() != nullptr ? GetWorld()->GetFirstPlayerController() : nullptr;
  USimDriveCalibMenu *MenuWidget = Cast<USimDriveCalibMenu>(Menu->GetUserWidgetObject());
  if (Player == nullptr || MenuWidget == nullptr)
  {
    return;
  }
  int32 StepX = 0, StepY = 0;
  StickSteps(FVector2D(Player->GetInputAnalogKeyState(EKeys::OculusTouch_Right_Thumbstick_X),
                       Player->GetInputAnalogKeyState(EKeys::OculusTouch_Right_Thumbstick_Y)), MenuStick,
             GetWorld()->GetDeltaSeconds(), StepX, StepY);
  if (Pressed({TEXT("Up"), TEXT("OculusTouch_Right_Thumbstick_Up")})) { StepY = -1; }
  if (Pressed({TEXT("Down"), TEXT("OculusTouch_Right_Thumbstick_Down")})) { StepY = 1; }
  if (Pressed({TEXT("Left"), TEXT("OculusTouch_Right_Thumbstick_Left")})) { StepX = -1; }
  if (Pressed({TEXT("Right"), TEXT("OculusTouch_Right_Thumbstick_Right")})) { StepX = 1; }
  for (USimDriveCalibMenu *W : {MenuWidget, ScreenMenu.Get()})
  {
    if (W == nullptr)
    {
      continue;
    }
    if (StepY != 0)
    {
      W->Move(StepY);
    }
    if (StepX != 0 && W->Side(StepX))
    {
      StepX = W == MenuWidget ? StepX : 0;
    }
  }
  if (StepY != 0 && PendingDelete != INDEX_NONE)
  {
    PendingDelete = INDEX_NONE;
    Message.Reset();
  }
  // left/right on a row without actions changes its value (the window shift)
  if (StepX != 0 && !(MenuWidget->GetHighlight() < ProfileNames.Num() && bProfilesPage))
  {
    OnMenuSide(MenuWidget->GetHighlight(), StepX);
  }
  if (Pressed({TEXT("OculusTouch_Right_Trigger_Click"), TEXT("OculusTouch_Right_A_Click"), TEXT("Enter")}))
  {
    MenuWidget->ActivateHighlight();
  }
}

void ASimDriveCalibrator::GoTo(int32 Index)
{
  Current = FMath::Clamp(Index, 0, Steps.Num() - 1);
  Points.Reset();
  UpdateMarkers();
}

void ASimDriveCalibrator::Preview()
{
  ASimDriveCabin *C = Cabin.Get();
  ASimDriveDriverView *V = View.Get();
  if (C == nullptr || V == nullptr)
  {
    return;
  }
  C->SetCalibration(Calib);
  if (AActor *Vehicle = V->GetAttachParentActor())
  {
    V->SetActorRelativeTransform(Calib.TrackingToVehicle(USimDriveDriverViewSubsystem::SeatLocation(*Vehicle)));
  }
}

bool ASimDriveCalibrator::ControllerPose(UObject *Context, bool bRight, FTransform &OutPose, FString *OutSource)
{
  if (GEngine == nullptr || !GEngine->XRSystem.IsValid() || !GEngine->IsStereoscopic3D())
  {
    return false;
  }
  for (const EXRControllerPoseType Type : {EXRControllerPoseType::Aim, EXRControllerPoseType::Grip})
  {
    FXRMotionControllerState State;
    GEngine->XRSystem->GetMotionControllerState(Context, EXRSpaceType::XRTrackingSpace,
        bRight ? EControllerHand::Right : EControllerHand::Left, Type, State);
    if (State.bValid && State.TrackingStatus != ETrackingStatus::NotTracked)
    {
      OutPose = FTransform(State.ControllerRotation, State.ControllerLocation);
      if (OutSource != nullptr)
      {
        *OutSource = Type == EXRControllerPoseType::Aim ? TEXT("aim") : TEXT("grip");
      }
      return true;
    }
  }
  return false;
}

void ASimDriveCalibrator::StickSteps(const FVector2D &Stick, FStick &State, float DeltaSeconds, int32 &OutX, int32 &OutY)
{
  OutX = OutY = 0;
  const double Size = Stick.Size();
  if (Size < 0.35)
  {
    State = FStick();  // back near the centre: the next push counts
    return;
  }
  // the direction only when clearly along one axis (the minor component under ~58 % of the major one)
  const double AX = FMath::Abs(Stick.X), AY = FMath::Abs(Stick.Y);
  int32 X = 0, Y = 0;
  if (AX > AY && AY < 0.58 * AX)
  {
    X = Stick.X > 0.0 ? 1 : -1;
  }
  else if (AY > AX && AX < 0.58 * AY)
  {
    Y = Stick.Y > 0.0 ? -1 : 1;  // stick up = previous row
  }
  if (State.bCentred)
  {
    if (Size > 0.7 && (X != 0 || Y != 0))
    {
      OutX = X;
      OutY = Y;
      State.bCentred = false;
      State.Held = 0.0f;
      State.X = X;
      State.Y = Y;
    }
    return;  // diagonal or not far enough yet: wait
  }
  // held in the same direction: repeat after 0.5 s, every 0.2 s
  if (X == State.X && Y == State.Y && Size > 0.7)
  {
    State.Held += DeltaSeconds;
    if (State.Held > 0.5f)
    {
      OutX = X;
      OutY = Y;
      State.Held -= 0.2f;
    }
  }
}

void ASimDriveCalibrator::UpdateAim(float DeltaSeconds)
{
  FTransform LeftPose;
  bLeftTracked = ControllerPose(this, true, LeftPose);  // menu hand: the right controller
  if (bLeftTracked)
  {
    LeftAim->SetRelativeTransform(LeftPose);
  }
  // the aim pose straight from the XR system, in tracking space (cm): the calibrator hangs from the
  // tracking origin, so it is RightAim's relative transform. Falls back to the grip pose, then to
  // the motion-controller component.
  bool bTracked = false;
  FTransform Pose;
  FString Source = TEXT("none");
  if (GEngine != nullptr && GEngine->XRSystem.IsValid() && GEngine->IsStereoscopic3D())
  {
    for (const EXRControllerPoseType Type : {EXRControllerPoseType::Aim, EXRControllerPoseType::Grip})
    {
      FXRMotionControllerState State;
      GEngine->XRSystem->GetMotionControllerState(this, EXRSpaceType::XRTrackingSpace, EControllerHand::Left, Type, State);  // pointer hand
      if (State.bValid && State.TrackingStatus != ETrackingStatus::NotTracked)
      {
        Pose = FTransform(State.ControllerRotation, State.ControllerLocation);
        bTracked = true;
        Source = Type == EXRControllerPoseType::Aim ? TEXT("aim") : TEXT("grip");
        break;
      }
    }
    if (!bTracked && RightHand->IsTracked())
    {
      Pose = RightHand->GetRelativeTransform();
      bTracked = true;
      Source = TEXT("component");
    }
  }
  bAimTracked = bTracked;
  if (bTracked)
  {
    RightAim->SetRelativeTransform(Pose);
  }
  AimLogClock -= DeltaSeconds;
  if (AimLogClock <= 0.0f || Source != AimSource)
  {
    AimLogClock = 5.0f;
    AimSource = Source;
    UE_LOG(LogCarla, Log, TEXT("SimDrive calib: right controller %s (%s), component tracked %d, head %s"),
        *Pose.GetLocation().ToString(), *Source, RightHand->IsTracked() ? 1 : 0, *HeadPosition().ToString());
  }
}

void ASimDriveCalibrator::UpdateTipAxes()
{
  static const FLinearColor Colours[] = {FLinearColor(1.0f, 0.15f, 0.15f), FLinearColor(0.2f, 1.0f, 0.25f), FLinearColor(0.25f, 0.45f, 1.0f)};
  // cylinder is 100 cm along Z: turn each one onto its axis, 4 cm long, 0.3 cm thick, from the tip
  static const FRotator Turns[] = {FRotator(-90.0, 0.0, 0.0), FRotator(0.0, 0.0, 90.0), FRotator::ZeroRotator};
  static const FVector Dirs[] = {FVector::ForwardVector, FVector::RightVector, FVector::UpVector};
  const FVector Tip = ParseVector(CVarCalibTip.GetValueOnGameThread(), FVector(4, 0, 0));
  constexpr double Length = 4.0;
  TipDot->SetVisibility(bAimTracked);
  TipDot->SetRelativeLocation(Tip);
  Tint(TipDot, EmissiveMaterial, FLinearColor(1.0f, 0.0f, 0.0f), CVarPointBrightness.GetValueOnGameThread());
  for (int32 A = 0; A < TipAxes.Num(); ++A)
  {
    TipAxes[A]->SetVisibility(bAimTracked);
    TipAxes[A]->SetRelativeRotation(Turns[A]);
    TipAxes[A]->SetRelativeLocation(Tip + Dirs[A] * (Length * 0.5));
    TipAxes[A]->SetRelativeScale3D(FVector(0.003, 0.003, Length / 100.0));
    Tint(TipAxes[A], EmissiveMaterial, Colours[A], CVarPointBrightness.GetValueOnGameThread());
  }
}

void ASimDriveCalibrator::PlaceMenu()
{
  // like Meta's anchors sample, the menu goes with a controller: the left one, so it is not in the way
  // of the right hand placing points; 14 cm above it, turned to the eyes. Without a tracked left
  // controller it stays beside the floating instructions.
  const ASimDriveDriverView *V = View.Get();
  if (!bLeftTracked || V == nullptr || CVarMenuOnController.GetValueOnGameThread() == 0)
  {
    if (Menu->GetAttachParent() != Text)
    {
      Menu->AttachToComponent(Text, FAttachmentTransformRules::KeepRelativeTransform);
      Menu->SetRelativeLocation(FVector(0.0, 36.0, -4.0));
      Menu->SetRelativeRotation(FRotator::ZeroRotator);
      Menu->SetRelativeScale3D(FVector(0.05));
    }
    return;
  }
  if (Menu->GetAttachParent() != RootComponent)
  {
    Menu->AttachToComponent(RootComponent, FAttachmentTransformRules::KeepRelativeTransform);
    Menu->SetRelativeScale3D(FVector(0.03));  // 640 px -> 19 cm wide
  }
  const FVector Hand = LeftAim->GetRelativeLocation();
  const FVector Where = Hand + FVector(0.0, 0.0, 14.0);
  const FVector ToHead = V->Camera->GetRelativeLocation() - Where;
  Menu->SetRelativeLocation(Where);
  Menu->SetRelativeRotation(ToHead.IsNearlyZero() ? FRotator::ZeroRotator : ToHead.Rotation());
}

void ASimDriveCalibrator::UpdateMenuLayer()
{
  UTextureRenderTarget2D *Target = Menu->GetRenderTarget();
  const bool bLayer = GEngine != nullptr && GEngine->IsStereoscopic3D() && CVarMenuLayer.GetValueOnGameThread() != 0
      && Target != nullptr;
  // the 3D widget keeps its collision for the ray; it is just not drawn while the layer shows it
  Menu->SetRenderInMainPass(!bLayer);
  MenuLayer->SetVisibility(bLayer);
  if (!bLayer)
  {
    return;
  }
  if (MenuLayer->GetTexture() != Target)
  {
    MenuLayer->SetTexture(Target);
  }
  const FTransform InTracking = Menu->GetComponentTransform().GetRelativeTransform(RootComponent->GetComponentTransform());
  const FVector2D Draw = Menu->GetDrawSize();
  MenuLayer->SetQuadSize(FVector2D(Draw.X * InTracking.GetScale3D().Y, Draw.Y * InTracking.GetScale3D().Z));
  const FTransform Flip(CVarMenuLayerFlip.GetValueOnGameThread() != 0 ? FRotator(0.0, 180.0, 0.0) : FRotator::ZeroRotator);
  MenuLayer->SetRelativeTransform(Flip * FTransform(InTracking.GetRotation(), InTracking.GetLocation()));
}

void ASimDriveCalibrator::UpdateBeam()
{
  const bool bTracked = bAimTracked;
  Beam->SetVisibility(bTracked && CVarRay.GetValueOnGameThread() != 0);
  if (!bTracked)
  {
    return;
  }
  // up to the menu while it points at it (the end marks the click spot), otherwise 1.5 m
  double Length = 150.0;
  if (Pointer->IsOverInteractableWidget())
  {
    Length = FMath::Max(1.0, (double)Pointer->GetLastHitResult().Distance);
  }
  const double Width = Pointer->IsOverInteractableWidget() ? 0.006 : 0.004;  // 0.6 / 0.4 cm
  Beam->SetRelativeLocation(FVector(Length * 0.5, 0.0, 0.0));
  Beam->SetRelativeScale3D(FVector(Width, Width, Length / 100.0));
  Tint(Beam, EmissiveMaterial, FLinearColor(1.0f, 0.86f, 0.3f), CVarPointBrightness.GetValueOnGameThread());
}

void ASimDriveCalibrator::UpdateMarkers()
{
  while (Markers.Num() < Points.Num())
  {
    const int32 I = Markers.Num();
    UStaticMeshComponent *M = NewObject<UStaticMeshComponent>(this);
    M->SetStaticMesh(SphereMesh);
    M->SetWorldScale3D(FVector(0.025));
    ShowThroughMask(M);
    M->SetupAttachment(RootComponent);
    M->RegisterComponent();
    Tint(M, EmissiveMaterial, AnchorColour(I), CVarPointBrightness.GetValueOnGameThread());
    Markers.Add(M);
    UTextRenderComponent *L = NewObject<UTextRenderComponent>(this);
    L->SetHorizontalAlignment(EHTA_Left);
    L->SetVerticalAlignment(EVRTA_TextBottom);
    L->SetWorldSize(1.2f);
    L->SetTextRenderColor(AnchorColour(I).ToFColor(true));
    ShowThroughMask(L);
    L->SetupAttachment(RootComponent);
    L->RegisterComponent();
    Labels.Add(L);
  }
  TArray<USimDriveCalibMenu::FAnchorLine> Lines;
  for (int32 I = 0; I < Markers.Num(); ++I)
  {
    const bool bUsed = I < Points.Num();
    Markers[I]->SetVisibility(bUsed);
    Labels[I]->SetVisibility(bUsed);
    if (bUsed)
    {
      Markers[I]->SetRelativeLocation(Points[I]);
      // beside the point (2 cm to the side and up), turned to the head in TurnLabels
      Labels[I]->SetText(FText::FromString(FString::Printf(TEXT("Ancla %s\n%s"), *AnchorName(I), *AnchorCoords(Points[I]))));
      Lines.Add({FString::Printf(TEXT("%s  %s"), *AnchorName(I), *AnchorCoords(Points[I])), AnchorColour(I)});
    }
  }
  TurnLabels();
  if (USimDriveCalibMenu *Widget = Cast<USimDriveCalibMenu>(Menu->GetUserWidgetObject()))
  {
    Widget->SetAnchors(Lines);
  }
  if (ScreenMenu != nullptr)
  {
    ScreenMenu->SetAnchors(Lines);
  }
}

void ASimDriveCalibrator::TurnLabels()
{
  const ASimDriveDriverView *V = View.Get();
  if (V == nullptr)
  {
    return;
  }
  const FVector Head = V->Camera->GetRelativeLocation();  // tracking space, like the points
  for (int32 I = 0; I < Labels.Num() && I < Points.Num(); ++I)
  {
    FVector ToHead = Head - Points[I];
    ToHead.Z = 0.0;
    const FVector Facing = ToHead.IsNearlyZero() ? FVector::BackwardVector : ToHead.GetSafeNormal();
    const FVector Side = FVector::CrossProduct(Facing, FVector::UpVector);  // to the right as seen from the head
    Labels[I]->SetRelativeLocation(Points[I] + Side * 2.0 + FVector(0.0, 0.0, 1.5));
    Labels[I]->SetRelativeRotation(Facing.Rotation());
  }
}

void ASimDriveCalibrator::TickProfilesPage()
{
  PlaceText(false);
  MenuInput();
  if (Pressed({TEXT("OculusTouch_Right_B_Click"), TEXT("Escape")}))
  {
    bLeft = true;  // B: out of the menu (the configuration in use stays)
  }
  Text->SetText(FText::FromString(TEXT("SIMDRIVE · CONFIGURACIONES DE CABINA\n")
      TEXT("Usa, edita o borra una configuración, o crea una nueva (menú del mando derecho)")));
  UpdateMenu();
  UpdateTipAxes();
  Beam->SetVisibility(false);
  PlaceMenu();
  UpdateMenuLayer();
  const float Brightness = CVarMenuBrightness.GetValueOnGameThread();
  Menu->SetTintColorAndOpacity(FLinearColor(Brightness, Brightness, Brightness, 1.0f));
}

void ASimDriveCalibrator::UpdateText()
{
  const FStep &Step = Steps[Current];
  FString Instruction;
  switch (Step.Kind)
  {
    case EStep::Window:
      Instruction = FString::Printf(TEXT("Luna %s: toca sus esquinas con la punta del mando izquierdo (gatillo)\nX: OK, terminar la luna  ·  Y: atrás (deshacer el último punto)"), *Step.Name);
      break;
    case EStep::Eye:
      Instruction = TEXT("Siéntate normal y mira al frente\nX (mando izq.): OK, guardar el ojo de referencia");
      break;
    case EStep::Marks:
      Instruction = TEXT("3 MARCAS DE REFERENCIA: toca 3 puntos fijos de la cabina real (pegatinas o tornillos\n")
          TEXT("del salpicadero y los pilares, bien separados). Sirven para recolocar la calibracion\n")
          TEXT("con F10 si las gafas pierden el seguimiento.  Gatillo izq.: marca  ·  X: OK, guardar  ·  Y: atrás (deshacer)");
      break;
    case EStep::Save:
      Instruction = TEXT("X (mando izq.): OK, guardar la calibración  ·  Y o B: atrás");
      break;
    case EStep::Realign:
      Instruction = TEXT("REALINEAR: toca las 3 marcas en el mismo orden que al calibrar (gatillo izq.)\nX: OK, aplicar y guardar  ·  Y: atrás (deshacer)");
      break;
  }
  const FString Status = FString::Printf(TEXT("Paso %d/%d · puntos %d · margen %.1f cm"),
      Current + 1, Steps.Num(), Points.Num(), Calib.MarginCm);
  Text->SetText(FText::FromString(TEXT("SIMDRIVE · CALIBRACIÓN\n") + Instruction + TEXT("\n") + Status +
      (Message.IsEmpty() ? FString() : TEXT("\n") + Message)));
  PlaceText(true);
}

void ASimDriveCalibrator::PlaceText(bool bForce)
{
  // floating 70 cm in front of the head, a little low, facing the driver; it follows the head lazily
  // (only when the head moved or turned away), so it can be read without jittering
  const ASimDriveDriverView *V = View.Get();
  if (V == nullptr)
  {
    return;
  }
  const FTransform Head = V->Camera->GetRelativeTransform();
  const FVector Gaze = Head.GetRotation().Vector();
  FVector Look = FVector(Gaze.X, Gaze.Y, 0.0).GetSafeNormal();
  if (Look.IsNearlyZero())
  {
    Look = FVector::ForwardVector;
  }
  const FVector Where = Head.GetLocation() + Look * 70.0 + FVector(0, 0, -12);
  const FVector ToText = (Text->GetRelativeLocation() - Head.GetLocation()).GetSafeNormal();
  const bool bAway = FVector::DotProduct(ToText, Gaze) < 0.82;  // more than ~35 degrees off the gaze
  if (bForce || bAway || FVector::Dist(Text->GetRelativeLocation(), Where) > 30.0)
  {
    Text->SetRelativeLocation(Where);
    Text->SetRelativeRotation((-Look).Rotation());
  }
}

void ASimDriveCalibrator::Tick(float DeltaSeconds)
{
  Super::Tick(DeltaSeconds);
  if (!View.IsValid() || (Steps.Num() == 0 && !bProfilesPage && !bSimPage) || bFinished)
  {
    return;
  }
  UpdateAim(DeltaSeconds);
  if (bSimPage)
  {
    TickSimPage();
    return;
  }
  if (bProfilesPage)
  {
    TickProfilesPage();
    return;
  }
  if (bEyeFromHead && GEngine != nullptr && GEngine->IsStereoscopic3D() && !HeadPosition().IsNearlyZero())
  {
    // VR just came on: wait a few tracked frames, then the head is the reference eye (until the
    // "eye" step refines it) so the virtual car sits around the driver, not under the road
    if (++TrackedFrames > 30)
    {
      bEyeFromHead = false;
      Calib.Eye = HeadPosition();
      const FVector Look = View->Camera->GetRelativeRotation().Vector();
      const FVector Flat(Look.X, Look.Y, 0.0);
      Calib.Forward = Flat.IsNearlyZero() ? FVector::ForwardVector : Flat.GetSafeNormal();
      Preview();
      PlaceText(true);
      UE_LOG(LogCarla, Log, TEXT("SimDrive calib: reference eye from the headset %s, forward %s"),
          *Calib.Eye.ToString(), *Calib.Forward.ToString());
    }
  }
  PlaceText(false);
  // the trigger clicks the menu while the ray points at it; anywhere else it adds a point
  const bool bTriggerDown = Pressed({TEXT("OculusTouch_Left_Trigger_Click")});
  const APlayerController *Player = GetWorld() != nullptr ? GetWorld()->GetFirstPlayerController() : nullptr;
  if (bTriggerDown && PointingAtMenu())
  {
    Pointer->PressPointerKey(EKeys::LeftMouseButton);
    bMenuPress = true;
  }
  else if (bTriggerDown || Pressed({TEXT("SpaceBar")}))
  {
    AddPoint();
  }
  if (bMenuPress && Player != nullptr && Player->WasInputKeyJustReleased(FKey(TEXT("OculusTouch_Left_Trigger_Click"))))
  {
    Pointer->ReleasePointerKey(EKeys::LeftMouseButton);
    bMenuPress = false;
  }
  if (Pressed({TEXT("OculusTouch_Right_B_Click"), TEXT("OculusTouch_Left_Y_Click"), TEXT("BackSpace")}))
  {
    if (Points.Num() > 0)
    {
      Points.Pop();
      Message = TEXT("Punto deshecho");
      UpdateMarkers();
    }
    else if (Steps.Num() == 1 && Steps[0].Kind == EStep::Realign)
    {
      bLeft = true;  // F10 re-alignment: B with no marks touched leaves
    }
    else
    {
      // B with no points: back to the configurations, the one in use on screen again
      Steps.Reset();
      Points.Reset();
      UpdateMarkers();
      bProfilesPage = true;
      bEyeFromHead = false;
      NewProfileName.Reset();
      RefreshProfiles();
      if (ProfileNames.IsValidIndex(ProfileInUse))
      {
        UseProfile(ProfileInUse);
      }
      Message = TEXT("Calibración sin guardar");
      return;
    }
  }
  if (Pressed({TEXT("OculusTouch_Left_X_Click")}))
  {
    Finish();  // X (left, the pointer hand): OK, finish this step
  }
  MenuInput();  // right controller: the menu
  UpdateText();
  UpdateMenu();
  UpdateBeam();
  UpdateTipAxes();
  PlaceMenu();
  UpdateMenuLayer();
  TurnLabels();
  const float Brightness = CVarMenuBrightness.GetValueOnGameThread();
  Menu->SetTintColorAndOpacity(FLinearColor(Brightness, Brightness, Brightness, 1.0f));
}
