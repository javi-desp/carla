// SimDrive (Robix Technologies): in-headset calibration of the real cockpit's windows.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveCalibrator.h"
#include "Carla/SimDrive/SimDriveCabin.h"
#include "Carla/SimDrive/SimDriveDriverView.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/TextRenderComponent.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "InputCoreTypes.h"
#include "MotionControllerComponent.h"
#include <util/ue-header-guard-end.h>

namespace
{
  TAutoConsoleVariable<FString> CVarCalibWindows(
      TEXT("simdrive.Calib.Windows"), TEXT("delantera,izquierda,derecha,trasera"),
      TEXT("Windows to calibrate, in order (comma separated names)."));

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
  Text = CreateDefaultSubobject<UTextRenderComponent>(TEXT("Instructions"));
  Text->SetupAttachment(RootComponent);
  Text->SetHorizontalAlignment(EHTA_Center);
  Text->SetVerticalAlignment(EVRTA_TextCenter);
  Text->SetWorldSize(1.6f);
  Text->SetTextRenderColor(FColor(255, 230, 80));
  ShowThroughMask(Text);
  static ConstructorHelpers::FObjectFinder<UStaticMesh> Sphere(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
  SphereMesh = Sphere.Object;
}

void ASimDriveCalibrator::Begin(ASimDriveDriverView &InView, ASimDriveCabin &InCabin, const FSimDriveCalibration &Start)
{
  View = &InView;
  Cabin = &InCabin;
  AttachToActor(&InView, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
  Calib = Start;
  if (!Calib.IsStage() || Calib.Eye.IsNearlyZero())
  {
    // fresh calibration: the head where it is now is the reference eye (refined in the "eye" step)
    Calib = FSimDriveCalibration();
    Calib.Space = TEXT("stage");
    bEyeFromHead = true;
    Calib.Eye = HeadPosition();
    const FVector Look = InView.Camera->GetRelativeRotation().Vector();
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
  UE_LOG(LogCarla, Log, TEXT("SimDrive calib: started (%d steps)"), Steps.Num());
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
  if (bHmd && RightHand->IsTracked())
  {
    // RightHand's relative transform is its pose in tracking space (it hangs from the origin)
    return RightHand->GetRelativeTransform().TransformPosition(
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
  if (Step.Kind == EStep::Marks && Points.Num() >= 3)
  {
    Message = TEXT("Ya hay 3 marcas: A para guardarlas");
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
      Calib.Marks = Points;
      Message = TEXT("Marcas guardadas");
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
      const FString Path = FSimDriveCalibration::DefaultPath();
      if (Calib.Save(Path))
      {
        UE_LOG(LogCarla, Log, TEXT("SimDrive calib: saved %s (%d windows)"), *Path, Calib.Windows.Num());
        Message = TEXT("Guardado. Al reiniciar se cargará solo.");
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

void ASimDriveCalibrator::UpdateMarkers()
{
  while (Markers.Num() < Points.Num())
  {
    UStaticMeshComponent *M = NewObject<UStaticMeshComponent>(this);
    M->SetStaticMesh(SphereMesh);
    M->SetWorldScale3D(FVector(0.025));
    ShowThroughMask(M);
    M->SetupAttachment(RootComponent);
    M->RegisterComponent();
    Markers.Add(M);
  }
  for (int32 I = 0; I < Markers.Num(); ++I)
  {
    Markers[I]->SetVisibility(I < Points.Num());
    if (I < Points.Num())
    {
      Markers[I]->SetRelativeLocation(Points[I]);
    }
  }
}

void ASimDriveCalibrator::UpdateText()
{
  const FStep &Step = Steps[Current];
  FString Instruction;
  switch (Step.Kind)
  {
    case EStep::Window:
      Instruction = FString::Printf(TEXT("Luna %s: toca sus esquinas con la punta del mando (gatillo)\nB deshacer  ·  A terminar  ·  X saltar"), *Step.Name);
      break;
    case EStep::Eye:
      Instruction = TEXT("Siéntate normal y mira al frente\nA para guardar el ojo de referencia");
      break;
    case EStep::Marks:
      Instruction = TEXT("Toca las 3 marcas fijas de la cabina (gatillo)\nA para guardarlas  ·  X saltar");
      break;
    case EStep::Save:
      Instruction = TEXT("A para guardar la calibración  ·  Y volver");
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
  if (!View.IsValid() || Steps.Num() == 0 || bFinished)
  {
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
  if (Pressed({TEXT("OculusTouch_Right_Trigger_Click"), TEXT("SpaceBar")}))
  {
    AddPoint();
  }
  if (Pressed({TEXT("OculusTouch_Right_B_Click"), TEXT("BackSpace")}) && Points.Num() > 0)
  {
    Points.Pop();
    Message = TEXT("Punto deshecho");
    UpdateMarkers();
  }
  if (Pressed({TEXT("OculusTouch_Right_A_Click"), TEXT("Enter")}))
  {
    Finish();
  }
  if (Pressed({TEXT("OculusTouch_Left_X_Click"), TEXT("PageDown")}))
  {
    GoTo(Current + 1);
    Message.Reset();
  }
  if (Pressed({TEXT("OculusTouch_Left_Y_Click"), TEXT("PageUp")}))
  {
    GoTo(Current - 1);
    Message.Reset();
  }
  const double Step = Pressed({TEXT("OculusTouch_Right_Thumbstick_Up"), TEXT("Add"), TEXT("Equals")}) ? 0.5
      : Pressed({TEXT("OculusTouch_Right_Thumbstick_Down"), TEXT("Subtract"), TEXT("Hyphen")}) ? -0.5 : 0.0;
  if (Step != 0.0)
  {
    Calib.MarginCm = FMath::Clamp(Calib.MarginCm + Step, -3.0, 6.0);
    Preview();
  }
  UpdateText();
}
