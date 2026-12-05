// SimDrive (Robix Technologies): driver's-seat view attached to the ego vehicle.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveDriverView.h"
#include "Carla/SimDrive/SimDriveCabin.h"
#include "Carla.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"

#include <util/ue-header-guard-begin.h>
#include "Camera/CameraComponent.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Engine/Engine.h"
#include <util/ue-header-guard-end.h>

namespace
{
  TAutoConsoleVariable<int32> CVarDriverView(
      TEXT("simdrive.DriverView"), 0,
      TEXT("1: view from the driver's seat of the ego vehicle (role_name, see simdrive.DriverView.RoleName), ")
      TEXT("attached to the car inside the engine. 0: normal spectator view."),
      ECVF_Default);

  TAutoConsoleVariable<FString> CVarRoleName(
      TEXT("simdrive.DriverView.RoleName"), TEXT("hero"),
      TEXT("CARLA role_name of the vehicle whose driver's seat is used by simdrive.DriverView."),
      ECVF_Default);

  TAutoConsoleVariable<FString> CVarCabin(
      TEXT("simdrive.Cabin"), TEXT(""),
      TEXT("Path of a cabin JSON (window openings in the vehicle frame). When set, the driver view becomes ")
      TEXT("mixed reality: simulation only through the openings, transparent (passthrough) elsewhere, ")
      TEXT("and the ego vehicle is hidden from the driver. Empty: full virtual view."),
      ECVF_Default);

  TAutoConsoleVariable<float> CVarCabinDebug(
      TEXT("simdrive.Cabin.Debug"), 0.0f,
      TEXT("0..1: paint the passthrough area with a debug colour to check the mask on a monitor."),
      ECVF_Default);

  TAutoConsoleVariable<int32> CVarShowOpenings(
      TEXT("simdrive.Cabin.ShowOpenings"), 0,
      TEXT("1: also draw the cabin opening polygons in the image (to check their placement)."),
      ECVF_Default);

  const TCHAR *MaskMaterialPath = TEXT("/Game/SimDrive/M_SimDrive_CabinMask.M_SimDrive_CabinMask");

  TAutoConsoleVariable<float> CVarFov(
      TEXT("simdrive.DriverView.FOV"), 90.0f,
      TEXT("Horizontal field of view of the driver view on a monitor (ignored by an HMD)."),
      ECVF_Default);

  /// Driver's eyes (left-hand drive) relative to the centre of the vehicle's bounding box, as
  /// fractions of its half extents: x forward, y right, z up. Calibrated on SimDrive captures of
  /// the Tesla Model 3, Lincoln MKZ, Mini Cooper and Nissan Patrol (same values as drive.py).
  const FVector SeatFraction(-0.107, -0.354, 0.58);
}

ASimDriveDriverView::ASimDriveDriverView(const FObjectInitializer &ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = false;
  RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Seat"));
  Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
  Camera->SetupAttachment(RootComponent);
  Camera->bLockToHmd = true;
  Camera->SetFieldOfView(90.0f);
  SetActorEnableCollision(false);
}

bool USimDriveDriverViewSubsystem::ShouldCreateSubsystem(UObject *Outer) const
{
  const UWorld *World = Cast<UWorld>(Outer);
  return World != nullptr && World->IsGameWorld() && Super::ShouldCreateSubsystem(Outer);
}

void USimDriveDriverViewSubsystem::Deinitialize()
{
  Release();
  Super::Deinitialize();
}

TStatId USimDriveDriverViewSubsystem::GetStatId() const
{
  RETURN_QUICK_DECLARE_CYCLE_STAT(USimDriveDriverViewSubsystem, STATGROUP_Tickables);
}

FVector USimDriveDriverViewSubsystem::SeatLocation(const AActor &Vehicle)
{
  if (const ACarlaWheeledVehicle *Carla = Cast<ACarlaWheeledVehicle>(&Vehicle))
  {
    const FVector Centre = Carla->GetVehicleBoundingBoxTransform().GetLocation();
    const FVector Extent = Carla->GetVehicleBoundingBoxExtent();
    return Centre + SeatFraction * Extent;
  }
  // Not a CARLA vehicle: use the actor bounds, expressed in its local frame.
  FVector Origin, Extent;
  Vehicle.GetActorBounds(true, Origin, Extent);
  const FVector LocalCentre = Vehicle.GetActorTransform().InverseTransformPosition(Origin);
  return LocalCentre + SeatFraction * Extent;
}

AActor *USimDriveDriverViewSubsystem::FindEgoVehicle(const FString &RoleName) const
{
  UCarlaEpisode *Episode = UCarlaStatics::GetCurrentEpisode(GetWorld());
  if (Episode == nullptr)
  {
    return nullptr;
  }
  for (const auto &Entry : Episode->GetActorRegistry())
  {
    const FCarlaActor *CarlaActor = Entry.Value.Get();
    if (CarlaActor == nullptr || CarlaActor->GetActorType() != FCarlaActor::ActorType::Vehicle)
    {
      continue;
    }
    const FActorInfo *Info = CarlaActor->GetActorInfo();
    const FActorAttribute *Role = Info != nullptr ? Info->Description.Variations.Find(TEXT("role_name")) : nullptr;
    AActor *Actor = const_cast<FCarlaActor *>(CarlaActor)->GetActor();
    if (Role != nullptr && Role->Value == RoleName && IsValid(Actor))
    {
      return Actor;
    }
  }
  return nullptr;
}

void USimDriveDriverViewSubsystem::Attach(AActor &Target)
{
  Release();
  UWorld *World = GetWorld();
  APlayerController *Player = World != nullptr ? World->GetFirstPlayerController() : nullptr;
  if (Player == nullptr)
  {
    return;
  }
  FActorSpawnParameters Params;
  Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
  ASimDriveDriverView *NewView = World->SpawnActor<ASimDriveDriverView>(
      ASimDriveDriverView::StaticClass(), Target.GetActorTransform(), Params);
  if (NewView == nullptr)
  {
    return;
  }
  NewView->AttachToActor(&Target, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
  NewView->SetActorRelativeLocation(SeatLocation(Target));
  NewView->SetActorRelativeRotation(FRotator::ZeroRotator);
  NewView->Camera->SetFieldOfView(CVarFov.GetValueOnGameThread());
  Player->SetViewTarget(NewView);
  Vehicle = &Target;
  View = NewView;
  if (!CVarCabin.GetValueOnGameThread().IsEmpty())
  {
    AttachCabin(Target, *NewView, *Player);
  }
  UE_LOG(LogCarla, Log, TEXT("SimDrive: driver view attached to %s at %s"),
      *Target.GetName(), *SeatLocation(Target).ToString());
}

void USimDriveDriverViewSubsystem::AttachCabin(AActor &Target, ASimDriveDriverView &NewView, APlayerController &Player)
{
  const FString Path = CVarCabin.GetValueOnGameThread();
  FActorSpawnParameters Params;
  Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
  ASimDriveCabin *NewCabin = GetWorld()->SpawnActor<ASimDriveCabin>(
      ASimDriveCabin::StaticClass(), Target.GetActorTransform(), Params);
  if (NewCabin == nullptr || NewCabin->LoadFromFile(Path) == 0)
  {
    if (NewCabin != nullptr)
    {
      NewCabin->Destroy();
    }
    UE_LOG(LogCarla, Warning, TEXT("SimDrive: no cabin openings from %s; keeping the full virtual view"), *Path);
    return;
  }
  const FSimDriveCalibration &Calib = NewCabin->GetCalibration();
  if (Calib.IsStage())
  {
    // Real cockpit calibrated in the headset: the openings are in tracking space, so they hang from
    // the tracking origin (the driver view's root, parent of the HMD-locked camera) and match the
    // real glass by construction. The root goes where the reference eye lands on the virtual seat.
    NewCabin->AttachToActor(&NewView, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
    NewView.SetActorRelativeTransform(Calib.TrackingToVehicle(SeatLocation(Target)));
    const bool bHmd = GEngine != nullptr && GEngine->IsStereoscopic3D();
    if (!bHmd)
    {
      // on a monitor (no head tracking) look from the reference eye, forward
      NewView.Camera->SetRelativeLocation(Calib.Eye);
      NewView.Camera->SetRelativeRotation(FRotator(0.0, FMath::RadiansToDegrees(FMath::Atan2(Calib.Forward.Y, Calib.Forward.X)), 0.0));
    }
    UE_LOG(LogCarla, Log, TEXT("SimDrive: calibrated cockpit (stage space): tracking origin at %s in the vehicle"),
        *NewView.GetRootComponent()->GetRelativeTransform().ToString());
  }
  else
  {
    NewCabin->AttachToActor(&Target, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
  }
  NewCabin->Openings->SetRenderInMainPass(CVarShowOpenings.GetValueOnGameThread() != 0);
  Cabin = NewCabin;
  // The real cockpit replaces the virtual one: hide the ego car from the driver (not from mirrors).
  // Only its own primitives: HiddenActors would also hide everything attached to it (the cabin).
  TInlineComponentArray<UPrimitiveComponent *> CarPrimitives;
  Target.GetComponents(CarPrimitives);
  for (UPrimitiveComponent *Primitive : CarPrimitives)
  {
    Player.HiddenPrimitiveComponents.AddUnique(Primitive);
  }
  if (UMaterialInterface *Base = LoadObject<UMaterialInterface>(nullptr, MaskMaterialPath))
  {
    MaskMaterial = UMaterialInstanceDynamic::Create(Base, this);
    NewView.Camera->PostProcessSettings.AddBlendable(MaskMaterial, 1.0f);
    UpdateCabinDebug();
  }
  else
  {
    UE_LOG(LogCarla, Warning, TEXT("SimDrive: mask material %s not found"), MaskMaterialPath);
  }
  UE_LOG(LogCarla, Log, TEXT("SimDrive: mixed-reality cabin from %s"), *Path);
}

void USimDriveDriverViewSubsystem::UpdateCabinDebug()
{
  if (MaskMaterial != nullptr)
  {
    MaskMaterial->SetScalarParameterValue(TEXT("DebugAmount"), CVarCabinDebug.GetValueOnGameThread());
  }
}

void USimDriveDriverViewSubsystem::Release()
{
  UWorld *World = GetWorld();
  APlayerController *Player = World != nullptr ? World->GetFirstPlayerController() : nullptr;
  if (ASimDriveDriverView *OldView = View.Get())
  {
    if (Player != nullptr && Player->GetViewTarget() == OldView)
    {
      Player->SetViewTarget(Player->GetPawn());
    }
    OldView->Destroy();
  }
  if (Player != nullptr && Vehicle.IsValid())
  {
    TInlineComponentArray<UPrimitiveComponent *> CarPrimitives;
    Vehicle->GetComponents(CarPrimitives);
    for (UPrimitiveComponent *Primitive : CarPrimitives)
    {
      Player->HiddenPrimitiveComponents.Remove(Primitive);
    }
  }
  if (ASimDriveCabin *OldCabin = Cabin.Get())
  {
    OldCabin->Destroy();
  }
  Cabin.Reset();
  MaskMaterial = nullptr;
  View.Reset();
  Vehicle.Reset();
}

void USimDriveDriverViewSubsystem::Tick(float DeltaTime)
{
  if (CVarDriverView.GetValueOnGameThread() == 0)
  {
    if (View.IsValid())
    {
      Release();
    }
    return;
  }
  if (Vehicle.IsValid() && View.IsValid())
  {
    View->Camera->SetFieldOfView(CVarFov.GetValueOnGameThread());
    UpdateCabinDebug();
    if (ASimDriveCabin *ActiveCabin = Cabin.Get())
    {
      // eye = the driver camera (includes the HMD pose in VR; one frame old at this point)
      ActiveCabin->UpdateMirrors(View->Camera->GetComponentLocation());
    }
    return;
  }
  if (View.IsValid() || Vehicle.IsValid())
  {
    Release();  // the ego vehicle was destroyed: back to the spectator until a new one appears
  }
  if (AActor *Ego = FindEgoVehicle(CVarRoleName.GetValueOnGameThread()))
  {
    Attach(*Ego);
  }
}
