// SimDrive (Robix Technologies): driver's-seat view attached to the ego vehicle.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveDriverView.h"
#include "Carla/SimDrive/SimDriveAnchor.h"
#include "Carla/SimDrive/SimDriveCabin.h"
#include "Carla/SimDrive/SimDriveCalibrator.h"
#include "Carla/SimDrive/SimDriveSimMenu.h"
#include "Carla.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"

#include <util/ue-header-guard-begin.h>
#include "Camera/CameraComponent.h"
#include "ProceduralMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "Components/StereoLayerComponent.h"
#include "Engine/Texture2D.h"
#include "ImageUtils.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Engine/Engine.h"
#include "Engine/GameInstance.h"
#include "InputCoreTypes.h"
#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include "Subsystems/GameInstanceSubsystem.h"
#include "StereoRendering.h"
#include "IXRTrackingSystem.h"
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

  TAutoConsoleVariable<int32> CVarHideEgo(
      TEXT("simdrive.DriverView.HideEgo"), 1,
      TEXT("Mixed reality (simdrive.Cabin): 1 hides the whole ego car from the driver (so its interior cannot ")
      TEXT("cover the real cockpit), 0 shows it all (the mask still shows the simulation only through the window ")
      TEXT("openings), 2 shows only the bonnet and the doors with their outside mirrors (cars built from parts, ")
      TEXT("like the UE 5.8 Tesla; others stay hidden). Can be changed live."),
      ECVF_Default);

  TAutoConsoleVariable<float> CVarVrStartDelay(
      TEXT("simdrive.VR.StartDelay"), 0.0f,
      TEXT("Seconds after start-up to switch on stereo / the XR session (0 = off). Launch without -vr: the ")
      TEXT("Meta XR Simulator drops a session whose app stalls for ~2 s, and CARLA stalls while loading."));

  TAutoConsoleVariable<int32> CVarCalib(
      TEXT("simdrive.Calib"), 0,
      TEXT("1: in-headset calibration of the real cockpit's windows (also F8). Saved to Saved/SimDrive/cabina.json. ")
      TEXT("2: re-align the saved calibration by touching its three fixed marks again (also F10)."));

  TAutoConsoleVariable<int32> CVarAnchor(
      TEXT("simdrive.Anchor"), 1,
      TEXT("1: on start, find the calibration's Meta spatial anchor and move the cabin by however much the ")
      TEXT("headset's tracking space moved since calibrating. 0: use the saved calibration as it is."));

  TAutoConsoleVariable<float> CVarCabinDebug(
      TEXT("simdrive.Cabin.Debug"), 0.0f,
      TEXT("0..1: paint the passthrough area with a debug colour to check the mask on a monitor."),
      ECVF_Default);

  TAutoConsoleVariable<FString> CVarLogo(
      TEXT("simdrive.Logo"), TEXT("SimDrive/logo_anim"),
      TEXT("Shown in the headset until the car appears (relative to the project's Content folder if not ")
      TEXT("absolute): an image, or a folder with anim.txt ('file seconds [loop]' per line, made by ")
      TEXT("scripts/render_logo_anim.py) played as an animation whose 'loop' frames repeat. Empty: none."));

  TAutoConsoleVariable<int32> CVarInvertAlpha(
      TEXT("simdrive.Cabin.InvertAlpha"), 1,
      TEXT("1: the mask writes 1 - opening as alpha (Meta runtime over Link: simulation in the openings, ")
      TEXT("real cabin elsewhere). 0: direct alpha, if a runtime shows it the other way round."),
      ECVF_Default);

  TAutoConsoleVariable<int32> CVarShowOpenings(
      TEXT("simdrive.Cabin.ShowOpenings"), 0,
      TEXT("1: also draw the cabin opening polygons in the image (to check their placement)."),
      ECVF_Default);

  TAutoConsoleVariable<FString> CVarPassthrough(
      TEXT("simdrive.VR.Passthrough"), TEXT("auto"),
      TEXT("How the real cabin shows behind the mask: auto (Meta passthrough on a Meta runtime, else the ")
      TEXT("standard OpenXR alpha-blend mode: Varjo XR-4, Steam Frame...), meta, openxr, off."),
      ECVF_Default);

  /// Calls a static UFUNCTION with one uint8 parameter by reflection (no build dependency on its module).
  bool CallStaticByte(const TCHAR *ClassPath, const TCHAR *Function, uint8 Value)
  {
    UClass *Class = FindObject<UClass>(nullptr, ClassPath);
    UFunction *Fn = Class != nullptr ? Class->FindFunctionByName(FName(Function)) : nullptr;
    if (Fn == nullptr || Fn->ParmsSize < 1)
    {
      return false;
    }
    uint8 *Params = static_cast<uint8 *>(FMemory_Alloca(Fn->ParmsSize));
    FMemory::Memzero(Params, Fn->ParmsSize);
    Params[0] = Value;
    Class->GetDefaultObject()->ProcessEvent(Fn, Params);
    return true;
  }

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
  if (CVarCabin.GetValueOnGameThread().IsEmpty() && FPaths::FileExists(FSimDriveCalibration::DefaultPath()))
  {
    // persistence: the cockpit calibrated in the headset loads by itself on every start
    CVarCabin->Set(*FSimDriveCalibration::DefaultPath(), ECVF_SetByConsole);
  }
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
  SetupMask(Target, NewView, Player);
  UE_LOG(LogCarla, Log, TEXT("SimDrive: mixed-reality cabin from %s"), *Path);
}

void USimDriveDriverViewSubsystem::SetupMask(AActor &Target, ASimDriveDriverView &NewView, APlayerController &Player)
{
  // The real cockpit replaces the virtual one: hide the ego car from the driver (not from mirrors), unless
  // simdrive.DriverView.HideEgo 0 (see ApplyEgoVisibility).
  bMaskActive = true;
  AppliedHideEgo = -1;
  ApplyEgoVisibility(Target, Player);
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
  StartPassthrough();
}

void USimDriveDriverViewSubsystem::StartPassthrough()
{
  if (bPassthroughStarted || GEngine == nullptr || !GEngine->IsStereoscopic3D())
  {
    return;
  }
  const FString Mode = CVarPassthrough.GetValueOnGameThread().ToLower();
  if (Mode == TEXT("off"))
  {
    bPassthroughStarted = true;
    return;
  }
  const FString Runtime = GEngine->XRSystem.IsValid() ? GEngine->XRSystem->GetVersionString() : FString();
  const bool bMetaRuntime = Runtime.Contains(TEXT("Meta")) || Runtime.Contains(TEXT("Oculus"));
  if (Mode == TEXT("openxr") || (Mode == TEXT("auto") && !bMetaRuntime))
  {
    // standard OpenXR mixed reality: the runtime composites the camera image wherever the frame's
    // alpha is 0 (the cabin mask writes it; r.PostProcessing.PropagateAlpha keeps it)
    constexpr uint8 AlphaBlend = 3;  // XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND
    if (CallStaticByte(TEXT("/Script/OpenXRHMD.OpenXRBlueprintFunctionLibrary"), TEXT("SetEnvironmentBlendMode"), AlphaBlend))
    {
      bPassthroughStarted = true;
      UE_LOG(LogCarla, Log, TEXT("SimDrive: OpenXR alpha-blend passthrough requested (runtime: %s)"), *Runtime);
      return;
    }
    UE_LOG(LogCarla, Warning, TEXT("SimDrive: OpenXR blend mode not available (runtime: %s)"), *Runtime);
    if (Mode == TEXT("openxr"))
    {
      return;
    }
  }
  UWorld *World = GetWorld();
  UGameInstance *Game = World != nullptr ? World->GetGameInstance() : nullptr;
  UClass *Class = FindObject<UClass>(nullptr, TEXT("/Script/OculusXRPassthrough.OculusXRPassthroughSubsystem"));
  UGameInstanceSubsystem *Passthrough = (Game != nullptr && Class != nullptr) ? Game->GetSubsystemBase(Class) : nullptr;
  UFunction *Init = Passthrough != nullptr ? Passthrough->FindFunction(TEXT("InitializePersistentPassthrough")) : nullptr;
  if (Init == nullptr)
  {
    UE_LOG(LogCarla, Warning, TEXT("SimDrive: Meta XR passthrough not available (no real cabin behind the mask)"));
    return;
  }
  // default parameters: visible, reconstructed layer, underlay (behind the transparent mask)
  uint8 *Params = static_cast<uint8 *>(FMemory_Alloca(Init->ParmsSize));
  FMemory::Memzero(Params, Init->ParmsSize);
  for (TFieldIterator<FProperty> It(Init); It && It->HasAnyPropertyFlags(CPF_Parm); ++It)
  {
    It->InitializeValue_InContainer(Params);
  }
  Passthrough->ProcessEvent(Init, Params);
  for (TFieldIterator<FProperty> It(Init); It && It->HasAnyPropertyFlags(CPF_Parm); ++It)
  {
    It->DestroyValue_InContainer(Params);
  }
  bPassthroughStarted = true;
  UE_LOG(LogCarla, Log, TEXT("SimDrive: Meta XR persistent passthrough started (underlay)"));
}

void USimDriveDriverViewSubsystem::UpdateSimMenu()
{
  // F6: the simulation menu (respawn, traffic, pedestrians, weather, events), shown by a calibrator
  // on its simulation page (the same menu as F8); F6 again, B or "Cerrar" closes it
  UWorld *World = GetWorld();
  APlayerController *Player = World != nullptr ? World->GetFirstPlayerController() : nullptr;
  ASimDriveCalibrator *Shown = SimView.Get();
  const bool bToggle = Player != nullptr && Player->WasInputKeyJustPressed(EKeys::F6);
  if (Shown != nullptr && (bToggle || Shown->WantsToLeave()))
  {
    Shown->Destroy();
    SimView.Reset();
    if (ASimDriveSimMenu *Logic = SimMenu.Get())
    {
      Logic->Destroy();
    }
    SimMenu.Reset();
    return;
  }
  if (Shown == nullptr && bToggle && View.IsValid() && !Calibrator.IsValid())
  {
    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    ASimDriveSimMenu *Logic = World->SpawnActor<ASimDriveSimMenu>(ASimDriveSimMenu::StaticClass(), FTransform::Identity, Params);
    ASimDriveCalibrator *Menu = World->SpawnActor<ASimDriveCalibrator>(ASimDriveCalibrator::StaticClass(), View->GetActorTransform(), Params);
    if (Logic != nullptr && Menu != nullptr)
    {
      Logic->Begin();
      Menu->BeginSim(*View, *Logic);
      SimMenu = Logic;
      SimView = Menu;
    }
  }
}

void USimDriveDriverViewSubsystem::UpdateCalibration()
{
  UWorld *World = GetWorld();
  APlayerController *Player = World != nullptr ? World->GetFirstPlayerController() : nullptr;
  if (Player != nullptr && !SimView.IsValid() && Player->WasInputKeyJustPressed(EKeys::F8))
  {
    CVarCalib->Set(CVarCalib.GetValueOnGameThread() == 0 ? 1 : 0, ECVF_SetByConsole);
  }
  if (Player != nullptr && !SimView.IsValid() && Player->WasInputKeyJustPressed(EKeys::F10))
  {
    CVarCalib->Set(CVarCalib.GetValueOnGameThread() == 0 ? 2 : 0, ECVF_SetByConsole);
  }
  const bool bWanted = CVarCalib.GetValueOnGameThread() != 0;
  const bool bRealign = CVarCalib.GetValueOnGameThread() == 2;
  ASimDriveCalibrator *Active = Calibrator.Get();
  if (Active != nullptr && (Active->IsFinished() || Active->WantsToLeave() || !bWanted))
  {
    if (!Active->IsFinished())
    {
      // left without saving (menu, F8/F10 again or the console): the preview changed the live cabin
      // while calibrating, so go back to what is saved (openings only: the mirrors never changed)
      CVarCalib->Set(0, ECVF_SetByConsole);
      const FString SavedPath = CVarCabin.GetValueOnGameThread();
      FSimDriveCalibration Saved;
      ASimDriveCabin *Live = Cabin.Get();
      // only a headset-space calibration fits this cabin (it hangs from the tracking origin)
      if (Live != nullptr && !SavedPath.IsEmpty() && Saved.Load(SavedPath) && Saved.IsStage())
      {
        Live->SetCalibration(Saved);
        if (View.IsValid() && Vehicle.IsValid())
        {
          View->SetActorRelativeTransform(Saved.TrackingToVehicle(SeatLocation(*Vehicle)));
        }
        UE_LOG(LogCarla, Log, TEXT("SimDrive calib: left without saving; cabin back to %s"), *SavedPath);
      }
      else
      {
        UE_LOG(LogCarla, Log, TEXT("SimDrive calib: left without saving (no saved calibration: the preview stays)"));
      }
    }
    if (Active->IsFinished())
    {
      CVarCabin->Set(*FSimDriveCalibration::DefaultPath(), ECVF_SetByConsole);  // what is on screen now
      CVarCalib->Set(0, ECVF_SetByConsole);
    }
    Active->Destroy();
    Calibrator.Reset();
    return;
  }
  if (Active != nullptr || !bWanted || !View.IsValid() || !Vehicle.IsValid() || Player == nullptr)
  {
    return;
  }
  if (bRealign && (!Cabin.IsValid() || !Cabin->GetCalibration().IsStage() || Cabin->GetCalibration().Marks.Num() != 3))
  {
    UE_LOG(LogCarla, Warning, TEXT("SimDrive: nothing to re-align: no saved cockpit calibration with 3 marks (calibrate first: F8)"));
    CVarCalib->Set(0, ECVF_SetByConsole);
    return;
  }
  // a cabin in tracking space to draw the openings into (a fresh one when there is none, or when
  // the current one belongs to a virtual car)
  ASimDriveCabin *Target = Cabin.Get();
  if (Target == nullptr || !Target->GetCalibration().IsStage())
  {
    if (Target != nullptr)
    {
      Target->Destroy();
    }
    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    Target = World->SpawnActor<ASimDriveCabin>(ASimDriveCabin::StaticClass(), View->GetActorTransform(), Params);
    Target->AttachToActor(View.Get(), FAttachmentTransformRules::SnapToTargetNotIncludingScale);
    Cabin = Target;
    if (MaskMaterial == nullptr)
    {
      SetupMask(*Vehicle, *View, *Player);
    }
  }
  FActorSpawnParameters Params;
  Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
  ASimDriveCalibrator *NewCalibrator = World->SpawnActor<ASimDriveCalibrator>(
      ASimDriveCalibrator::StaticClass(), View->GetActorTransform(), Params);
  NewCalibrator->Begin(*View, *Target, Target->GetCalibration(), bRealign);
  Calibrator = NewCalibrator;
}

void USimDriveDriverViewSubsystem::TryAnchorAlignment()
{
  ASimDriveCabin *C = Cabin.Get();
  if (bAnchorTried || C == nullptr || Calibrator.IsValid() || CVarAnchor.GetValueOnGameThread() == 0
      || !C->GetCalibration().IsStage() || C->GetCalibration().AnchorUuid.IsEmpty()
      || GEngine == nullptr || !GEngine->IsStereoscopic3D() || !GEngine->XRSystem.IsValid())
  {
    return;
  }
  // wait until the headset really tracks (the session may start late: simdrive.VR.StartDelay)
  FQuat Orientation;
  FVector Position;
  if (!GEngine->XRSystem->GetCurrentPose(IXRTrackingSystem::HMDDeviceId, Orientation, Position) || ++TrackedFrames < 60)
  {
    return;
  }
  bAnchorTried = true;
  const FString Uuid = C->GetCalibration().AnchorUuid;
  UE_LOG(LogCarla, Log, TEXT("SimDrive: looking for the cockpit's spatial anchor %s"), *Uuid);
  TWeakObjectPtr<USimDriveDriverViewSubsystem> Self = this;
  SimDriveAnchor::LocateAndKeep(Uuid, [Self, Uuid](bool bOk, uint64 Handle, const FTransform &Now, const FString &Why)
  {
    USimDriveDriverViewSubsystem *S = Self.Get();
    if (S == nullptr || S->Cabin.Get() == nullptr)
    {
      SimDriveAnchor::Release(Handle);  // detached meanwhile
      return;
    }
    S->ApplyAnchor(bOk, Now, Why);
    if (bOk)
    {
      SimDriveAnchor::Release(S->AnchorHandle);
      S->AnchorHandle = Handle;  // keep following it
      S->AnchorHandleUuid = Uuid;
    }
  });
}

void USimDriveDriverViewSubsystem::FollowAnchor(float DeltaTime)
{
  if (AnchorHandle == 0)
  {
    return;
  }
  AnchorClock -= DeltaTime;
  if (AnchorClock > 0.0f)
  {
    return;
  }
  AnchorClock = 1.0f;
  const ASimDriveCabin *C = Cabin.Get();
  if (C == nullptr || Calibrator.IsValid() || CVarAnchor.GetValueOnGameThread() == 0
      || C->GetCalibration().AnchorUuid != AnchorHandleUuid)
  {
    return;  // calibrating, switched off, or a new calibration with its own anchor
  }
  FTransform Now;
  if (SimDriveAnchor::PoseNow(AnchorHandle, Now))
  {
    ApplyAnchor(true, Now, FString(), true);
  }
}

void USimDriveDriverViewSubsystem::ApplyAnchor(bool bOk, const FTransform &AnchorNow, const FString &Why, bool bLive)
{
  ASimDriveCabin *C = Cabin.Get();
  ASimDriveDriverView *V = View.Get();
  AActor *Car = Vehicle.Get();
  if (C == nullptr || V == nullptr || Car == nullptr)
  {
    return;
  }
  if (!bOk)
  {
    UE_LOG(LogCarla, Warning, TEXT("SimDrive: spatial anchor not found (%s): cabin as saved. If the windows do not ")
        TEXT("match the real glass, re-align with the marks (F10)."), *Why);
    return;
  }
  FSimDriveCalibration NewCalib = C->GetCalibration();
  const FTransform Delta = SimDriveAnchor::Displacement(NewCalib.AnchorPose, AnchorNow);
  const double MovedCm = Delta.GetLocation().Size();
  const double TurnedDeg = FMath::RadiansToDegrees(Delta.GetRotation().GetAngle());
  if (bLive ? (MovedCm < 1.5 && TurnedDeg < 0.5) : (MovedCm < 0.5 && TurnedDeg < 0.3))
  {
    if (!bLive)
    {
      UE_LOG(LogCarla, Log, TEXT("SimDrive: spatial anchor where it was at calibration (%.1f cm, %.2f deg): nothing to move"), MovedCm, TurnedDeg);
    }
    return;  // live: tracking noise, not a move
  }
  NewCalib.Transform(Delta);  // also brings AnchorPose to where the anchor is now
  C->SetCalibration(NewCalib);
  V->SetActorRelativeTransform(NewCalib.TrackingToVehicle(SeatLocation(*Car)));
  const FString Path = CVarCabin.GetValueOnGameThread();
  if (!Path.IsEmpty())
  {
    // the first re-alignment of each attach keeps a copy of the file as it was (Saved/SimDrive/cabinas/copias)
    NewCalib.Save(Path, !bAnchorBackedUp);
    bAnchorBackedUp = true;
  }
  UE_LOG(LogCarla, Log, TEXT("SimDrive: cabin re-aligned with its spatial anchor%s: tracking space moved %.1f cm and turned %.1f deg %s%s"),
      bLive ? TEXT(" (live)") : TEXT(""), MovedCm, TurnedDeg, bLive ? TEXT("just now") : TEXT("since calibrating"),
      MovedCm > 500.0 ? TEXT(" (large: check the windows)") : TEXT(""));
}

void USimDriveDriverViewSubsystem::ApplyEgoVisibility(AActor &Target, APlayerController &Player)
{
  const int32 Wanted = FMath::Clamp(CVarHideEgo.GetValueOnGameThread(), 0, 2);
  if (!bMaskActive || Wanted == AppliedHideEgo)
  {
    return;
  }
  // Only the car's own primitives: HiddenActors would also hide everything attached to it (the cabin).
  TInlineComponentArray<UPrimitiveComponent *> CarPrimitives;
  Target.GetComponents(CarPrimitives);
  int32 Shown = 0;
  for (UPrimitiveComponent *Primitive : CarPrimitives)
  {
    bool bHide = Wanted == 1;
    if (Wanted == 2)
    {
      // Cars built from parts (e.g. the UE 5.8 Tesla: SM_Model3_Body holds the whole interior, SM_Model3_Hood
      // only paint, the doors carry the outside mirrors): keep the bonnet and the doors, hide everything else.
      // A car made of one skeletal mesh has no such parts and stays hidden, as with 1.
      const UStaticMeshComponent *Part = Cast<UStaticMeshComponent>(Primitive);
      const FString Mesh = (Part != nullptr && Part->GetStaticMesh() != nullptr) ? Part->GetStaticMesh()->GetName() : FString();
      bHide = !(Mesh.Contains(TEXT("Hood")) || Mesh.Contains(TEXT("Bonnet")) || Mesh.Contains(TEXT("Door"))
                || Mesh.Contains(TEXT("Mirror")));
    }
    if (bHide)
    {
      Player.HiddenPrimitiveComponents.AddUnique(Primitive);
    }
    else
    {
      Player.HiddenPrimitiveComponents.Remove(Primitive);
      ++Shown;
    }
  }
  AppliedHideEgo = Wanted;
  UE_LOG(LogCarla, Log, TEXT("SimDrive: simdrive.DriverView.HideEgo %d: %d of %d ego car parts shown to the driver"),
      Wanted, Shown, CarPrimitives.Num());
}

void USimDriveDriverViewSubsystem::UpdateCabinDebug()
{
  if (MaskMaterial != nullptr)
  {
    MaskMaterial->SetScalarParameterValue(TEXT("DebugAmount"), CVarCabinDebug.GetValueOnGameThread());
    MaskMaterial->SetScalarParameterValue(TEXT("InvertAlpha"), CVarInvertAlpha.GetValueOnGameThread() != 0 ? 1.0f : 0.0f);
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
  bMaskActive = false;
  AppliedHideEgo = -1;
  if (ASimDriveCalibrator *OldCalibrator = Calibrator.Get())
  {
    OldCalibrator->Destroy();
  }
  Calibrator.Reset();
  if (ASimDriveSimMenu *OldMenu = SimMenu.Get())
  {
    OldMenu->Destroy();
  }
  SimMenu.Reset();
  if (ASimDriveCalibrator *OldSimView = SimView.Get())
  {
    OldSimView->Destroy();
  }
  SimView.Reset();
  if (ASimDriveCabin *OldCabin = Cabin.Get())
  {
    OldCabin->Destroy();
  }
  Cabin.Reset();
  MaskMaterial = nullptr;
  View.Reset();
  Vehicle.Reset();
  bAnchorTried = false;
  bRecentered = false;
  TrackedFrames = 0;
  SimDriveAnchor::Release(AnchorHandle);
  AnchorHandle = 0;
  AnchorHandleUuid.Reset();
  bAnchorBackedUp = false;
}

void USimDriveDriverViewSubsystem::TryRecenter()
{
  ASimDriveDriverView *V = View.Get();
  AActor *Car = Vehicle.Get();
  const ASimDriveCabin *C = Cabin.Get();
  if (V == nullptr || Car == nullptr || Calibrator.IsValid() || (C != nullptr && C->GetCalibration().IsStage())
      || GEngine == nullptr || !GEngine->IsStereoscopic3D() || !GEngine->XRSystem.IsValid())
  {
    return;  // a calibrated cockpit places the head itself (stage space)
  }
  const APlayerController *Player = GetWorld() != nullptr ? GetWorld()->GetFirstPlayerController() : nullptr;
  const bool bAsked = Player != nullptr && Player->WasInputKeyJustPressed(EKeys::F7);
  FQuat Orientation;
  FVector Position;
  if (!GEngine->XRSystem->GetCurrentPose(IXRTrackingSystem::HMDDeviceId, Orientation, Position))
  {
    return;
  }
  if (!bAsked && (bRecentered || ++TrackedFrames < 60))
  {
    return;
  }
  bRecentered = true;
  const FRotator Turn(0.0, -Orientation.Rotator().Yaw, 0.0);
  const FVector Seat = SeatLocation(*Car);
  V->SetActorRelativeRotation(Turn);
  V->SetActorRelativeLocation(Seat - Turn.RotateVector(Position));
  UE_LOG(LogCarla, Log, TEXT("SimDrive: head %s (tracking space) put on the driver's eyes %s%s"),
      *Position.ToString(), *Seat.ToString(), bAsked ? TEXT(" (F7)") : TEXT(""));
}

void USimDriveDriverViewSubsystem::RunConsoleFile(float DeltaTime)
{
  // Console mailbox for local tools (the CARLA API cannot run console commands): every half second,
  // Saved/SimDrive/consola.txt is read, each line run as a console command, and the file deleted.
  ConsoleClock -= DeltaTime;
  if (ConsoleClock > 0.0f)
  {
    return;
  }
  ConsoleClock = 0.5f;
  const FString Path = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("SimDrive"), TEXT("consola.txt"));
  if (!FPaths::FileExists(Path))
  {
    return;
  }
  FString Text;
  const bool bRead = FFileHelper::LoadFileToString(Text, *Path);
  IFileManager::Get().Delete(*Path);
  if (!bRead || GEngine == nullptr)
  {
    return;
  }
  TArray<FString> Lines;
  Text.ParseIntoArrayLines(Lines);
  for (const FString &Line : Lines)
  {
    const FString Command = Line.TrimStartAndEnd();
    if (!Command.IsEmpty() && !Command.StartsWith(TEXT("#")))
    {
      UE_LOG(LogCarla, Log, TEXT("SimDrive console file: %s"), *Command);
      GEngine->Exec(GetWorld(), *Command);
    }
  }
}

void USimDriveDriverViewSubsystem::Tick(float DeltaTime)
{
  RunConsoleFile(DeltaTime);
  const float StereoDelay = CVarVrStartDelay.GetValueOnGameThread();
  if (StereoDelay > 0.0f && !bStereoRequested && GetWorld() != nullptr && GetWorld()->GetTimeSeconds() > StereoDelay
      && GEngine != nullptr && GEngine->StereoRenderingDevice.IsValid())
  {
    bStereoRequested = true;
    GEngine->StereoRenderingDevice->EnableStereo(true);
    UE_LOG(LogCarla, Log, TEXT("SimDrive: stereo / XR session switched on after %.0f s"), StereoDelay);
  }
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
    UpdateLogo(false);
    View->Camera->SetFieldOfView(CVarFov.GetValueOnGameThread());
    UpdateCabinDebug();
    if (APlayerController *Player = GetWorld()->GetFirstPlayerController())
    {
      ApplyEgoVisibility(*Vehicle, *Player);
    }
    if (MaskMaterial != nullptr && !bPassthroughStarted)
    {
      StartPassthrough();  // VR may come on after the view (simdrive.VR.StartDelay)
    }
    UpdateCalibration();
    UpdateSimMenu();
    TryAnchorAlignment();
    FollowAnchor(DeltaTime);
    TryRecenter();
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
  UpdateLogo(!View.IsValid());
}

void USimDriveDriverViewSubsystem::UpdateLogo(bool bWanted)
{
  const FString Setting = CVarLogo.GetValueOnGameThread();
  const bool bShow = bWanted && !Setting.IsEmpty() && !bLogoFailed && GEngine != nullptr && GEngine->IsStereoscopic3D();
  if (!bShow)
  {
    if (LogoLayer != nullptr)
    {
      LogoLayer->SetVisibility(false);
    }
    return;
  }
  if (LogoFrames.Num() == 0)
  {
    const FString Path = FPaths::IsRelative(Setting) ? FPaths::Combine(FPaths::ProjectContentDir(), Setting) : Setting;
    const FString List = FPaths::Combine(Path, TEXT("anim.txt"));
    TArray<FString> Lines;
    if (FPaths::FileExists(List) && FFileHelper::LoadFileToStringArray(Lines, *List))
    {
      // animation: one texture per line, its duration, and where the looping part starts
      for (const FString &Line : Lines)
      {
        TArray<FString> Parts;
        Line.ParseIntoArrayWS(Parts);
        if (Parts.Num() < 2)
        {
          continue;
        }
        if (UTexture2D *Frame = FImageUtils::ImportFileAsTexture2D(FPaths::Combine(Path, Parts[0])))
        {
          if (Parts.Num() > 2 && Parts[2] == TEXT("loop") && LogoLoopStart == INDEX_NONE)
          {
            LogoLoopStart = LogoFrames.Num();
          }
          LogoFrames.Add(Frame);
          LogoDurations.Add(FMath::Max(0.01f, FCString::Atof(*Parts[1])));
        }
      }
    }
    else if (UTexture2D *Still = FImageUtils::ImportFileAsTexture2D(Path))
    {
      LogoFrames.Add(Still);
      LogoDurations.Add(1.0f);
    }
    if (LogoFrames.Num() == 0)
    {
      bLogoFailed = true;
      UE_LOG(LogCarla, Warning, TEXT("SimDrive: logo %s not loaded"), *Path);
      return;
    }
    LogoLoopStart = LogoLoopStart == INDEX_NONE ? 0 : LogoLoopStart;
    LogoFrame = 0;
    LogoClock = 0.0f;
    UE_LOG(LogCarla, Log, TEXT("SimDrive: logo %s: %d frame(s), loop from %d"), *Path, LogoFrames.Num(), LogoLoopStart);
  }
  if (LogoLayer == nullptr && GetWorld() != nullptr)
  {
    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    LogoActor = GetWorld()->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, Params);
    if (LogoActor == nullptr)
    {
      return;
    }
    LogoLayer = NewObject<UStereoLayerComponent>(LogoActor);
    if (FProperty *Type = UStereoLayerComponent::StaticClass()->FindPropertyByName(TEXT("StereoLayerType")))
    {
      *Type->ContainerPtrToValuePtr<uint8>(LogoLayer) = static_cast<uint8>(SLT_FaceLocked);
    }
    LogoActor->SetRootComponent(LogoLayer);
    LogoLayer->RegisterComponent();
    // 2 m ahead and 5 m wide: the logo's black fills most of the view, like a loading room
    LogoLayer->SetTexture(LogoFrames[0]);
    const double Aspect = LogoFrames[0]->GetSizeX() > 0 ? double(LogoFrames[0]->GetSizeY()) / LogoFrames[0]->GetSizeX() : 1.0;
    LogoLayer->SetQuadSize(FVector2D(500.0, 500.0 * Aspect));
    LogoLayer->SetRelativeLocation(FVector(200.0, 0.0, 0.0));
    LogoLayer->SetPriority(5);
    UE_LOG(LogCarla, Log, TEXT("SimDrive: logo shown until the car appears"));
  }
  if (LogoLayer != nullptr)
  {
    LogoLayer->SetVisibility(true);
    // play the animation: intro once, then the 'loop' frames over and over while it is shown
    LogoClock += GetWorld() != nullptr ? GetWorld()->GetDeltaSeconds() : 0.0f;
    if (LogoFrames.Num() > 1 && LogoClock >= LogoDurations[LogoFrame])
    {
      LogoClock = 0.0f;
      LogoFrame = LogoFrame + 1 < LogoFrames.Num() ? LogoFrame + 1 : LogoLoopStart;
      LogoLayer->SetTexture(LogoFrames[LogoFrame]);
    }
  }
}
