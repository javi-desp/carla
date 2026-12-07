// SimDrive (Robix Technologies): Meta spatial anchor for the cockpit calibrated in the headset.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveAnchor.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "Containers/Ticker.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Camera/PlayerCameraManager.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "IXRTrackingSystem.h"
#if WITH_SIMDRIVE_ANCHORS
#include "OculusXRAnchorBPFunctionLibrary.h"
#include "OculusXRAnchorComponent.h"
#include "OculusXRAnchorTypes.h"
#include "OculusXRAnchors.h"
#endif
#include <util/ue-header-guard-end.h>

FTransform SimDriveAnchor::Displacement(const FTransform &Saved, const FTransform &Now)
{
  // UE order: (A * B) applies A first. Saved^-1 takes a point to the anchor's frame, Now back out.
  return Saved.Inverse() * Now;
}

#if WITH_SIMDRIVE_ANCHORS

namespace
{
  bool Succeeded(EOculusXRAnchorResult::Type Result)
  {
    return UOculusXRAnchorBPFunctionLibrary::IsAnchorResultSuccess(Result);
  }

  /// Polls the runtime until the anchor has a valid pose in tracking space, or gives up.
  void WaitForPose(uint64 Handle, const FString &Uuid, double TimeoutS, SimDriveAnchor::FDone Done)
  {
    const double Start = FPlatformTime::Seconds();
    FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda(
        [Handle, Uuid, TimeoutS, Start, Done](float) -> bool
        {
          FTransform Pose;
          FOculusXRAnchorLocationFlags Flags(0);
          if (UOculusXRAnchorBPFunctionLibrary::TryGetAnchorTransformByHandle(
                  FOculusXRUInt64(Handle), Pose, Flags, EOculusXRAnchorSpace::Tracking) && Flags.IsValid())
          {
            Done(true, Uuid, Pose, FString());
            return false;
          }
          if (FPlatformTime::Seconds() - Start > TimeoutS)
          {
            Done(false, Uuid, FTransform::Identity, TEXT("the headset did not locate the anchor"));
            return false;
          }
          return true;
        }), 0.2f);
  }
} // namespace

bool SimDriveAnchor::IsAvailable()
{
  return GEngine != nullptr && GEngine->XRSystem.IsValid() && GEngine->IsStereoscopic3D();
}

void SimDriveAnchor::CreateAndSave(UWorld &World, const FTransform &WorldPose, FDone Done)
{
  if (!IsAvailable())
  {
    Done(false, FString(), FTransform::Identity, TEXT("no headset"));
    return;
  }
  // a throwaway holder: the anchor component moves its owner every frame, so never the view or the cabin
  FActorSpawnParameters Params;
  Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
  AActor *Holder = World.SpawnActor<AActor>(AActor::StaticClass(), WorldPose, Params);
  if (Holder == nullptr)
  {
    Done(false, FString(), FTransform::Identity, TEXT("could not spawn the anchor holder"));
    return;
  }
  USceneComponent *Root = NewObject<USceneComponent>(Holder, TEXT("AnchorRoot"));
  Holder->SetRootComponent(Root);
  Root->RegisterComponent();
  Holder->SetActorTransform(WorldPose);
  TWeakObjectPtr<AActor> WeakHolder = Holder;
  auto Fail = [WeakHolder, Done](const FString &Why)
  {
    if (WeakHolder.IsValid())
    {
      WeakHolder->Destroy();
    }
    Done(false, FString(), FTransform::Identity, Why);
  };
  EOculusXRAnchorResult::Type Result = EOculusXRAnchorResult::Success;
  const bool bStarted = OculusXRAnchors::FOculusXRAnchors::CreateSpatialAnchor(WorldPose, Holder,
      FOculusXRSpatialAnchorCreateDelegate::CreateLambda(
          [WeakHolder, Done, Fail](EOculusXRAnchorResult::Type Created, UOculusXRAnchorComponent *Anchor)
          {
            if (!Succeeded(Created) || Anchor == nullptr)
            {
              Fail(FString::Printf(TEXT("create failed (%d)"), static_cast<int32>(Created)));
              return;
            }
            EOculusXRAnchorResult::Type SaveStart = EOculusXRAnchorResult::Success;
            const bool bSaving = OculusXRAnchors::FOculusXRAnchors::SaveAnchor(Anchor, EOculusXRSpaceStorageLocation::Local,
                FOculusXRAnchorSaveDelegate::CreateLambda(
                    [WeakHolder, Done, Fail](EOculusXRAnchorResult::Type SavedResult, UOculusXRAnchorComponent *Saved)
                    {
                      if (!Succeeded(SavedResult) || Saved == nullptr)
                      {
                        Fail(FString::Printf(TEXT("save failed (%d)"), static_cast<int32>(SavedResult)));
                        return;
                      }
                      // read the pose back from the runtime: that is the anchor, whatever the runtime's
                      // own tracking-to-world was when it was created
                      WaitForPose(Saved->GetHandle().GetValue(), Saved->GetUUID().ToString(), 5.0,
                          [WeakHolder, Done](bool bOk, const FString &Uuid, const FTransform &Pose, const FString &Message)
                          {
                            if (WeakHolder.IsValid())
                            {
                              WeakHolder->Destroy();  // releases the handle; the saved anchor stays in the headset
                            }
                            Done(bOk, Uuid, Pose, Message);
                          });
                    }),
                SaveStart);
            if (!bSaving)
            {
              Fail(FString::Printf(TEXT("save refused (%d)"), static_cast<int32>(SaveStart)));
            }
          }),
      Result);
  if (!bStarted)
  {
    Fail(FString::Printf(TEXT("spatial anchors not available in this runtime (%d)"), static_cast<int32>(Result)));
  }
}

void SimDriveAnchor::Locate(const FString &Uuid, FDone Done)
{
  if (!IsAvailable())
  {
    Done(false, Uuid, FTransform::Identity, TEXT("no headset"));
    return;
  }
  if (Uuid.Len() != 32)
  {
    Done(false, Uuid, FTransform::Identity, TEXT("invalid anchor UUID in the calibration file"));
    return;
  }
  const TArray<FOculusXRUUID> Ids = {UOculusXRAnchorBPFunctionLibrary::StringToAnchorUUID(Uuid)};
  EOculusXRAnchorResult::Type Result = EOculusXRAnchorResult::Success;
  const bool bStarted = OculusXRAnchors::FOculusXRAnchors::QueryAnchors(Ids, EOculusXRSpaceStorageLocation::Local,
      FOculusXRAnchorQueryDelegate::CreateLambda(
          [Uuid, Done](EOculusXRAnchorResult::Type Queried, const TArray<FOculusXRSpaceQueryResult> &Results)
          {
            if (!Succeeded(Queried) || Results.Num() == 0)
            {
              Done(false, Uuid, FTransform::Identity, FString::Printf(
                  TEXT("anchor not saved in this headset (%d, %d results)"), static_cast<int32>(Queried), Results.Num()));
              return;
            }
            const uint64 Handle = Results[0].Space.Value;
            // a loaded anchor has to be locatable to report a pose (already on for most; harmless if so)
            EOculusXRAnchorResult::Type Ignored = EOculusXRAnchorResult::Success;
            OculusXRAnchors::FOculusXRAnchors::SetComponentStatus(Handle, EOculusXRSpaceComponentType::Locatable, true, 0.0f,
                FOculusXRAnchorSetComponentStatusDelegate::CreateLambda(
                    [](EOculusXRAnchorResult::Type, uint64, EOculusXRSpaceComponentType, bool) {}),
                Ignored);
            WaitForPose(Handle, Uuid, 10.0,
                [Handle, Done](bool bOk, const FString &Id, const FTransform &Pose, const FString &Message)
                {
                  EOculusXRAnchorResult::Type Destroyed = EOculusXRAnchorResult::Success;
                  OculusXRAnchors::FOculusXRAnchors::DestroyAnchor(Handle, Destroyed);  // only the runtime handle
                  Done(bOk, Id, Pose, Message);
                });
          }),
      Result);
  if (!bStarted)
  {
    Done(false, Uuid, FTransform::Identity, FString::Printf(
        TEXT("anchor query refused (%d): spatial anchors not available in this runtime"), static_cast<int32>(Result)));
  }
}

namespace
{
  /// simdrive.Anchor.Test: creates an anchor 80 cm in front of the view, saves it, loads it again by
  /// its UUID and compares the poses (log lines "SimDrive anchor test"). Needs a headset session
  /// (real or the Meta XR Simulator); checks that the runtime offers persistent spatial anchors.
  void RunAnchorTest()
  {
    UWorld *World = nullptr;
    for (const FWorldContext &Context : GEngine->GetWorldContexts())
    {
      if (Context.WorldType == EWorldType::Game || Context.WorldType == EWorldType::PIE)
      {
        World = Context.World();
      }
    }
    APlayerController *Player = World != nullptr ? World->GetFirstPlayerController() : nullptr;
    if (Player == nullptr || Player->PlayerCameraManager == nullptr)
    {
      UE_LOG(LogCarla, Warning, TEXT("SimDrive anchor test: no game world or player camera"));
      return;
    }
    const FVector Eye = Player->PlayerCameraManager->GetCameraLocation();
    const FRotator Look = Player->PlayerCameraManager->GetCameraRotation();
    const FTransform WorldPose(FRotator(0.0, Look.Yaw, 0.0), Eye + FRotator(0.0, Look.Yaw, 0.0).Vector() * 80.0);
    UE_LOG(LogCarla, Log, TEXT("SimDrive anchor test: available=%d, creating at %s"), SimDriveAnchor::IsAvailable(), *WorldPose.GetLocation().ToString());
    const double T0 = FPlatformTime::Seconds();
    SimDriveAnchor::CreateAndSave(*World, WorldPose,
        [T0](bool bOk, const FString &Uuid, const FTransform &Saved, const FString &Why)
        {
          UE_LOG(LogCarla, Log, TEXT("SimDrive anchor test: create+save %s in %.1f s: uuid %s, tracking pose %s %s"),
              bOk ? TEXT("OK") : TEXT("FAILED"), FPlatformTime::Seconds() - T0, *Uuid, *Saved.GetLocation().ToString(), *Why);
          if (!bOk)
          {
            return;
          }
          const double T1 = FPlatformTime::Seconds();
          SimDriveAnchor::Locate(Uuid, [Saved, T1](bool bFound, const FString &, const FTransform &Now, const FString &Why2)
          {
            const FTransform D = SimDriveAnchor::Displacement(Saved, Now);
            UE_LOG(LogCarla, Log, TEXT("SimDrive anchor test: locate %s in %.1f s: pose %s, %.2f cm / %.2f deg from the saved one %s"),
                bFound ? TEXT("OK") : TEXT("FAILED"), FPlatformTime::Seconds() - T1, *Now.GetLocation().ToString(),
                D.GetLocation().Size(), FMath::RadiansToDegrees(D.GetRotation().GetAngle()), *Why2);
          });
        });
  }

  /// Waits (up to 3 min) for the headset session, then runs the test: it can go in -ExecCmds at launch.
  void StartAnchorTest()
  {
    const double Start = FPlatformTime::Seconds();
    FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([Start](float) -> bool
    {
      if (SimDriveAnchor::IsAvailable() && FPlatformTime::Seconds() - Start > 20.0)
      {
        RunAnchorTest();
        return false;
      }
      if (FPlatformTime::Seconds() - Start > 180.0)
      {
        UE_LOG(LogCarla, Warning, TEXT("SimDrive anchor test: no headset session after 3 min"));
        return false;
      }
      return true;
    }), 1.0f);
  }

  FAutoConsoleCommand AnchorTestCommand(
      TEXT("simdrive.Anchor.Test"),
      TEXT("Creates, saves and re-locates a Meta spatial anchor in front of the view, once a headset session ")
      TEXT("is running (results in the log)."),
      FConsoleCommandDelegate::CreateStatic(&StartAnchorTest));
} // namespace

#else // WITH_SIMDRIVE_ANCHORS

bool SimDriveAnchor::IsAvailable()
{
  return false;
}

void SimDriveAnchor::CreateAndSave(UWorld &, const FTransform &, FDone Done)
{
  Done(false, FString(), FTransform::Identity, TEXT("built without the Meta XR plugin"));
}

void SimDriveAnchor::Locate(const FString &Uuid, FDone Done)
{
  Done(false, Uuid, FTransform::Identity, TEXT("built without the Meta XR plugin"));
}

#endif // WITH_SIMDRIVE_ANCHORS
