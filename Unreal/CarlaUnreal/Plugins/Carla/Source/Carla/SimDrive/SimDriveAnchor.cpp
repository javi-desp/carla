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
  const FTransform Full = Saved.Inverse() * Now;
  // Tracking spaces are always gravity-aligned: only a turn about the vertical is real, any pitch or
  // roll is noise in the anchor's orientation (and tilts the windows around a far anchor). Keep the yaw
  // and choose the translation so the anchor's own position still maps exactly onto where it is now.
  const FQuat Yaw(FVector::UpVector, FMath::DegreesToRadians(Full.Rotator().Yaw));
  return FTransform(Yaw, Now.GetLocation() - Yaw.RotateVector(Saved.GetLocation()));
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

namespace
{
  /// Tracking space -> world, as the XR system sees it now.
  FTransform TrackingToWorld()
  {
    return GEngine != nullptr && GEngine->XRSystem.IsValid() ? GEngine->XRSystem->GetTrackingToWorldTransform()
                                                             : FTransform::Identity;
  }

  /// One attempt: creates the anchor from InWorld, reads its pose back and either saves it (close enough
  /// to the target, or out of retries) or destroys it and tries again with the error compensated.
  void CreateAttempt(TWeakObjectPtr<UWorld> WeakWorld, const FTransform &Target, const FTransform &InWorld,
                     int32 RetriesLeft, SimDriveAnchor::FDone Done)
  {
    UWorld *World = WeakWorld.Get();
    if (World == nullptr)
    {
      Done(false, FString(), FTransform::Identity, TEXT("the world is gone"));
      return;
    }
    // a throwaway holder: the anchor component moves its owner every frame, so never the view or the cabin
    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    AActor *Holder = World->SpawnActor<AActor>(AActor::StaticClass(), InWorld, Params);
    if (Holder == nullptr)
    {
      Done(false, FString(), FTransform::Identity, TEXT("could not spawn the anchor holder"));
      return;
    }
    USceneComponent *Root = NewObject<USceneComponent>(Holder, TEXT("AnchorRoot"));
    Holder->SetRootComponent(Root);
    Root->RegisterComponent();
    Holder->SetActorTransform(InWorld);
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
    const bool bStarted = OculusXRAnchors::FOculusXRAnchors::CreateSpatialAnchor(InWorld, Holder,
        FOculusXRSpatialAnchorCreateDelegate::CreateLambda(
            [WeakWorld, WeakHolder, Target, InWorld, RetriesLeft, Done, Fail](
                EOculusXRAnchorResult::Type Created, UOculusXRAnchorComponent *Anchor)
            {
              if (!Succeeded(Created) || Anchor == nullptr)
              {
                Fail(FString::Printf(TEXT("create failed (%d)"), static_cast<int32>(Created)));
                return;
              }
              TWeakObjectPtr<UOculusXRAnchorComponent> WeakAnchor = Anchor;
              WaitForPose(Anchor->GetHandle().GetValue(), FString(), 5.0,
                  [WeakWorld, WeakHolder, WeakAnchor, Target, InWorld, RetriesLeft, Done, Fail](
                      bool bLocated, const FString &, const FTransform &Landed, const FString &Why)
                  {
                    if (!bLocated || !WeakAnchor.IsValid())
                    {
                      Fail(bLocated ? FString(TEXT("the anchor component is gone")) : Why);
                      return;
                    }
                    const double OffCm = FVector::Dist(Landed.GetLocation(), Target.GetLocation());
                    const double OffDeg = FMath::RadiansToDegrees(
                        Landed.GetRotation().AngularDistance(Target.GetRotation()));
                    UE_LOG(LogCarla, Log, TEXT("SimDrive anchor: landed %.1f cm / %.1f deg from the target (%d retries left)"),
                        OffCm, OffDeg, RetriesLeft);
                    if ((OffCm > 10.0 || OffDeg > 2.0) && RetriesLeft > 0)
                    {
                      // the runtime maps In -> Landed = In * A (A constant over these frames): A = In^-1 * Landed,
                      // so In' = Target * A^-1 lands on the target
                      const FTransform Corrected = Target * Landed.Inverse() * InWorld;
                      if (WeakHolder.IsValid())
                      {
                        WeakHolder->Destroy();  // not saved yet: the anchor dies with its handle
                      }
                      CreateAttempt(WeakWorld, Target, Corrected, RetriesLeft - 1, Done);
                      return;
                    }
                    EOculusXRAnchorResult::Type SaveStart = EOculusXRAnchorResult::Success;
                    const bool bSaving = OculusXRAnchors::FOculusXRAnchors::SaveAnchor(WeakAnchor.Get(),
                        EOculusXRSpaceStorageLocation::Local,
                        FOculusXRAnchorSaveDelegate::CreateLambda(
                            [WeakHolder, Done, Fail](EOculusXRAnchorResult::Type SavedResult, UOculusXRAnchorComponent *Saved)
                            {
                              if (!Succeeded(SavedResult) || Saved == nullptr)
                              {
                                Fail(FString::Printf(TEXT("save failed (%d)"), static_cast<int32>(SavedResult)));
                                return;
                              }
                              // read the pose back once more: that is the anchor the realignment will use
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
                  });
            }),
        Result);
    if (!bStarted)
    {
      Fail(FString::Printf(TEXT("spatial anchors not available in this runtime (%d)"), static_cast<int32>(Result)));
    }
  }
} // namespace

void SimDriveAnchor::CreateAndSave(UWorld &World, const FTransform &TargetTracking, FDone Done)
{
  if (!IsAvailable())
  {
    Done(false, FString(), FTransform::Identity, TEXT("no headset"));
    return;
  }
  CreateAttempt(&World, TargetTracking, TargetTracking * TrackingToWorld(), 2, Done);
}

void SimDriveAnchor::LocateAndKeep(const FString &Uuid, FLocated Done)
{
  if (!IsAvailable())
  {
    Done(false, 0, FTransform::Identity, TEXT("no headset"));
    return;
  }
  if (Uuid.Len() != 32)
  {
    Done(false, 0, FTransform::Identity, TEXT("invalid anchor UUID in the calibration file"));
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
              Done(false, 0, FTransform::Identity, FString::Printf(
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
                [Handle, Done](bool bOk, const FString &, const FTransform &Pose, const FString &Message)
                {
                  if (!bOk)
                  {
                    SimDriveAnchor::Release(Handle);
                    Done(false, 0, Pose, Message);
                    return;
                  }
                  Done(true, Handle, Pose, Message);
                });
          }),
      Result);
  if (!bStarted)
  {
    Done(false, 0, FTransform::Identity, FString::Printf(
        TEXT("anchor query refused (%d): spatial anchors not available in this runtime"), static_cast<int32>(Result)));
  }
}

void SimDriveAnchor::Locate(const FString &Uuid, FDone Done)
{
  LocateAndKeep(Uuid, [Uuid, Done](bool bOk, uint64 Handle, const FTransform &Pose, const FString &Message)
  {
    if (Handle != 0)
    {
      Release(Handle);  // only the runtime handle
    }
    Done(bOk, Uuid, Pose, Message);
  });
}

bool SimDriveAnchor::PoseNow(uint64 Handle, FTransform &OutTracking)
{
  if (Handle == 0 || !IsAvailable())
  {
    return false;
  }
  FOculusXRAnchorLocationFlags Flags(0);
  return UOculusXRAnchorBPFunctionLibrary::TryGetAnchorTransformByHandle(
             FOculusXRUInt64(Handle), OutTracking, Flags, EOculusXRAnchorSpace::Tracking) && Flags.IsValid();
}

void SimDriveAnchor::Release(uint64 Handle)
{
  if (Handle != 0 && IsAvailable())
  {
    EOculusXRAnchorResult::Type Destroyed = EOculusXRAnchorResult::Success;
    OculusXRAnchors::FOculusXRAnchors::DestroyAnchor(Handle, Destroyed);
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
    const FTransform Target = WorldPose * GEngine->XRSystem->GetTrackingToWorldTransform().Inverse();
    UE_LOG(LogCarla, Log, TEXT("SimDrive anchor test: available=%d, creating at %s (tracking %s)"), SimDriveAnchor::IsAvailable(),
        *WorldPose.GetLocation().ToString(), *Target.GetLocation().ToString());
    const double T0 = FPlatformTime::Seconds();
    SimDriveAnchor::CreateAndSave(*World, Target,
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

void SimDriveAnchor::LocateAndKeep(const FString &, FLocated Done)
{
  Done(false, 0, FTransform::Identity, TEXT("built without the Meta XR plugin"));
}

bool SimDriveAnchor::PoseNow(uint64, FTransform &)
{
  return false;
}

void SimDriveAnchor::Release(uint64)
{
}

#endif // WITH_SIMDRIVE_ANCHORS
