// SimDrive (Robix Technologies): mixed-reality cabin mask.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveCabin.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "Components/SceneCaptureComponent2D.h"
#include "HAL/IConsoleManager.h"
#include "Kismet/KismetRenderingLibrary.h"
#include "Misc/Paths.h"
#include "Dom/JsonObject.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include <util/ue-header-guard-end.h>

ASimDriveCabin::ASimDriveCabin(const FObjectInitializer &ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = false;
  Openings = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Openings"));
  RootComponent = Openings;
  // Invisible in the image: only written to custom depth/stencil, read by the mask material.
  Openings->SetRenderInMainPass(false);
  Openings->SetRenderInDepthPass(false);
  Openings->SetRenderCustomDepth(true);
  Openings->SetCustomDepthStencilValue(1);
  Openings->SetCastShadow(false);
  Openings->SetCollisionEnabled(ECollisionEnabled::NoCollision);
  Openings->bVisibleInRayTracing = false;
  Openings->bVisibleInReflectionCaptures = false;
  Openings->bVisibleInSceneCaptureOnly = false;
  SetActorEnableCollision(false);
}

int32 ASimDriveCabin::LoadFromFile(const FString &Path)
{
  Openings->ClearAllMeshSections();
  FString Text;
  if (!FFileHelper::LoadFileToString(Text, *Path))
  {
    UE_LOG(LogCarla, Warning, TEXT("SimDrive: cannot read cabin file %s"), *Path);
    return 0;
  }
  TSharedPtr<FJsonObject> Root;
  if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root.IsValid())
  {
    UE_LOG(LogCarla, Warning, TEXT("SimDrive: invalid cabin JSON %s"), *Path);
    return 0;
  }
  const TSharedPtr<FJsonObject> *Windows = nullptr;
  if (!Root->TryGetObjectField(TEXT("windows"), Windows))
  {
    UE_LOG(LogCarla, Warning, TEXT("SimDrive: cabin JSON %s has no \"windows\""), *Path);
    return 0;
  }
  int32 Section = 0;
  for (const auto &Window : (*Windows)->Values)
  {
    const TArray<TSharedPtr<FJsonValue>> *Points = nullptr;
    if (!Window.Value->TryGetArray(Points) || Points->Num() < 3)
    {
      continue;
    }
    TArray<FVector> Vertices;
    for (const TSharedPtr<FJsonValue> &Point : *Points)
    {
      const TArray<TSharedPtr<FJsonValue>> &P = Point->AsArray();
      if (P.Num() == 3)
      {
        // metres in CARLA's vehicle frame -> centimetres in the actor's local frame (same axes)
        Vertices.Add(FVector(P[0]->AsNumber(), P[1]->AsNumber(), P[2]->AsNumber()) * 100.0);
      }
    }
    // Convex polygon (hull order): triangle fan, both windings so it shows from any side.
    TArray<int32> Triangles;
    for (int32 I = 1; I + 1 < Vertices.Num(); ++I)
    {
      Triangles.Append({0, I, I + 1, 0, I + 1, I});
    }
    Openings->CreateMeshSection(Section++, Vertices, Triangles, {}, {}, {}, {}, false);
    UE_LOG(LogCarla, Log, TEXT("SimDrive: cabin opening '%s' with %d vertices"), *Window.Key, Vertices.Num());
  }
  const TSharedPtr<FJsonObject> *MirrorsJson = nullptr;
  if (Section > 0 && Root->TryGetObjectField(TEXT("mirrors"), MirrorsJson))
  {
    for (const auto &Mirror : (*MirrorsJson)->Values)
    {
      const TArray<TSharedPtr<FJsonValue>> *Points = nullptr;
      if (!Mirror.Value->TryGetArray(Points) || Points->Num() != 4)
      {
        continue;
      }
      TArray<FVector> Corners;
      for (const TSharedPtr<FJsonValue> &Point : *Points)
      {
        const TArray<TSharedPtr<FJsonValue>> &P = Point->AsArray();
        Corners.Add(FVector(P[0]->AsNumber(), P[1]->AsNumber(), P[2]->AsNumber()) * 100.0);
      }
      AddMirror(FString(Mirror.Key), Corners);
    }
  }
  return Section;
}

namespace
{
  TAutoConsoleVariable<int32> CVarMirrorMode(
      TEXT("simdrive.Mirror.Mode"), 0,
      TEXT("0: off-axis projection through the mirror corners (correct reflection). ")
      TEXT("1: plain 40 degree perspective along the mirror normal (diagnostics)."),
      ECVF_Default);

  TAutoConsoleVariable<int32> CVarMirrorSource(
      TEXT("simdrive.Mirror.Source"), 0,
      TEXT("Mirror capture source: 0 final colour (LDR), 1 final tone curve HDR, 2 scene colour HDR, 3 base colour."),
      ECVF_Default);

  TAutoConsoleVariable<float> CVarMirrorExposureBias(
      TEXT("simdrive.Mirror.ExposureBias"), -99.0f,
      TEXT("-99: inherit exposure. Otherwise force manual exposure with this bias (EV) in the mirrors."),
      ECVF_Default);

  TAutoConsoleVariable<int32> CVarMirrorDump(
      TEXT("simdrive.Mirror.Dump"), 0,
      TEXT("N>0: save each mirror texture as PNG in Saved/SimDriveMirrors every N frames (diagnostics)."),
      ECVF_Default);

  TAutoConsoleVariable<float> CVarMirrorNearOffset(
      TEXT("simdrive.Mirror.NearOffset"), 10.0f,
      TEXT("cm beyond the mirror glass (towards the driver) where the reflection starts: skips the CARLA ")
      TEXT("car's own mirror mesh around the glass. Nothing real sits that close to a mirror."),
      ECVF_Default);

  const TCHAR *MirrorMaterialPath = TEXT("/Game/SimDrive/M_SimDrive_Mirror.M_SimDrive_Mirror");
  constexpr int32 MirrorTextureWidth = 640;

  /// Capture rotation for a mirror: looking along the mirror normal (from the reflected eye,
  /// through the glass, towards the driver's side), with world up as up.
  FRotator MirrorCaptureRotation(const FVector &Normal)
  {
    return FRotationMatrix::MakeFromXZ(Normal, FVector::UpVector).Rotator();
  }
}

void ASimDriveCabin::AddMirror(const FString &Name, const TArray<FVector> &CornersCm)
{
  FSimDriveMirror Mirror;
  Mirror.Name = Name;
  Mirror.Corners = CornersCm;
  const float Width = FVector::Dist(CornersCm[0], CornersCm[1]);
  const float Height = FVector::Dist(CornersCm[0], CornersCm[3]);
  const int32 TextureHeight = FMath::Clamp(FMath::RoundToInt(MirrorTextureWidth * Height / FMath::Max(Width, 1.0f)), 64, 1024);

  Mirror.Target = NewObject<UTextureRenderTarget2D>(this);
  // the capture writes the final (gamma-encoded) image; the mirror material samples it as sRGB colour
  Mirror.Target->RenderTargetFormat = ETextureRenderTargetFormat::RTF_RGBA8_SRGB;
  Mirror.Target->ClearColor = FLinearColor::Red;  // red mirror = the capture never wrote
  Mirror.Target->InitAutoFormat(MirrorTextureWidth, TextureHeight);
  Mirror.Target->UpdateResourceImmediate(true);

  Mirror.Capture = NewObject<USceneCaptureComponent2D>(this, *(TEXT("MirrorCapture_") + Name));
  Mirror.Capture->SetupAttachment(RootComponent);
  Mirror.Capture->SetUsingAbsoluteLocation(true);
  Mirror.Capture->SetUsingAbsoluteRotation(true);
  Mirror.Capture->TextureTarget = Mirror.Target;
  Mirror.Capture->CaptureSource = ESceneCaptureSource::SCS_FinalColorLDR;
  // captured explicitly from UpdateMirrors, right after re-aiming (the component does not tick here)
  Mirror.Capture->bCaptureEveryFrame = false;
  Mirror.Capture->bCaptureOnMovement = false;
  Mirror.Capture->bAlwaysPersistRenderingState = true;  // exposure / Lumen history, as CARLA's cameras
  Mirror.Capture->bUseCustomProjectionMatrix = true;
  // Mirrors are small on screen: skip the most expensive lighting features in their capture.
  Mirror.Capture->ShowFlags.SetMotionBlur(false);
  Mirror.Capture->ShowFlags.SetDepthOfField(false);
  Mirror.Capture->ShowFlags.SetLensFlares(false);
  Mirror.Capture->RegisterComponent();

  Mirror.Quad = NewObject<UProceduralMeshComponent>(this, *(TEXT("MirrorQuad_") + Name));
  Mirror.Quad->SetupAttachment(RootComponent);
  Mirror.Quad->SetCollisionEnabled(ECollisionEnabled::NoCollision);
  Mirror.Quad->SetCastShadow(false);
  // part of the simulation seen by the driver: keep it out of the passthrough mask
  Mirror.Quad->SetRenderCustomDepth(true);
  Mirror.Quad->SetCustomDepthStencilValue(1);
  Mirror.Quad->RegisterComponent();
  // UVs follow the capture frame: corners 0..3 = top-left, top-right, bottom-right, bottom-left seen
  // by the driver. The capture looks at the glass from behind, so its left/right are swapped.
  const TArray<FVector2D> UVs = {{1.0, 0.0}, {0.0, 0.0}, {0.0, 1.0}, {1.0, 1.0}};
  const TArray<int32> Triangles = {0, 1, 2, 0, 2, 3, 0, 2, 1, 0, 3, 2};
  Mirror.Quad->CreateMeshSection(0, CornersCm, Triangles, {}, UVs, {}, {}, false);
  if (UMaterialInterface *Base = LoadObject<UMaterialInterface>(nullptr, MirrorMaterialPath))
  {
    Mirror.Material = UMaterialInstanceDynamic::Create(Base, this);
    Mirror.Material->SetTextureParameterValue(TEXT("MirrorTexture"), Mirror.Target);
    Mirror.Quad->SetMaterial(0, Mirror.Material);
  }
  else
  {
    UE_LOG(LogCarla, Warning, TEXT("SimDrive: mirror material %s not found"), MirrorMaterialPath);
  }
  // no mirror sees its own glass or the other mirrors' quads
  Mirrors.Add(Mirror);
  for (FSimDriveMirror &Other : Mirrors)
  {
    for (const FSimDriveMirror &M : Mirrors)
    {
      Other.Capture->HiddenComponents.AddUnique(M.Quad);
    }
  }
  UE_LOG(LogCarla, Log, TEXT("SimDrive: mirror '%s' %.0f x %.0f cm, texture %dx%d"),
      *Name, Width, Height, MirrorTextureWidth, TextureHeight);
}

void ASimDriveCabin::UpdateMirrors(const FVector &EyeWorld)
{
  const FTransform &ToWorld = GetActorTransform();
  for (FSimDriveMirror &Mirror : Mirrors)
  {
    FVector W[4];
    for (int32 I = 0; I < 4; ++I)
    {
      W[I] = ToWorld.TransformPosition(Mirror.Corners[I]);
    }
    const FVector Centre = (W[0] + W[1] + W[2] + W[3]) / 4.0;
    FVector Normal = FVector::CrossProduct(W[1] - W[0], W[3] - W[0]).GetSafeNormal();
    if (FVector::DotProduct(EyeWorld - Centre, Normal) < 0.0)
    {
      Normal = -Normal;  // facing the driver
    }
    const float EyeDistance = FVector::DotProduct(EyeWorld - Centre, Normal);
    if (EyeDistance <= 1.0f)
    {
      continue;  // eye behind the glass: nothing sensible to show
    }
    const FVector ReflectedEye = EyeWorld - 2.0f * EyeDistance * Normal;
    const FRotator Rotation = MirrorCaptureRotation(Normal);
    Mirror.Capture->SetWorldLocationAndRotation(ReflectedEye, Rotation);

    // Off-axis frustum through the corners. View space: x right, y up, z forward (= Normal).
    // near plane just beyond the glass (distance from the reflected eye to the mirror plane + offset)
    const float Near = EyeDistance + FMath::Clamp(CVarMirrorNearOffset.GetValueOnGameThread(), 0.0f, EyeDistance * 0.5f);
    float L = TNumericLimits<float>::Max(), R = -L, B = L, T = -L;
    for (const FVector &Corner : W)
    {
      const FVector Local = Rotation.UnrotateVector(Corner - ReflectedEye);  // x fwd, y right, z up
      const float Scale = Near / FMath::Max(Local.X, 0.01);
      L = FMath::Min(L, Local.Y * Scale);
      R = FMath::Max(R, Local.Y * Scale);
      B = FMath::Min(B, Local.Z * Scale);
      T = FMath::Max(T, Local.Z * Scale);
    }
    FMatrix P(
        FPlane(2.0f * Near / (R - L), 0.0f, 0.0f, 0.0f),
        FPlane(0.0f, 2.0f * Near / (T - B), 0.0f, 0.0f),
        FPlane(-(R + L) / (R - L), -(T + B) / (T - B), 0.0f, 1.0f),
        FPlane(0.0f, 0.0f, Near, 0.0f));  // reversed Z, infinite far, near plane on the glass
    const bool bOffAxis = CVarMirrorMode.GetValueOnGameThread() == 0;
    Mirror.Capture->bUseCustomProjectionMatrix = bOffAxis;
    Mirror.Capture->FOVAngle = 40.0f;
    Mirror.Capture->CustomProjectionMatrix = P;
    static int32 Logged = 0;
    if (Logged < 3)
    {
      ++Logged;
      UE_LOG(LogCarla, Log, TEXT("SimDrive: mirror '%s' eye %s reflected %s near %.1f l %.1f r %.1f b %.1f t %.1f"),
          *Mirror.Name, *EyeWorld.ToString(), *ReflectedEye.ToString(), Near, L, R, B, T);
    }
    static const ESceneCaptureSource Sources[] = {ESceneCaptureSource::SCS_FinalColorLDR,
        ESceneCaptureSource::SCS_FinalToneCurveHDR, ESceneCaptureSource::SCS_SceneColorHDR,
        ESceneCaptureSource::SCS_BaseColor};
    Mirror.Capture->CaptureSource = Sources[FMath::Clamp(CVarMirrorSource.GetValueOnGameThread(), 0, 3)];
    const float Bias = CVarMirrorExposureBias.GetValueOnGameThread();
    FPostProcessSettings &PP = Mirror.Capture->PostProcessSettings;
    PP.bOverride_AutoExposureMethod = Bias > -98.0f;
    PP.AutoExposureMethod = EAutoExposureMethod::AEM_Manual;
    PP.bOverride_AutoExposureBias = Bias > -98.0f;
    PP.AutoExposureBias = Bias;
    Mirror.Capture->CaptureSceneDeferred();
    const int32 DumpEvery = CVarMirrorDump.GetValueOnGameThread();
    if (DumpEvery > 0 && GFrameCounter % DumpEvery == 0)
    {
      UKismetRenderingLibrary::ExportRenderTarget(this, Mirror.Target,
          FPaths::ProjectSavedDir() / TEXT("SimDriveMirrors"), Mirror.Name + TEXT(".png"));
    }
  }
}
