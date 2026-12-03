// SimDrive (Robix Technologies): mixed-reality cabin mask.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveCabin.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "Dom/JsonObject.h"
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
  return Section;
}
