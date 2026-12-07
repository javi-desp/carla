// SimDrive (Robix Technologies): simulation menu in the headset (F2).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveSimMenu.h"
#include "Carla/SimDrive/SimDriveCalibMenu.h"
#include "Carla/SimDrive/SimDriveCalibrator.h"
#include "Carla/SimDrive/SimDriveDriverView.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "Camera/CameraComponent.h"
#include "Components/WidgetComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HttpModule.h"
#include "InputCoreTypes.h"
#include "Interfaces/IHttpRequest.h"
#include "Interfaces/IHttpResponse.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include <util/ue-header-guard-end.h>

namespace
{
  TAutoConsoleVariable<FString> CVarPanelUrl(
      TEXT("simdrive.Panel.Url"), TEXT("http://127.0.0.1:8080"),
      TEXT("Instructor panel (control_panel.py) the simulation menu (F2) talks to."));

  // what /api/weather and /api/event accept, and how the menu shows them
  const TCHAR *Presets[][2] = {{TEXT("despejado"), TEXT("Despejado")}, {TEXT("nublado"), TEXT("Nublado")},
      {TEXT("lluvia"), TEXT("Lluvia")}, {TEXT("tormenta"), TEXT("Tormenta")}, {TEXT("niebla"), TEXT("Niebla")}};
  const TCHAR *Events[][2] = {{TEXT("peaton"), TEXT("Peatón que cruza")}, {TEXT("frenazo"), TEXT("Frenazo delante")},
      {TEXT("obras"), TEXT("Obras")}, {TEXT("moto"), TEXT("Moto")}, {TEXT("semaforo"), TEXT("Semáforo")}};

  enum ERow : int32 { Respawn, CarsRow, WalkersRow, Weather, HourRow, EventRow, Pause, Close, NumRows };
} // namespace

ASimDriveSimMenu::ASimDriveSimMenu(const FObjectInitializer &ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = false;
  PlaceKeys = {TEXT("calzada"), TEXT("aleatorio")};
  PlaceNames = {TEXT("En la calzada"), TEXT("Sitio aleatorio")};
}

void ASimDriveSimMenu::Begin()
{
  Status = TEXT("Preguntando al panel del instructor…");
  FetchState();
  UE_LOG(LogCarla, Log, TEXT("SimDrive: simulation menu open (panel %s)"), *CVarPanelUrl.GetValueOnGameThread());
}

void ASimDriveSimMenu::FetchState()
{
  TSharedRef<IHttpRequest, ESPMode::ThreadSafe> Request = FHttpModule::Get().CreateRequest();
  Request->SetURL(CVarPanelUrl.GetValueOnGameThread() + TEXT("/api/state"));
  Request->SetVerb(TEXT("GET"));
  TWeakObjectPtr<ASimDriveSimMenu> Self = this;
  Request->OnProcessRequestComplete().BindLambda([Self](FHttpRequestPtr, FHttpResponsePtr Response, bool bOk)
  {
    ASimDriveSimMenu *M = Self.Get();
    if (M == nullptr)
    {
      return;
    }
    TSharedPtr<FJsonObject> Root;
    if (!bOk || !Response.IsValid() || Response->GetResponseCode() != 200
        || !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Response->GetContentAsString()), Root) || !Root.IsValid())
    {
      M->Status = TEXT("Panel del instructor no disponible: arranca py -3.12 scripts\\control_panel.py");
      return;
    }
    // the panel's current targets and its list of respawn spots for this map
    double Number = 0.0;
    if (Root->TryGetNumberField(TEXT("panel_cars"), Number)) { M->Cars = int32(Number); }
    if (Root->TryGetNumberField(TEXT("panel_walkers"), Number)) { M->Walkers = int32(Number); }
    bool bFlag = false;
    if (Root->TryGetBoolField(TEXT("paused"), bFlag)) { M->bPaused = bFlag; }
    const TArray<TSharedPtr<FJsonValue>> *Places = nullptr;
    if (Root->TryGetArrayField(TEXT("places"), Places))
    {
      for (const TSharedPtr<FJsonValue> &P : *Places)
      {
        const FString Name = P->AsString();
        if (!Name.IsEmpty() && !M->PlaceKeys.Contains(TEXT("lugar:") + Name))
        {
          M->PlaceKeys.Add(TEXT("lugar:") + Name);
          M->PlaceNames.Add(Name);
        }
      }
    }
    M->Status = TEXT("Conectado al panel del instructor");
  });
  Request->ProcessRequest();
}

void ASimDriveSimMenu::Post(const FString &Path, const FString &Json, const FString &Done)
{
  TSharedRef<IHttpRequest, ESPMode::ThreadSafe> Request = FHttpModule::Get().CreateRequest();
  Request->SetURL(CVarPanelUrl.GetValueOnGameThread() + Path);
  Request->SetVerb(TEXT("POST"));
  Request->SetHeader(TEXT("Content-Type"), TEXT("application/json"));
  Request->SetContentAsString(Json);
  Status = Done + TEXT("…");
  TWeakObjectPtr<ASimDriveSimMenu> Self = this;
  Request->OnProcessRequestComplete().BindLambda([Self, Done, Path](FHttpRequestPtr, FHttpResponsePtr Response, bool bOk)
  {
    ASimDriveSimMenu *M = Self.Get();
    if (M == nullptr)
    {
      return;
    }
    if (!bOk || !Response.IsValid())
    {
      M->Status = TEXT("Panel del instructor no disponible");
      return;
    }
    if (Response->GetResponseCode() != 200)
    {
      TSharedPtr<FJsonObject> Root;
      FString Error;
      if (FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Response->GetContentAsString()), Root) && Root.IsValid())
      {
        Root->TryGetStringField(TEXT("error"), Error);
      }
      M->Status = TEXT("Error: ") + (Error.IsEmpty() ? FString::FromInt(Response->GetResponseCode()) : Error);
      UE_LOG(LogCarla, Warning, TEXT("SimDrive menu: %s -> %s"), *Path, *M->Status);
      return;
    }
    M->Status = Done;
  });
  Request->ProcessRequest();
}

bool ASimDriveSimMenu::OnMenu(int32 Row)
{
  switch (Row)
  {
    case Respawn:
      Post(TEXT("/api/respawn"), FString::Printf(TEXT("{\"where\": \"%s\"}"), *PlaceKeys[Place].ReplaceCharWithEscapedChar()),
          TEXT("Coche en: ") + PlaceNames[Place]);
      break;
    case CarsRow:
      Post(TEXT("/api/cars"), FString::Printf(TEXT("{\"n\": %d}"), Cars), FString::Printf(TEXT("%d coches"), Cars));
      break;
    case WalkersRow:
      Post(TEXT("/api/walkers"), FString::Printf(TEXT("{\"n\": %d}"), Walkers), FString::Printf(TEXT("%d peatones"), Walkers));
      break;
    case Weather:
      Post(TEXT("/api/weather"), FString::Printf(TEXT("{\"preset\": \"%s\"}"), Presets[Preset][0]), FString(TEXT("Tiempo: ")) + Presets[Preset][1]);
      break;
    case HourRow:
      Post(TEXT("/api/weather"), FString::Printf(TEXT("{\"hour\": %d}"), Hour), FString::Printf(TEXT("Hora: %02d:00"), Hour));
      break;
    case EventRow:
      Post(TEXT("/api/event"), FString::Printf(TEXT("{\"kind\": \"%s\"}"), Events[Event][0]), FString(TEXT("Evento: ")) + Events[Event][1]);
      break;
    case Pause:
      bPaused = !bPaused;
      Post(TEXT("/api/pause"), FString::Printf(TEXT("{\"on\": %s}"), bPaused ? TEXT("true") : TEXT("false")),
          bPaused ? TEXT("En pausa") : TEXT("En marcha"));
      break;
    default:
      return false;  // "Cerrar"
  }
  return true;
}

void ASimDriveSimMenu::OnSide(int32 Row, int32 Delta)
{
  auto Cycle = [Delta](int32 Value, int32 Count) { return ((Value + Delta) % Count + Count) % Count; };
  switch (Row)
  {
    case Respawn: Place = Cycle(Place, PlaceKeys.Num()); break;
    case CarsRow: Cars = FMath::Clamp(Cars + 5 * Delta, 0, 150); break;
    case WalkersRow: Walkers = FMath::Clamp(Walkers + 10 * Delta, 0, 300); break;
    case Weather: Preset = Cycle(Preset, UE_ARRAY_COUNT(Presets)); break;
    case HourRow: Hour = Cycle(Hour, 24); break;
    case EventRow: Event = Cycle(Event, UE_ARRAY_COUNT(Events)); break;
    default: break;
  }
}

TArray<USimDriveCalibMenu::FRow> ASimDriveSimMenu::Rows() const
{
  TArray<USimDriveCalibMenu::FRow> Out;
  auto Add = [&Out](const FString &Label, const FString &Value, const FLinearColor &Colour = FLinearColor::White)
  {
    USimDriveCalibMenu::FRow Row;
    Row.Label = Label;
    Row.Value = Value;
    Row.Colour = Colour;
    Out.Add(Row);
  };
  Add(TEXT("Reaparecer"), PlaceNames[Place]);
  Add(TEXT("Coches"), FString::FromInt(Cars));
  Add(TEXT("Peatones"), FString::FromInt(Walkers));
  Add(TEXT("Tiempo"), Presets[Preset][1]);
  Add(TEXT("Hora"), FString::Printf(TEXT("%02d:00"), Hour));
  Add(TEXT("Evento"), Events[Event][1]);
  Add(bPaused ? TEXT("Reanudar") : TEXT("Pausar"), FString(), FLinearColor(1.0f, 0.86f, 0.3f));
  Add(TEXT("Cerrar"), FString(), FLinearColor(1.0f, 0.5f, 0.45f));
  return Out;
}
