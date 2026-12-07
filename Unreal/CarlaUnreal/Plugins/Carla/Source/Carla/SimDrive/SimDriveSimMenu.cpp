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
  PrimaryActorTick.bCanEverTick = true;
  RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("TrackingOrigin"));
  LeftAim = CreateDefaultSubobject<USceneComponent>(TEXT("LeftAim"));
  LeftAim->SetupAttachment(RootComponent);
  Menu = CreateDefaultSubobject<UWidgetComponent>(TEXT("Menu"));
  Menu->SetupAttachment(RootComponent);
  Menu->SetWidgetSpace(EWidgetSpace::World);
  Menu->SetDrawSize(FVector2D(640.0, 560.0));
  Menu->SetRelativeScale3D(FVector(0.03));
  Menu->SetBlendMode(EWidgetBlendMode::Opaque);
  Menu->SetWidgetClass(USimDriveCalibMenu::StaticClass());
  Menu->SetTwoSided(false);
  Menu->SetTickWhenOffscreen(true);
  Menu->SetRenderCustomDepth(true);  // visible through the mixed-reality mask (stencil 1)
  Menu->SetCustomDepthStencilValue(1);
  Menu->SetCastShadow(false);
  Menu->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
  PlaceKeys = {TEXT("calzada"), TEXT("aleatorio")};
  PlaceNames = {TEXT("En la calzada"), TEXT("Sitio aleatorio")};
}

void ASimDriveSimMenu::Begin(ASimDriveDriverView &InView)
{
  View = &InView;
  AttachToActor(&InView, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
  const bool bHmd = GEngine != nullptr && GEngine->IsStereoscopic3D();
  if (!bHmd)
  {
    // on a monitor: flat on the screen, the 3D one hidden
    Menu->SetVisibility(false);
    if (APlayerController *Player = GetWorld()->GetFirstPlayerController())
    {
      if (USimDriveCalibMenu *Flat = CreateWidget<USimDriveCalibMenu>(Player, USimDriveCalibMenu::StaticClass()))
      {
        Flat->AddToViewport(11);
        Flat->SetPositionInViewport(FVector2D(20.0, 60.0));
        Flat->SetDesiredSizeInViewport(FVector2D(640.0, 560.0));
        ScreenMenu = Flat;
      }
    }
  }
  Status = TEXT("Preguntando al panel del instructor…");
  FetchState();
  UE_LOG(LogCarla, Log, TEXT("SimDrive: simulation menu open (panel %s)"), *CVarPanelUrl.GetValueOnGameThread());
}

void ASimDriveSimMenu::EndPlay(const EEndPlayReason::Type Reason)
{
  if (ScreenMenu != nullptr)
  {
    ScreenMenu->RemoveFromParent();
    ScreenMenu = nullptr;
  }
  Super::EndPlay(Reason);
}

bool ASimDriveSimMenu::Pressed(const TArray<FName> &Keys) const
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

void ASimDriveSimMenu::OnMenu(int32 Row)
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
      bClose = true;
      break;
  }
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

void ASimDriveSimMenu::Refresh()
{
  TArray<USimDriveCalibMenu::FRow> Rows;
  auto Add = [&Rows](const FString &Label, const FString &Value, const FLinearColor &Colour = FLinearColor::White)
  {
    USimDriveCalibMenu::FRow Row;
    Row.Label = Label;
    Row.Value = Value;
    Row.Colour = Colour;
    Rows.Add(Row);
  };
  Add(TEXT("Reaparecer"), PlaceNames[Place]);
  Add(TEXT("Coches"), FString::FromInt(Cars));
  Add(TEXT("Peatones"), FString::FromInt(Walkers));
  Add(TEXT("Tiempo"), Presets[Preset][1]);
  Add(TEXT("Hora"), FString::Printf(TEXT("%02d:00"), Hour));
  Add(TEXT("Evento"), Events[Event][1]);
  Add(bPaused ? TEXT("Reanudar") : TEXT("Pausar"), FString(), FLinearColor(1.0f, 0.86f, 0.3f));
  Add(TEXT("Cerrar (F2)"), FString(), FLinearColor(1.0f, 0.5f, 0.45f));
  for (USimDriveCalibMenu *W : {Cast<USimDriveCalibMenu>(Menu->GetUserWidgetObject()), ScreenMenu.Get()})
  {
    if (W == nullptr)
    {
      continue;
    }
    if (!W->OnActivate)
    {
      TWeakObjectPtr<ASimDriveSimMenu> Self = this;
      W->OnActivate = [Self](int32 Row, int32) { if (Self.IsValid()) { Self->OnMenu(Row); } };
    }
    W->SetPage(TEXT("SIMDRIVE · Simulación"), Rows, Status,
        TEXT("Joystick izq. ↑↓ elegir · ←→ cambiar el valor\nGatillo izq., X o A: aplicar"));
  }
}

void ASimDriveSimMenu::PlaceMenu()
{
  // above the left controller, turned to the eyes; without it, 60 cm in front of the head
  const ASimDriveDriverView *V = View.Get();
  if (V == nullptr)
  {
    return;
  }
  const FTransform Head = V->Camera->GetRelativeTransform();
  FVector Where;
  if (bLeftTracked)
  {
    Where = LeftAim->GetRelativeLocation() + FVector(0.0, 0.0, 14.0);
  }
  else
  {
    const FVector Gaze = Head.GetRotation().Vector();
    const FVector Look = FVector(Gaze.X, Gaze.Y, 0.0).GetSafeNormal();
    Where = Head.GetLocation() + (Look.IsNearlyZero() ? FVector::ForwardVector : Look) * 60.0 + FVector(0.0, 0.0, -10.0);
  }
  const FVector ToHead = Head.GetLocation() - Where;
  Menu->SetRelativeLocation(Where);
  Menu->SetRelativeRotation(ToHead.IsNearlyZero() ? FRotator::ZeroRotator : ToHead.Rotation());
}

void ASimDriveSimMenu::Tick(float DeltaSeconds)
{
  Super::Tick(DeltaSeconds);
  FTransform LeftPose;
  bLeftTracked = ASimDriveCalibrator::ControllerPose(this, false, LeftPose);
  if (bLeftTracked)
  {
    LeftAim->SetRelativeTransform(LeftPose);
  }
  const APlayerController *Player = GetWorld() != nullptr ? GetWorld()->GetFirstPlayerController() : nullptr;
  USimDriveCalibMenu *Widget = ScreenMenu != nullptr ? ScreenMenu.Get() : Cast<USimDriveCalibMenu>(Menu->GetUserWidgetObject());
  if (Player != nullptr && Widget != nullptr)
  {
    int32 StepX = 0, StepY = 0;
    ASimDriveCalibrator::StickSteps(FVector2D(Player->GetInputAnalogKeyState(EKeys::OculusTouch_Left_Thumbstick_X),
        Player->GetInputAnalogKeyState(EKeys::OculusTouch_Left_Thumbstick_Y)), bCentred, StepX, StepY);
    if (Pressed({TEXT("Up")})) { StepY = -1; }
    if (Pressed({TEXT("Down")})) { StepY = 1; }
    if (Pressed({TEXT("Left")})) { StepX = -1; }
    if (Pressed({TEXT("Right")})) { StepX = 1; }
    if (StepY != 0)
    {
      Widget->Move(StepY);
    }
    if (StepX != 0)
    {
      OnSide(Widget->GetHighlight(), StepX);
    }
    if (Pressed({TEXT("OculusTouch_Left_Trigger_Click"), TEXT("OculusTouch_Left_X_Click"), TEXT("OculusTouch_Right_A_Click"), TEXT("Enter")}))
    {
      Widget->ActivateHighlight();
    }
  }
  Refresh();
  PlaceMenu();
  float Brightness = 800.0f;
  if (IConsoleVariable *Var = IConsoleManager::Get().FindConsoleVariable(TEXT("simdrive.Calib.MenuBrightness")))
  {
    Brightness = Var->GetFloat();
  }
  Menu->SetTintColorAndOpacity(FLinearColor(Brightness, Brightness, Brightness, 1.0f));
}
