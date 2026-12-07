// SimDrive (Robix Technologies): simulation menu in the headset (F2): respawn the car, traffic,
// pedestrians, weather, events, pause. It drives the instructor panel (control_panel.py) over HTTP.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include <util/ue-header-guard-end.h>

#include "SimDriveSimMenu.generated.h"

class UWidgetComponent;
class USimDriveCalibMenu;
class ASimDriveDriverView;

/// The same floating menu as the calibration (left controller: joystick up/down chooses, left/right
/// changes the value, trigger or X applies). Each row is a request to the instructor panel's API
/// (simdrive.Panel.Url, by default http://127.0.0.1:8080), so it does what the panel does: the panel
/// must be running (py -3.12 scripts\control_panel.py). On a monitor it shows flat on the screen.
UCLASS(NotPlaceable)
class CARLA_API ASimDriveSimMenu : public AActor
{
  GENERATED_BODY()

public:

  ASimDriveSimMenu(const FObjectInitializer &ObjectInitializer);

  /// Hangs from the driver view's tracking origin (like the calibrator) and asks the panel its state.
  void Begin(ASimDriveDriverView &View);

  /// "Cerrar" chosen: the owner destroys the menu.
  bool WantsToClose() const { return bClose; }

  virtual void Tick(float DeltaSeconds) override;
  virtual void EndPlay(const EEndPlayReason::Type Reason) override;

  UPROPERTY(VisibleAnywhere)
  TObjectPtr<UWidgetComponent> Menu;

  UPROPERTY(VisibleAnywhere)
  TObjectPtr<USceneComponent> LeftAim;

private:

  void Refresh();
  void OnMenu(int32 Row);
  void OnSide(int32 Row, int32 Delta);
  void PlaceMenu();
  bool Pressed(const TArray<FName> &Keys) const;
  /// POST to the panel; Done is shown when it answers ok.
  void Post(const FString &Path, const FString &Json, const FString &Done);
  void FetchState();

  TWeakObjectPtr<ASimDriveDriverView> View;

  UPROPERTY()
  TObjectPtr<USimDriveCalibMenu> ScreenMenu;

  bool bClose = false;
  bool bCentred = true;
  bool bLeftTracked = false;
  /// Respawn spots: keys for /api/respawn and what the menu shows.
  TArray<FString> PlaceKeys;
  TArray<FString> PlaceNames;
  int32 Place = 0;
  int32 Cars = 20;
  int32 Walkers = 40;
  int32 Preset = 0;
  int32 Hour = 12;
  int32 Event = 0;
  bool bPaused = false;
  FString Status;
};
