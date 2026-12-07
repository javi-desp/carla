// SimDrive (Robix Technologies): simulation menu in the headset (F6): respawn the car, traffic,
// pedestrians, weather, events, pause. It drives the instructor panel (control_panel.py) over HTTP.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include <util/ue-header-guard-end.h>

#include "Carla/SimDrive/SimDriveCalibMenu.h"

#include "SimDriveSimMenu.generated.h"

/// The rows and actions of the F6 menu; it is shown and driven by an ASimDriveCalibrator on its
/// simulation page, the same menu as the calibration (left controller, same colours). Each row is a
/// request to the instructor panel's API (simdrive.Panel.Url, by default http://127.0.0.1:8080), so it
/// does what the panel does: the panel must be running (py -3.12 scripts\control_panel.py).
UCLASS(NotPlaceable)
class CARLA_API ASimDriveSimMenu : public AActor
{
  GENERATED_BODY()

public:

  ASimDriveSimMenu(const FObjectInitializer &ObjectInitializer);

  /// Asks the panel its state (current traffic, pedestrians, respawn spots).
  void Begin();

  TArray<USimDriveCalibMenu::FRow> Rows() const;
  const FString &GetStatus() const { return Status; }

  /// A on a row: applies it. Returns false on "Cerrar".
  bool OnMenu(int32 Row);
  /// Left/right on a row: changes its value.
  void OnSide(int32 Row, int32 Delta);

private:

  /// POST to the panel; Done is shown when it answers ok.
  void Post(const FString &Path, const FString &Json, const FString &Done);
  void FetchState();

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
