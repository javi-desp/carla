// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Sensor/WorldObserver.h"
#include "Carla.h"
#include "Carla/Actor/ActorData.h"
#include "Carla/Actor/ActorRegistry.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaEngine.h"
#include "Carla/Traffic/TrafficLightBase.h"
#include "Carla/Traffic/TrafficLightComponent.h"
#include "Carla/Traffic/TrafficLightController.h"
#include "Carla/Traffic/TrafficLightGroup.h"
#include "Carla/Traffic/TrafficSignBase.h"
#include "Carla/Traffic/SignComponent.h"
#include "Carla/Walker/WalkerController.h"

#include <util/disable-ue4-macros.h>
#include <carla/rpc/String.h>
#include <carla/sensor/SensorRegistry.h>
#include <carla/sensor/data/ActorDynamicState.h>
#include <util/enable-ue4-macros.h>

#include <util/ue-header-guard-begin.h>
#include "CoreGlobals.h"
#include <util/ue-header-guard-end.h>

// Every tick serializes every registered actor. On large twins most of them are
// static signals (AlicanteXL: 3,149 signs + 1,865 lights) and, per signal and
// per tick, the snapshot looked up its sign component, converted the sign id
// to UTF-8 and read velocities from the physics scene: 4.5 ms of game thread
// for the signs alone (12/8/2026). The id and component are cached here,
// validated against the live id every tick, so the output is unchanged.
struct FWorldObserverSignCache
{
  TWeakObjectPtr<USignComponent> Component;
  FString From;
  char Utf8[64] = {};
  size_t Length = 0;
  bool bValid = false;
};

static TMap<const AActor *, FWorldObserverSignCache> GWorldObserverSignCache;

template <size_t N>
static void FWorldObserver_WriteSignId(
    FWorldObserverSignCache &Entry, const FString &SignId, char (&Out)[N])
{
  static_assert(N <= sizeof(Entry.Utf8), "sign id buffer larger than the cache");
  if (!Entry.bValid || !Entry.From.Equals(SignId, ESearchCase::CaseSensitive))
  {
    const std::string Utf8 = carla::rpc::FromFString(SignId);
    Entry.Length = Utf8.length();
    if (Entry.Length > N)
    {
      UE_LOG(LogCarla, Warning, TEXT("The max size of a signal id is 32. %s (%d)"), *SignId, Utf8.length());
      Entry.Length = N;
    }
    std::memcpy(Entry.Utf8, Utf8.c_str(), Entry.Length);
    Entry.From = SignId;
    Entry.bValid = true;
  }
  std::memset(Out, '\0', N);
  std::memcpy(Out, Entry.Utf8, Entry.Length);
}

static bool FWorldObserver_IsStaticSignal(const FCarlaActor &View)
{
  using AType = FCarlaActor::ActorType;
  return View.GetActorType() == AType::TrafficSign || View.GetActorType() == AType::TrafficLight;
}

static auto FWorldObserver_GetActorState(const FCarlaActor &View, const FActorRegistry &Registry)
{
  using AType = FCarlaActor::ActorType;

  carla::sensor::data::ActorDynamicState::TypeDependentState state{};

  if (AType::Vehicle == View.GetActorType())
  {
    auto Vehicle = Cast<ACarlaWheeledVehicle>(View.GetActor());
    if (Vehicle != nullptr)
    {
      state.vehicle_data.control = carla::rpc::VehicleControl{Vehicle->GetVehicleControl()};
      auto Controller = Cast<AWheeledVehicleAIController>(Vehicle->GetController());
      if (Controller != nullptr)
      {
        using TLS = carla::rpc::TrafficLightState;
        state.vehicle_data.traffic_light_state = static_cast<TLS>(Controller->GetTrafficLightState());
        state.vehicle_data.speed_limit = Controller->GetSpeedLimit();
        auto TrafficLight = Controller->GetTrafficLight();
        if (TrafficLight != nullptr)
        {
          state.vehicle_data.has_traffic_light = true;
          auto* TrafficLightView = Registry.FindCarlaActor(TrafficLight);
          if(TrafficLightView)
          {
            state.vehicle_data.traffic_light_id = TrafficLightView->GetActorId();
          }
          else
          {
            state.vehicle_data.has_traffic_light = false;
          }
        }
        else
        {
          state.vehicle_data.has_traffic_light = false;
        }
      }
      // Get the failure state by checking the rollover one as it is the only one currently implemented.
      // This will have to be expanded once more states are added
      state.vehicle_data.failure_state = Vehicle->GetFailureState();
      state.vehicle_data.open_doors = Vehicle->GetOpenDoorMask();
      state.vehicle_data.door_count = static_cast<uint8_t>(FMath::Min(Vehicle->GetDoorCount(), 8));
    }
  }

  else if (AType::Walker == View.GetActorType())
  {
    auto Walker = Cast<APawn>(View.GetActor());
    auto Controller = Walker != nullptr ? Cast<AWalkerController>(Walker->GetController()) : nullptr;
    if (Controller != nullptr)
    {
      state.walker_control = carla::rpc::WalkerControl{Controller->GetWalkerControl()};
    }
  }
  else if (AType::TrafficLight == View.GetActorType())
  {
    auto TrafficLight = Cast<ATrafficLightBase>(View.GetActor());
    if (TrafficLight != nullptr)
    {
      auto* TrafficLightComponent =
          TrafficLight->GetTrafficLightComponent();

      using TLS = carla::rpc::TrafficLightState;

      if(TrafficLightComponent == nullptr)
      {
        // Old way: traffic lights are actors
        state.traffic_light_data.sign_id[0] = '\0';
        state.traffic_light_data.state = static_cast<TLS>(TrafficLight->GetTrafficLightState());
        state.traffic_light_data.green_time = TrafficLight->GetGreenTime();
        state.traffic_light_data.yellow_time = TrafficLight->GetYellowTime();
        state.traffic_light_data.red_time = TrafficLight->GetRedTime();
        state.traffic_light_data.elapsed_time = TrafficLight->GetElapsedTime();
        state.traffic_light_data.time_is_frozen = TrafficLight->GetTimeIsFrozen();
        state.traffic_light_data.pole_index = TrafficLight->GetPoleIndex();
      }
      else
      {
        const UTrafficLightController* Controller =  TrafficLightComponent->GetController();
        const ATrafficLightGroup* Group = TrafficLightComponent->GetGroup();

        // This serializer runs every tick for every traffic light; on maps
        // whose signals fail junction grouping (e.g. HD-map OpenDRIVE with
        // placeholder junction connections) a per-tick per-light error floods
        // the log hard enough to stall the whole server. Log each condition
        // once per session -- the affected lights simply stream zeroed state.
        if (!Controller)
        {
          static bool bLoggedMissingController = false;
          if (!bLoggedMissingController)
          {
            bLoggedMissingController = true;
            UE_LOG(LogCarla, Warning, TEXT("TrafficLightComponent doesn't have any Controller assigned (logged once; affected lights stream zeroed state)"));
          }
        }
        else if (!Group)
        {
          static bool bLoggedMissingGroup = false;
          if (!bLoggedMissingGroup)
          {
            bLoggedMissingGroup = true;
            UE_LOG(LogCarla, Warning, TEXT("TrafficLightComponent doesn't have any Group assigned (logged once; affected lights stream zeroed state)"));
          }
        }
        else
        {
          FWorldObserver_WriteSignId(
              GWorldObserverSignCache.FindOrAdd(TrafficLight),
              TrafficLightComponent->GetSignId(),
              state.traffic_light_data.sign_id);
          state.traffic_light_data.state = static_cast<TLS>(TrafficLightComponent->GetLightState());
          state.traffic_light_data.green_time = Controller->GetGreenTime();
          state.traffic_light_data.yellow_time = Controller->GetYellowTime();
          state.traffic_light_data.red_time = Controller->GetRedTime();
          state.traffic_light_data.elapsed_time = Controller->GetElapsedTime();
          state.traffic_light_data.time_is_frozen = Group->IsFrozen();
          state.traffic_light_data.pole_index = TrafficLight->GetPoleIndex();
        }
      }
    }
  }
  else if (AType::TrafficSign == View.GetActorType())
  {
    auto TrafficSign = Cast<ATrafficSignBase>(View.GetActor());
    if (TrafficSign != nullptr)
    {
      FWorldObserverSignCache &Entry = GWorldObserverSignCache.FindOrAdd(TrafficSign);
      USignComponent *TrafficSignComponent = Entry.Component.Get();
      if (TrafficSignComponent == nullptr || TrafficSignComponent->GetOwner() != TrafficSign)
      {
        TrafficSignComponent = TrafficSign->FindComponentByClass<USignComponent>();
        Entry.Component = TrafficSignComponent;
        Entry.bValid = false;
      }
      if (TrafficSignComponent)
      {
        FWorldObserver_WriteSignId(
            Entry, TrafficSignComponent->GetSignId(), state.traffic_sign_data.sign_id);
      }
    }
  }
  return state;
}

static auto FWorldObserver_GetDormantActorState(const FCarlaActor &View, const FActorRegistry &Registry)
{
  using AType = FCarlaActor::ActorType;

  carla::sensor::data::ActorDynamicState::TypeDependentState state{};

  if (AType::Vehicle == View.GetActorType())
  {
      const FVehicleData* ActorData = View.GetActorData<FVehicleData>();
      state.vehicle_data.control = carla::rpc::VehicleControl{ActorData->Control};
      using TLS = carla::rpc::TrafficLightState;
      state.vehicle_data.traffic_light_state = TLS::Green;
      state.vehicle_data.speed_limit = ActorData->SpeedLimit;
      state.vehicle_data.has_traffic_light = false;
      state.vehicle_data.open_doors = ActorData->OpenDoorMask;
      state.vehicle_data.door_count = ActorData->DoorCount;
  }
  else if (AType::Walker == View.GetActorType())
  {
    const FWalkerData* ActorData = View.GetActorData<FWalkerData>();
    // auto Walker = Cast<APawn>(View.GetActor());
    // auto Controller = Walker != nullptr ? Cast<AWalkerController>(Walker->GetController()) : nullptr;
    // if (Controller != nullptr)
    // {
    //   state.walker_control = carla::rpc::WalkerControl{Controller->GetWalkerControl()};
    // }
    state.walker_control = ActorData->WalkerControl;
  }
  else if (AType::TrafficLight == View.GetActorType())
  {
    const FTrafficLightData* ActorData = View.GetActorData<FTrafficLightData>();
    const UTrafficLightController* Controller = ActorData->Controller;
    if(Controller)
    {
      using TLS = carla::rpc::TrafficLightState;
      const ATrafficLightGroup* Group = Controller->GetGroup();
      if(!Group)
      {
        // Same per-tick flood hazard as above: log once per session.
        static bool bLoggedMissingGroup = false;
        if (!bLoggedMissingGroup)
        {
          bLoggedMissingGroup = true;
          UE_LOG(LogCarla, Warning, TEXT("TrafficLight doesn't have any Group assigned (logged once; affected lights stream zeroed state)"));
        }
      }
      else
      {
        const FString fstring_sign_id = ActorData->SignId;
        const std::string sign_id = carla::rpc::FromFString(fstring_sign_id);
        constexpr size_t max_size = sizeof(state.traffic_light_data.sign_id);
        size_t sign_id_length = sign_id.length();
        if(max_size < sign_id_length)
        {
          UE_LOG(LogCarla, Warning, TEXT("The max size of a signal id is 32. %s (%d)"), *fstring_sign_id, sign_id.length());
          sign_id_length = max_size;
        }
        std::memset(state.traffic_light_data.sign_id, '\0', max_size);
        std::memcpy(state.traffic_light_data.sign_id, sign_id.c_str(), sign_id_length);
        state.traffic_light_data.state = static_cast<TLS>(Controller->GetCurrentState().State);
        state.traffic_light_data.green_time = Controller->GetGreenTime();
        state.traffic_light_data.yellow_time = Controller->GetYellowTime();
        state.traffic_light_data.red_time = Controller->GetRedTime();
        state.traffic_light_data.elapsed_time = Controller->GetElapsedTime();
        state.traffic_light_data.time_is_frozen = Group->IsFrozen();
        state.traffic_light_data.pole_index = ActorData->PoleIndex;
      }
    }
  }
  else if (AType::TrafficSign == View.GetActorType())
  {
    const FTrafficSignData* ActorData = View.GetActorData<FTrafficSignData>();
    const FString fstring_sign_id = ActorData->SignId;
    const std::string sign_id = carla::rpc::FromFString(fstring_sign_id);
    constexpr size_t max_size = sizeof(state.traffic_sign_data.sign_id);
    size_t sign_id_length = sign_id.length();
    if(max_size < sign_id_length)
    {
      UE_LOG(LogCarla, Warning, TEXT("The max size of a signal id is 32. %s (%d)"), *fstring_sign_id, sign_id.length());
      sign_id_length = max_size;
    }
    std::memset(state.traffic_light_data.sign_id, '\0', max_size);
    std::memcpy(state.traffic_sign_data.sign_id, sign_id.c_str(), sign_id_length);
  }
  return state;
}

static carla::geom::Vector3D FWorldObserver_GetAngularVelocity(const FCarlaActor &View, const AActor &Actor)
{
  const auto RootComponent = Cast<UPrimitiveComponent>(Actor.GetRootComponent());
  // A Multi-GPU secondary's mirror has the primary's, not motion of its own.
  const FVector AngularVelocity =
      View.HasMirroredKinematics() ?
          View.GetActorAngularVelocity() :
      RootComponent != nullptr ?
          RootComponent->GetPhysicsAngularVelocityInDegrees() :
          FVector{0.0f, 0.0f, 0.0f};
  return
  {
      (float)AngularVelocity.X,
      (float)AngularVelocity.Y,
      (float)AngularVelocity.Z
  };
}

static carla::geom::Vector3D FWorldObserver_GetAcceleration(
    const FCarlaActor &View,
    const FVector &Velocity,
    const float DeltaSeconds)
{
  FVector &PreviousVelocity = View.GetActorInfo()->Velocity;
  const FVector Acceleration = (Velocity - PreviousVelocity) / DeltaSeconds;
  PreviousVelocity = Velocity;
  return
  {
      (float)Acceleration.X,
      (float)Acceleration.Y,
      (float)Acceleration.Z
  };
}

static carla::Buffer FWorldObserver_Serialize(
    carla::Buffer &&buffer,
    const UCarlaEpisode &Episode,
    float DeltaSeconds,
    bool MapChange,
    bool PendingLightUpdates)
{
  TRACE_CPUPROFILER_EVENT_SCOPE_STR(__FUNCTION__);
  using Serializer = carla::sensor::s11n::EpisodeStateSerializer;
  using SimulationState = carla::sensor::s11n::EpisodeStateSerializer::SimulationState;
  using ActorDynamicState = carla::sensor::data::ActorDynamicState;


  const FActorRegistry &Registry = Episode.GetActorRegistry();

  auto total_size = sizeof(Serializer::Header) + sizeof(ActorDynamicState) * Registry.Num();
  auto current_size = 0;
  // Set up buffer for writing.
  buffer.reset(total_size);
  auto write_data = [&current_size, &buffer](const auto &data)
  {
    auto begin = buffer.begin() + current_size;
    std::memcpy(begin, &data, sizeof(data));
    current_size += sizeof(data);
  };

  constexpr float TO_METERS = 1e-2;

  // Write header.
  Serializer::Header header;
  header.episode_id = Episode.GetId();
  header.platform_timestamp = FPlatformTime::Seconds();
  header.delta_seconds = DeltaSeconds;
  FIntVector MapOrigin = Episode.GetCurrentMapOrigin();
  FIntVector MapOriginInMeters = MapOrigin / 100;
  header.map_origin = carla::geom::Vector3DInt{ MapOriginInMeters.X, MapOriginInMeters.Y, MapOriginInMeters.Z };

  uint8_t simulation_state = (SimulationState::MapChange * MapChange);
  simulation_state |= (SimulationState::PendingLightUpdate * PendingLightUpdates);

  header.simulation_state = static_cast<SimulationState>(simulation_state);

  write_data(header);

  // One actor's record; false if World Partition streamed it out without
  // notifying the registry (the entry is still Active but the weak pointer is
  // null): it is skipped that frame, as before.
  auto BuildInfo = [&](const FCarlaActor *View, ActorDynamicState &Out) -> bool
  {
    FTransform ActorTransform;
    FVector Velocity(0.0f);
    carla::geom::Vector3D AngularVelocity(0.0f, 0.0f, 0.0f);
    carla::geom::Vector3D Acceleration(0.0f, 0.0f, 0.0f);
    carla::sensor::data::ActorDynamicState::TypeDependentState State{};

    check(View);

    if(View->IsDormant())
    {
      const FActorData* ActorData = View->GetActorData();
      Velocity = TO_METERS * ActorData->Velocity;
      AngularVelocity = carla::geom::Vector3D
      {
          (float)ActorData->AngularVelocity.X,
          (float)ActorData->AngularVelocity.Y,
          (float)ActorData->AngularVelocity.Z
      };
      Acceleration = FWorldObserver_GetAcceleration(*View, Velocity, DeltaSeconds);
      State = FWorldObserver_GetDormantActorState(*View, Registry);
    }
    else
    {
      const AActor* Actor = View->GetActor();
      if (Actor == nullptr)
      {
        // World Partition streamed the actor out without notifying the
        // registry (the entry is still Active but the weak pointer is now
        // null). Skip it this frame; converting these to dormant on
        // stream-out is tracked as follow-up work.
        return false;
      }
      // Go through FCarlaActor::GetActorVelocity() rather than
      // Actor->GetVelocity() directly: FWalkerActor overrides it to read
      // UCharacterMovementComponent::Velocity, since AActor::GetVelocity()
      // (via APawn::GetVelocity()) prefers the root component's
      // physics-body velocity whenever it's simulating physics -- true for
      // walker Blueprints set up for ragdoll death even while walking
      // normally via AddMovementInput -- which reported near-zero here
      // despite the walker actually moving. All other actor types are
      // unaffected: the base FCarlaActor::GetActorVelocity() still just
      // returns GetActor()->GetVelocity(), identical to before.
      // Signals never move: their velocities stay zero without reading the
      // physics scene for thousands of actors every tick.
      if (!FWorldObserver_IsStaticSignal(*View))
      {
        Velocity = TO_METERS * View->GetActorVelocity();
        AngularVelocity = FWorldObserver_GetAngularVelocity(*View, *Actor);
        Acceleration = FWorldObserver_GetAcceleration(*View, Velocity, DeltaSeconds);
      }
      State = FWorldObserver_GetActorState(*View, Registry);
    }
    ActorTransform = View->GetActorGlobalTransform();

    Out = ActorDynamicState{
      View->GetActorId(),
      View->GetActorState(),
      carla::geom::Transform(ActorTransform),
      carla::geom::Vector3D(Velocity.X, Velocity.Y, Velocity.Z),
      AngularVelocity,
      Acceleration,
      State
    };
    return true;
  };

  // Signals (AlicanteXL: 3,149 signs + 1,865 lights) still cost ~3 ms per tick
  // with the id cache: visiting each one's actor and transform is memory-bound.
  // Their records are cached and recomputed round-robin: each tick a sign
  // whose index matches the tick modulo 120 (whole set every ~1.7 s at 72 FPS;
  // they never move) and lights modulo 8 (a light's state change reaches the
  // clients at most ~0.1 s later). Everything is recomputed at once when the
  // number of signals changes or on a new episode. Every actor is still in
  // every snapshot (clients take a missing actor for a destroyed one); only
  // their order in it changes, which clients do not rely on.
  struct FSignalRecords
  {
    TArray<const FCarlaActor *> Views;   // this tick, in registry order
    TArray<ActorDynamicState> Records;
    TArray<bool> Valid;
    int32 Source = -1;
    uint64 Episode = MAX_uint64;
  };
  static FSignalRecords GSigns;
  static FSignalRecords GLights;
  static uint64 GSerializeTick = 0;
  ++GSerializeTick;
  GSigns.Views.Reset();
  GLights.Views.Reset();

  // Write every actor but the signals, which are collected for below.
  for (auto& It : Registry)
  {
    const FCarlaActor* View = It.Value.Get();
    check(View);
    const FCarlaActor::ActorType Type = View->GetActorType();
    if (Type == FCarlaActor::ActorType::TrafficSign)
    {
      GSigns.Views.Add(View);
      continue;
    }
    if (Type == FCarlaActor::ActorType::TrafficLight)
    {
      GLights.Views.Add(View);
      continue;
    }
    ActorDynamicState info{};
    if (BuildInfo(View, info))
    {
      write_data(info);
    }
  }

  auto WriteSignals = [&](FSignalRecords &Cache, uint32 Period)
  {
    const int32 Num = Cache.Views.Num();
    const bool bAll = Num != Cache.Source || Cache.Episode != Episode.GetId();
    if (bAll)
    {
      Cache.Records.SetNumZeroed(Num);
      Cache.Valid.Init(false, Num);
      Cache.Source = Num;
      Cache.Episode = Episode.GetId();
    }
    const uint32 Phase = static_cast<uint32>(GSerializeTick % Period);
    for (int32 i = 0; i < Num; ++i)
    {
      if (bAll || (static_cast<uint32>(i) % Period) == Phase)
      {
        Cache.Valid[i] = BuildInfo(Cache.Views[i], Cache.Records[i]);
      }
      if (Cache.Valid[i])
      {
        write_data(Cache.Records[i]);
      }
    }
  };
  WriteSignals(GSigns, 120u);
  WriteSignals(GLights, 8u);

  // Shrink buffer
  buffer.resize(current_size);

  check(buffer.size() == current_size);

  return std::move(buffer);
}

void FWorldObserver::BroadcastTick(
    const UCarlaEpisode &Episode,
    float DeltaSecond,
    bool MapChange,
    bool PendingLightUpdates)
{
  TRACE_CPUPROFILER_EVENT_SCOPE_STR(__FUNCTION__);

  if (!Stream.IsStreamReady())
    return;

  auto AsyncStream = Stream.MakeAsyncDataStream(*this, Episode.GetElapsedGameTime());

  carla::Buffer buffer = FWorldObserver_Serialize(
      AsyncStream.PopBufferFromPool(),
      Episode,
      DeltaSecond,
      MapChange,
      PendingLightUpdates);

  AsyncStream.SerializeAndSend(*this, std::move(buffer));
}
