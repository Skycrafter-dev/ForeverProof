// Constructors, destructors and small accessors that belong to other modules (scene_vehicle.cpp,
// scene_mobil.cpp, scene_vehicle_car.cpp, scene_vehicle_car_wheels.cpp, ...). They are defined
// here only so that the generator can build a CSceneVehicleCar; the bodies match the sources.
#define private public
#define protected public
#include "engine/scene/scene_vehicle_car.h"
#include "engine/scene/scene_vehicle.h"
#include "engine/scene/scene_mobil.h"
#undef protected
#undef private

// scene_vehicle.cpp: SSurfaceId
SSurfaceId::SSurfaceId(void) { Reset(); }
void SSurfaceId::Reset(void) { id_.SetInvalid(); }
const CMwId &SSurfaceId::Id(void) const { return id_; }

// scene_mobil.cpp defines this type; the stubs need it complete for unique_ptr's destructor.
class CSceneMobilCallbackBinding {
 public:
  ~CSceneMobilCallbackBinding() {}
};

// Constructors and destructors of the vehicle class chain (bodies are the defaults).
CSceneVehicleCar::CSceneVehicleCar(void) {}
CSceneVehicleCar::SSimulationWheel::SSimulationWheel(void) {}
CSceneVehicleCar::SSimulationWheel::~SSimulationWheel(void) {}

// Base classes and members of the vehicle class (constructed by the car stub above).
CSceneVehicle::CSceneVehicle(void) {}
CSceneVehicle::SSurfaceHandler::SSurfaceHandler(void) {}
CSceneVehicleCar::SEngine::SEngine(void) {}
CSceneVehicleCar::SDynaPart::SDynaPart(void) {}
CSceneVehicleCar::SDynaPart::~SDynaPart(void) {}
CSceneMobil::CSceneMobil(void) {}
CSceneObject::CSceneObject(void) {}

// The destructor is the key function of the vehicle class: defining it emits the vtable that the
// stub-constructed car objects point to. The base destructors are the defaults.
CSceneVehicleCar::~CSceneVehicleCar(void) {}
CSceneVehicle::~CSceneVehicle(void) {}
CSceneMobil::~CSceneMobil(void) {}
CSceneObject::~CSceneObject(void) {}
