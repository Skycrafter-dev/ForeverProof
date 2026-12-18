// Constructors and destructors of the vehicle class chain for the wheel generator (bodies are the
// defaults, as in vehtune_stubs.cpp). The car object is built by the stub constructor.
#define private public
#define protected public
#include "engine/scene/scene_vehicle_car.h"
#include "engine/scene/scene_vehicle.h"
#include "engine/scene/scene_mobil.h"
#undef protected
#undef private

SSurfaceId::SSurfaceId(void) { Reset(); }
void SSurfaceId::Reset(void) { id_.SetInvalid(); }
const CMwId &SSurfaceId::Id(void) const { return id_; }

class CSceneMobilCallbackBinding {
 public:
  ~CSceneMobilCallbackBinding() {}
};

CSceneVehicleCar::CSceneVehicleCar(void) {}
CSceneVehicleCar::SSimulationWheel::SSimulationWheel(void) { ResetSimulationState(); }
CSceneVehicleCar::SSimulationWheel::~SSimulationWheel(void) {}
CSceneVehicle::CSceneVehicle(void) {}
CSceneVehicleCar::SEngine::SEngine(void) {}
CSceneVehicleCar::SDynaPart::SDynaPart(void) {}
CSceneVehicleCar::SDynaPart::~SDynaPart(void) {}
CSceneMobil::CSceneMobil(void) {}
CSceneObject::CSceneObject(void) {}
CSceneVehicleCar::~CSceneVehicleCar(void) {}
CSceneVehicle::~CSceneVehicle(void) {}
CSceneMobil::~CSceneMobil(void) {}
CSceneObject::~CSceneObject(void) {}
