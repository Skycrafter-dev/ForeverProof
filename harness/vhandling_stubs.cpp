// Constructors and destructors of the base classes that the generator's car objects are built on
// (scene_vehicle.cpp, scene_mobil.cpp, scene_object.cpp, hms_corpus.cpp). The bodies are the
// defaults. The car-module constructors and destructors are defined by scene_vehicle_car.cpp.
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

CHmsCorpus::CHmsCorpus(void) {}
CHmsCorpus::~CHmsCorpus(void) {}
CSceneVehicle::CSceneVehicle(void) {}
// scene_vehicle_car_wheels.cpp: tree null, both isometries identity.
CSceneVehicle::SSurfaceHandler::SSurfaceHandler(void) {
  tree = nullptr;
  restIso.SetIdentity();
  currentIso.SetIdentity();
}
CSceneMobil::CSceneMobil(void) {}
CSceneObject::CSceneObject(void) {}
CSceneVehicle::~CSceneVehicle(void) {}
CSceneMobil::~CSceneMobil(void) {}
CSceneObject::~CSceneObject(void) {}

// plug_solid.cpp / plug_physical_object.cpp: the body solid of the generator (the physical
// parameters are the members the generator reads and writes).
CPlugPhysicalObject::CPlugPhysicalObject(void) {}

// scene_vehicle_material.cpp: the defaulted constructor and destructor of the material.
CSceneVehicleMaterial::CSceneVehicleMaterial(void) {}
CSceneVehicleMaterial::~CSceneVehicleMaterial(void) {}
