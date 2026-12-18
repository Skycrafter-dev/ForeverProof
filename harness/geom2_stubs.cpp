// Out-of-scope base-class members needed only to construct the plug-surface objects of the
// geom2 generator (CMwNod reference counting, CMwId, CPlug, CPlugMaterial). None of the ported
// geometry or collision code reads this state. Reference counts never reach zero here, so
// nodes stay alive for the whole run (the generator leaks them on purpose).
#include "engine/core/mw_id.h"
#include "engine/core/cmw_nod.h"
#include "engine/rendering/plug.h"
#include "engine/rendering/plug_material.h"

CMwId::CMwId() {}
CMwId::~CMwId() {}
unsigned long CMwNod::MwAddRef(void) { return 1; }
unsigned long CMwNod::MwRelease(void) { return 1; }
void CMwNod::SetIdName(const char *) {}
void CMwNod::MwIsKilled(CMwNod *) {}
void CMwNod::OnNodLoaded(void) {}
CPlug::CPlug() {}
CPlug::~CPlug() {}
CPlugMaterial::CPlugMaterial() {}
CMwNod::~CMwNod(void) {}
CPlugMaterial::~CPlugMaterial(void) {}
CPlugMaterial::SDeviceMat::~SDeviceMat(void) {}
