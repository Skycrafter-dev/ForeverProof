/-
  Port of ForeverValidator `engine/physics/world/hms_zone_registration.cpp` (corpus
  registration in a zone: categories, build and light-emitter lists, force fields, the
  base and dynamic `AddCorpus`/`RemoveCorpus`), `hms_zone_lifecycle.cpp` (destructors,
  `ResetSimulationState`, collision-manager binding, water planes), and
  `hms_zone_element.cpp` (`CHmsPoc`).

  These are the real ports. The Dynamics-layer mocks in Dynamics/World.lean (`CHmsZone.addCorpus`
  and friends, which only log) are kept until the dyna2 generator links these functions.

  `CHmsZone::AddCorpus` needs `Zone_UpdateWaterHeights`, whose candidate list is the
  shader/tree iteration of `CHmsCorpus::WaterGetPlaneEqInZone` (a boundary): it is the
  parameter `water` (root presence and the candidate list).
-/
import Core.Engine.Collision.PhysicsStep
import Core.Engine.Dynamics.Registry
import Core.Engine.Dynamics.ForceFields

namespace Forever
namespace Engine

namespace ZoneReg

/-- The category store of a zone (`corpusesByCategory_`). -/
def store (z : Nat) : WM CategoryStore := do
  return { categories := (← getZone z).categories }

def setStore (z : Nat) (s : CategoryStore) : WM Unit := do
  let zr ← getZone z
  setZone z { zr with categories := s.categories }

/-- `CHmsZone::ContainsCorpus(corpus)`. -/
def containsCorpus (z c : Nat) : WM Bool := do
  return (CHmsCorpusCategoryStore.find (← store z) c).isSome

/-- `CHmsZone::FirstCorpusOrNull()`. -/
def firstCorpusOrNull (z : Nat) : WM (Option Nat) := do
  return CHmsCorpusCategoryStore.firstOrNull (← store z)

/-- `CHmsZone::CorpusChangeCat(indexInCategory, oldCategory, newCategory)`. -/
def corpusChangeCat (z : Nat) (indexInCategory oldCategory newCategory : Nat) : WM Unit := do
  let (s, _) := CHmsCorpusCategoryStore.changeCategory (← store z)
    { category := oldCategory, index := indexInCategory } newCategory
  setStore z s

/-- `CHmsZone::ChangeCorpusCategory(corpus, newCategory)`. -/
def changeCorpusCategory (z c : Nat) (newCategory : Nat) : WM Unit := do
  match CHmsCorpusCategoryStore.find (← store z) c with
  | none => pure ()
  | some m =>
    if m.category == newCategory then pure ()
    else corpusChangeCat z m.index m.category newCategory

/-- Add-or-remove on an id list (`CorpusChangeBuild` / `CorpusChangeLightEmitter`): removal
    swaps the last element into the slot. -/
def updateList (list : Array Nat) (c : Nat) (enabled : Bool) : Array Nat :=
  match list.findIdx? (· == c) with
  | some idx => if enabled then list else (list.set! idx list.back!).pop
  | none => if enabled then list.push c else list

/-- `CHmsZone::CorpusChangeBuild(corpus, enabled)`. -/
def corpusChangeBuild (z c : Nat) (enabled : Bool) : WM Unit := do
  let zr ← getZone z
  setZone z { zr with buildCorpuses := updateList zr.buildCorpuses c enabled }

/-- `CHmsZone::CorpusChangeLightEmitter(corpus, enabled)`. -/
def corpusChangeLightEmitter (z c : Nat) (enabled : Bool) : WM Unit := do
  let zr ← getZone z
  setZone z { zr with lightEmitterCorpuses := updateList zr.lightEmitterCorpuses c enabled }

/-- `CHmsZone::AppendWaterPlaneEq(plane)`: a plane nearly equal to a stored one is not added.
    The bad_alloc false path is not modelled. -/
def appendWaterPlaneEq (z : Nat) (plane : Vec4) : WM Bool := do
  let zr ← getZone z
  if zr.waterPlanes.any (fun candidate => candidate.planeEqIsNearlyEqual plane) then
    return true
  setZone z { zr with waterPlanes := zr.waterPlanes.push plane }
  return true

/-- `CHmsZone::RemoveField(field)`. -/
def removeField (z f : Nat) : WM Unit := do
  let zr ← getZone z
  match zr.fields.findIdx? (· == f) with
  | some idx => setZone z { zr with fields := (zr.fields.set! idx zr.fields.back!).pop }
  | none => pure ()
  let fr ← getField f
  if fr.zone == some z then modifyField f fun x => { x with zone := none }

/-- `CHmsZone::AddField(field)`. -/
def addField (z f : Nat) : WM Unit := do
  match (← getField f).zone with
  | some other => if other != z then removeField other f
  | none => pure ()
  let zr ← getZone z
  if !zr.fields.contains f then
    setZone z { zr with fields := zr.fields.push f }
  modifyField f fun x => { x with zone := some z }

/-- `CHmsZone::RemoveCorpus(corpus)` (base class). -/
def removeCorpusBase (z c : Nat) : WM Unit := do
  let (s, _) := CHmsCorpusCategoryStore.remove (← store z) c
  setStore z s
  corpusChangeBuild z c false
  corpusChangeLightEmitter z c false
  if (← getCorpus c).zone == some z then
    modifyCorpus c fun x => { x with zone := none }

/-- `CHmsZoneDynamic::RemoveCorpus(corpus)`. -/
partial def removeCorpusDyn (z c : Nat) : WM Unit := do
  let zr ← getZone z
  if zr.collision.isSome && (← getCorpus c).collisionZone == zr.collision then
    CollZone.removeCorpus zr.collision.get! c
  let zr ← getZone z
  match zr.zombieCorpuses.findIdx? (· == c) with
  | some idx => setZone z { zr with zombieCorpuses := (zr.zombieCorpuses.set! idx zr.zombieCorpuses.back!).pop }
  | none => pure ()
  let zr ← getZone z
  match zr.dynamicCorpuses.findIdx? (· == c) with
  | some idx => setZone z { zr with dynamicCorpuses := (zr.dynamicCorpuses.set! idx zr.dynamicCorpuses.back!).pop }
  | none => pure ()
  removeCorpusBase z c

/-- `CHmsZone::AddCorpus(corpus)` (base class). `water` is the `WaterGetPlaneEqInZone` boundary:
    root presence and the candidate list. -/
def addCorpusBase (z c : Nat) (water : Bool × List CHmsCorpus.WaterCandidate) : WM Unit := do
  let cr ← getCorpus c
  let some i := cr.item | return
  if (← containsCorpus z c) then return
  match cr.zone with
  | some o => if o != z then removeCorpusDyn o c
  | none => pure ()
  let rank ← CHmsItem.getCorpusCat i
  let (s, _) := CHmsCorpusCategoryStore.add (← store z) c rank.rank
  setStore z s
  modifyCorpus c fun x => { x with zone := some z }
  -- Zone_UpdateWaterHeights(corpus)
  let (found, plane) ← CHmsCorpus.waterGetPlaneEqInZone c water.1 water.2 ⟨f0, f0, f0, f0⟩
  if found then
    let _ ← appendWaterPlaneEq z plane
  if (← CHmsItem.hasPortals i) then corpusChangeBuild z c true
  if (← CHmsItem.props i).lightEmitter then corpusChangeLightEmitter z c true

/-- `CHmsZoneDynamic::AddCorpus(corpus)`. -/
def addCorpusDyn (z c : Nat) (water : Bool × List CHmsCorpus.WaterCandidate) : WM Unit := do
  let cr ← getCorpus c
  let zr ← getZone z
  let some i := cr.item | return
  if zr.collision.isNone then return
  if (← containsCorpus z c) then return
  match cr.zone with
  | some o => if o != z then removeCorpusDyn o c
  | none => pure ()
  CollZone.addCorpus zr.collision.get! c
  if (← CHmsItem.isZombieCorpus i) then
    setZone z { (← getZone z) with zombieCorpuses := (← getZone z).zombieCorpuses.push c }
  else if (← getCorpus c).dyna.isSome then
    setZone z { (← getZone z) with dynamicCorpuses := (← getZone z).dynamicCorpuses.push c }
  addCorpusBase z c water

/-- `CHmsZoneDynamic::ResetSimulationState()` (the dyna lifecycle's reset path). -/
partial def resetSimulationState (z : Nat) : WM Unit := do
  while (← firstCorpusOrNull z).isSome do
    let some c ← firstCorpusOrNull z | break
    removeCorpusDyn z c
  let zr ← getZone z
  for f in zr.fields.reverse do
    removeField z f
  let zr ← getZone z
  setZone z { zr with linearDampingCoef := f1, angularDampingCoef := f1, dynamicCorpuses := #[],
                      zombieCorpuses := #[] }
  CollHeap.bufClear (← getZone z).collisionBuffer
  match (← getZone z).collision with
  | some cz => CollZone.detachDynamicZone cz z
  | none => pure ()

/-- `CHmsZoneDynamic::SetCollisionManagerZone(managerZone)`. -/
def setCollisionManagerZone (z cz : Nat) : WM Unit := do
  let zr ← getZone z
  if zr.collision == some cz then
    CollZone.attachDynamicZone cz z
    return
  if zr.collision.isSome && (← firstCorpusOrNull z).isSome then
    return
  match zr.collision with
  | some old => CollZone.detachDynamicZone old z
  | none => pure ()
  CollZone.attachDynamicZone cz z

/-- `CHmsZoneDynamic::~CHmsZoneDynamic()`: removes every corpus, then detaches from the
    collision manager. -/
partial def destroyDynamic (z : Nat) : WM Unit := do
  while (← firstCorpusOrNull z).isSome do
    let some c ← firstCorpusOrNull z | break
    removeCorpusDyn z c
  match (← getZone z).collision with
  | some cz => CollZone.detachDynamicZone cz z
  | none => pure ()
  -- The base-class destructor (`~CHmsZone`): the corpora are gone; the force fields are removed,
  -- last one first.
  while (← getZone z).fields.size > 0 do
    let zr ← getZone z
    removeField z zr.fields.back!

/-- `CHmsZone::GetCollisionZone()` of the base class (returns null; the dynamic zone overrides it). -/
def baseGetCollisionZone : Option Nat := none

/-- `CHmsZoneDynamic::BindCollisionManager(managerZone)`: the zone's manager pointer is set. -/
def bindCollisionManager (z cz : Nat) : WM Unit := do
  let zr ← getZone z
  setZone z { zr with collision := some cz }

end ZoneReg

/-! ### CHmsPoc (hms_zone_element.cpp) -/

/-- The fields of `CHmsPoc` (`location`, `speed`, `isOn`, `zone`). -/
structure PocRec where
  zone : Option Nat := none
  location : Iso4 := Iso4.setIdentity
  speed : Vec3 := Vec3.zero
  isOn : Bool := false
  deriving Inhabited

namespace PocRec

/-- `CHmsZoneElem::GetLocation()` (the base class returns null). -/
def zoneElemGetLocation : Option Iso4 := none

/-- `CHmsPoc::GetLocation()` (the base `CHmsZoneElem::GetLocation` returns null). -/
def getLocation (p : PocRec) : Option Iso4 := some p.location

/-- `CHmsPoc::SetLocation(location)`. -/
def setLocation (p : PocRec) (location : Iso4) : PocRec := { p with location := location }

/-- `CHmsPoc::SetZone(zone, location)`. -/
def setZone (p : PocRec) (zone : Nat) (location : Iso4) : PocRec :=
  { p with zone := some zone, location := location }

def switchOn (p : PocRec) : PocRec := { p with isOn := true }

def switchOff (p : PocRec) : PocRec := { p with isOn := false }

end PocRec

end Engine
end Forever
