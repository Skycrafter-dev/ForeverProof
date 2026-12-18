/-
  Port of ForeverValidator `engine/physics/collision/collision_zone.cpp` (collision-zone
  ownership, registration, scheduling lifecycle, `IntersectSegment3`, the water zone of
  `CSceneVehicleWaterZone`), `collision_contact_routing.cpp` (sphere-contact buffers, buffer
  choice, tagging of new contacts, surface dispatch), and `collision_detection.cpp` (the
  corpus-pair and tree traversal, `DetectCollisionsCorpus`).

  `CHmsCollisionManager::SZone` is `CollZoneRec` in `HmsWorld.collZones`; a zone pointer is
  its index. `EnsureTreeSphereContact`'s 32-entry pointer cache is not ported: it returns the
  same owned contact as the linear search over `ownedSphereContacts`, so it has no effect on
  any value (skipped, as allowed).
-/
import Core.Engine.Collision.Groups
import Core.Engine.Dynamics.ForceFields

namespace Forever
namespace Engine

/-! ### Binary32 helpers (binary32_math.cpp) -/

/-- `Binary32::TruncateToUint32Modulo`: non-finite or `|x| >= 2^64` gives 0; otherwise the
    truncated magnitude mod 2^32, negated mod 2^32 when the sign bit is set. -/
def truncateToUint32Modulo (v : B32) : Nat :=
  if !v.isFinite || (fabsf v).ge (Fp.ofInt fmt32 (2 ^ 64)) then 0
  else
    let t : Int := v.truncInt
    let magnitude : Nat := (t.natAbs) % (2 ^ 32)
    if v.signBit then (2 ^ 32 - magnitude) % (2 ^ 32) else magnitude

/-- `Binary32::FromUnsignedInteger`: exact conversion followed by one rounding. -/
def fromUnsignedInteger (n : Nat) : B32 := Fp.ofInt fmt32 (n : Int)

/-- `static_cast<float>(int32_t)`. -/
def fromInt32 (i : Int) : B32 := Fp.ofInt fmt32 i

/-! ### CSceneVehicleWaterZone (collision_zone.cpp) -/

/-- The `WaterOccupancy` values (water_occupancy.h). -/
inductive WaterOccupancy
  | dry
  | water
  deriving DecidableEq, Repr, Inhabited

def WaterOccupancy.code : WaterOccupancy → UInt8
  | .dry => 0
  | .water => 1

/-- `WaterOccupancyGrid` (the inputs of `CSceneVehicleWaterZone::Configure`). -/
structure WaterOccupancyGrid where
  cellSize : Vec2
  origin : Vec2
  dimensionX : Nat
  dimensionY : Nat
  outside : WaterOccupancy
  cells : Array WaterOccupancy
  outsidePlaneIndex : UInt8
  planeIndices : Array UInt8
  planes : Array Vec4
  deriving Inhabited

namespace WaterZoneRec

/-- `GmMap2::CellCoordinate`. -/
def cellCoordinate (coord origin cellSize : B32) : Nat :=
  truncateToUint32Modulo ((coord - origin) / cellSize)

/-- `GmMap2::CellAt`. -/
def cellAt (w : WaterZoneRec) (p : Vec2) : Nat × Nat :=
  (cellCoordinate p.x w.origin.x w.cellSize.x, cellCoordinate p.y w.origin.y w.cellSize.y)

/-- `GmMap2::Contains`. -/
def contains (w : WaterZoneRec) (cell : Nat × Nat) : Bool :=
  cell.1 < w.dimensionX && cell.2 < w.dimensionY

/-- `GmMap2::IsInside(point)`. -/
def isInside (w : WaterZoneRec) (p : Vec2) : Bool := w.contains (w.cellAt p)

/-- `GmMap2::ValueAt(cell)`. -/
def valueAt (w : WaterZoneRec) (cell : Nat × Nat) : UInt8 :=
  if w.contains cell then w.cells[cell.1 + w.dimensionX * cell.2]! else w.outside

/-- `GmMap2::GetValue(point)`. -/
def getValue (w : WaterZoneRec) (p : Vec2) : UInt8 := w.valueAt (w.cellAt p)

/-- `GmMap2::SetValue(point, value)`. -/
def setValue (w : WaterZoneRec) (cell : Nat × Nat) (value : UInt8) : WaterZoneRec :=
  if w.contains cell then { w with cells := w.cells.set! (cell.1 + w.dimensionX * cell.2) value }
  else w

/-- `CSceneVehicleWaterZone::Disable()`. The map becomes the default `GmMap2`. -/
def disable (_w : WaterZoneRec) : WaterZoneRec :=
  { enabled := false, surfaceHeight := flit "-1000000.0",
    secondaryCullHeight := flit "1000000.0" }

/-- `CSceneVehicleWaterZone::Configure(occupancy, surfaceHeight, secondaryCullHeight)`. -/
def configure (occ : WaterOccupancyGrid) (surfaceHeight secondaryCullHeight : B32) :
    WaterZoneRec := Id.run do
  let declaresPlaneMap := !occ.planeIndices.isEmpty || !occ.planes.isEmpty ||
    occ.outsidePlaneIndex != 0
  let hasPlaneMap := declaresPlaneMap && occ.planeIndices.size == occ.cells.size &&
    occ.outsidePlaneIndex.toNat ≤ occ.planes.size &&
    occ.planeIndices.all (fun i => i.toNat ≤ occ.planes.size)
  if declaresPlaneMap && !hasPlaneMap then
    return disable {}
  let outside : UInt8 := if hasPlaneMap then occ.outsidePlaneIndex else occ.outside.code
  let dimX := occ.dimensionX
  let dimY := occ.dimensionY
  let mut w : WaterZoneRec :=
    { cellSize := occ.cellSize, origin := occ.origin, dimensionX := dimX,
      dimensionY := dimY, outside := outside,
      cells := Array.replicate (dimX * dimY) outside }
  for y in [0:dimY] do
    for x in [0:dimX] do
      let index := y * dimX + x
      if index ≥ occ.cells.size then
        break
      let value : UInt8 := if hasPlaneMap then occ.planeIndices[index]!
        else occ.cells[index]!.code
      w := w.setValue (x, y) value
  return { w with surfaceHeight := surfaceHeight, secondaryCullHeight := secondaryCullHeight,
                  enabled := true }

/-- `CSceneVehicleWaterZone::AcceptsRegion(sample, lowerY, upperY)`. -/
def acceptsRegion (w : WaterZoneRec) (sample : Vec2) (lowerY upperY : B32) : Bool :=
  if !w.enabled then false
  else
    let isInside := w.isInside sample
    let water := WaterOccupancy.water.code
    if !isInside && w.outside == water && w.surfaceHeight.gt lowerY then true
    else if !(upperY.gt w.secondaryCullHeight) || !(w.surfaceHeight.gt lowerY) then false
    else w.getValue sample == water

end WaterZoneRec

/-! ### SZone administration (collision_zone.cpp) -/

/-! ### Corpus registration with a collision zone (replay_vehicle_body.cpp) -/

namespace CHmsCorpusRegistration

/-- `CHmsCorpus::ClearCollisionManagerRegistration(zone)`: clears the registration when it
    points at `z`. -/
def clearFor (c z : Nat) : WM Unit := do
  let cr ← getCorpus c
  if cr.collisionZone == some z then
    setCorpus c { cr with collisionZone := none, collisionGroup := none, collisionId := 0 }

end CHmsCorpusRegistration

namespace CollZone

/-- `CHmsZoneDynamic::UnbindCollisionManager(managerZone)`. -/
def unbindZone (z dz : Nat) : WM Unit :=
  modify fun w => { w with zones := w.zones.modify dz (fun x => if x.collision == some z then { x with collision := none } else x) }

/-- The `CHmsCollisionManager::SZone` constructor's group setup: `InitGroupHeaders`
    (group index, and group 3 disabled). -/
def initGroupHeaders (zr : CollZoneRec) : CollZoneRec :=
  { zr with groups := (List.range 5).toArray.map fun g =>
      { (zr.groups[g]?.getD {}) with groupIndex := g, disabled := g == 3 } }

def pushAgainst (z : CollZoneRec) (g : Nat) (ag : AgainstRec) : CollZoneRec :=
  { z with groups := z.groups.modify g (fun gr => { gr with againstGroups := gr.againstGroups.push ag }) }

/-- `CHmsItem::DefaultCollisionGroupPairs` mapped through `AppendDefaultAgainstGroups`:
    returns the zone with the default against entries appended (in C++ order) and the count. -/
def appendDefaultAgainstGroups (zr : CollZoneRec) : CollZoneRec × Nat := Id.run do
  let mut z := zr
  let mut appended := 0
  for pairIndex in [0:defaultCollisionGroupPairs.size] do
    let pair := defaultCollisionGroupPairs[pairIndex]!
    let groupA := pair.groupA.toNat
    let groupB := pair.groupB.toNat
    if groupA == 0 || groupA > 5 || groupB == 0 || groupB > 5 then
      continue
    let sourceIndex := groupA - 1
    z := pushAgainst z sourceIndex { targetGroup := some (groupB - 1), pairIdx := some pairIndex }
    appended := appended + 1
    if groupA != groupB then
      let sourceIndex2 := groupB - 1
      z := pushAgainst z sourceIndex2 { targetGroup := some (groupA - 1), pairIdx := some pairIndex }
      appended := appended + 1
  return (z, appended)

/-- The constructor `SZone(zoneId, manager)`. -/
def create (zoneId : Nat) : CollZoneRec :=
  let base : CollZoneRec := { groups := Array.replicate 5 {}, zoneId := zoneId }
  (appendDefaultAgainstGroups (initGroupHeaders base)).1

/-- `SZone::DetachRegisteredCorpuses` and `DetachBoundDynamicZones`, then the group resets and
    the water disable, the rest of `SZone::Reset`. -/
def reset (z : Nat) : WM Unit := do
  let zr ← CollHeap.getZ z
  for c in zr.registeredCorpuses do
    CHmsCorpusRegistration.clearFor c z
  for dz in zr.boundDynamicZones do
    unbindZone z dz
  CollHeap.modifyZ z (fun x => { x with boundDynamicZones := #[] })
  for g in [0:5] do
    CollHeap.setG z g {}
  CollHeap.modifyZ z fun x =>
    { x with water := WaterZoneRec.disable x.water, activeGroupPair := none, activeCorpusA := none,
             activeCorpusB := none, activeBuffer := none, activeStaticTarget := none,
             zoneId := 0, nextCorpusRegistrationOrder := 0, ownedSphereContacts := #[],
             sphereBufferContacts := #[], registeredCorpuses := #[] }
  CollHeap.modifyZ z fun x => (appendDefaultAgainstGroups (initGroupHeaders x)).1

/-- `SZone::AttachDynamicZone(zone)`: records the dynamic zone and binds it to this manager. -/
def attachDynamicZone (z dz : Nat) : WM Unit := do
  CollHeap.modifyZ z fun x =>
    if x.boundDynamicZones.contains dz then x else { x with boundDynamicZones := x.boundDynamicZones.push dz }
  modify fun w => { w with zones := w.zones.modify dz (fun x => { x with collision := some z }) }

/-- `SZone::DetachDynamicZone(zone)`: swap-removes the record, then unbinds the zone. -/
def detachDynamicZone (z dz : Nat) : WM Unit := do
  CollHeap.modifyZ z fun x =>
    match x.boundDynamicZones.findIdx? (· == dz) with
    | some idx => { x with boundDynamicZones :=
        (x.boundDynamicZones.set! idx x.boundDynamicZones.back!).pop }
    | none => x
  unbindZone z dz

/-- `SZone::RemoveCorpus(corpus)`. -/
def removeCorpus (z c : Nat) : WM Unit := do
  let cr ← getCorpus c
  if cr.collisionZone != some z then return
  match cr.collisionGroup with
  | some g => CollGroup.removeCorpus z g c
  | none => pure ()
  CollHeap.modifyZ z fun x =>
    { x with activeCorpusA := if x.activeCorpusA == some c then none else x.activeCorpusA,
             activeCorpusB := if x.activeCorpusB == some c then none else x.activeCorpusB,
             registeredCorpuses := match x.registeredCorpuses.findIdx? (· == c) with
               | some idx => (x.registeredCorpuses.set! idx x.registeredCorpuses.back!).pop
               | none => x.registeredCorpuses }
  CHmsCorpusRegistration.clearFor c z

/-- `SZone::AddCorpus(corpus)`. -/
def addCorpus (z c : Nat) : WM Unit := do
  let cr ← getCorpus c
  let some i := cr.item | return
  if cr.collisionZone == some z then return
  let groupIndex := (← CHmsItem.collisionGroup i).toNat
  match cr.collisionZone with
  | some previous => removeCorpus previous c
  | none => pure ()
  let zr ← CollHeap.getZ z
  let group : Option Nat := if groupIndex != 0 && groupIndex ≤ 5 then some (groupIndex - 1) else none
  let id := zr.nextCorpusRegistrationOrder + 1
  CollHeap.modifyZ z fun x =>
    { x with registeredCorpuses := x.registeredCorpuses.push c,
             nextCorpusRegistrationOrder := x.nextCorpusRegistrationOrder + 1 }
  setCorpus c { cr with collisionZone := some z, collisionGroup := group, collisionId := id.toUInt32 }
  match group with
  | some g => CollGroup.addCorpus z g c
  | none => pure ()

/-- `SZone::UpdateStaticCollisionTrees()`. -/
def updateStaticCollisionTrees (z : Nat) : WM Unit := do
  for g in [0:5] do
    CollGroup.updateStaticCollisionTrees z g

/-- `SZone::PrepareCollisions()`. -/
def prepareCollisions (z : Nat) : WM Unit := do
  for g in [0:5] do
    CollGroup.computeNonStaticCorpusInfos z g
  for g in [0:5] do
    CollGroup.computeIsToPerformCollisions z g

/-- `IntersectSegmentTree3` (anonymous namespace of collision_zone.cpp). Returns the hit flag,
    the ratio and the material; the ratio is only meaningful on a hit. -/
partial def intersectSegmentTree3 (tree : Option Nat) (parent : Iso4) (start delta : Vec3) :
    WM (Bool × B32 × SurfaceMaterialId) := do
  let some t := tree | return (false, f0, SurfaceMaterialId.concrete)
  let tr ← CollHeap.getTree t
  if !tr.hasWorldBox then
    return (false, f0, SurfaceMaterialId.concrete)
  let bounds := BoxAligned.setMult tr.box parent
  if !bounds.testInterSegment start (start.addForCollision delta) then
    return (false, f0, SurfaceMaterialId.concrete)
  let location := tr.composeCollisionIso parent
  let mut hit := false
  let mut ratio := f0
  let mut material := SurfaceMaterialId.concrete
  if let some surface := tr.surface then
    let (ok, r, lm) := clipSegment3 surface.geometry (some location) start delta f0 {}
    if ok then
      hit := true
      ratio := r
      material := (surface.surfaceMaterialIdFromLocalIndex lm.index.toNat).getD SurfaceMaterialId.concrete
  for child in tr.children do
    let (ch, cr, cm) ← intersectSegmentTree3 (some child) location start delta
    if ch && (!hit || ratio.gt cr) then
      ratio := cr
      material := cm
      hit := true
  return (hit, ratio, material)

/-- `SZone::IntersectSegment3(groupId, start, delta, ratio, material)` (const in C++; the
    corpus pose query `LocationIso` writes the queried-location scratch). Returns the hit flag,
    ratio (FLT_MAX without a hit) and material. -/
def intersectSegment3 (z : Nat) (groupId : Nat) (start delta : Vec3) :
    WM (Bool × B32 × SurfaceMaterialId) := do
  let ratio0 := flit "3.4028234663852886e38"
  if groupId == 0 || groupId > 5 then
    return (false, ratio0, SurfaceMaterialId.concrete)
  let group ← CollHeap.getG z (groupId - 1)
  let stop := start.addForCollision delta
  let mut hit := false
  let mut ratio := ratio0
  let mut material := SurfaceMaterialId.concrete
  let cells := group.staticTrees
  let mut cellIndex := 0
  while cellIndex < cells.size do
    let cell := cells[cellIndex]!
    if !cell.bounds.testInterSegment start stop then
      cellIndex := cellIndex + cell.subtreeEntryCount
      continue
    cellIndex := cellIndex + 1
    if !cell.containsSurface then
      continue
    let record := cell.surface.get!
    let tree ← CollHeap.getTree record.tree
    let (ok, candidate, localMaterial) :=
      clipSegment3 (tree.surface.bind PlugSurface.geometry) (some record.location) start delta f0 {}
    if ok && ratio.gt candidate then
      ratio := candidate
      material := ((tree.surface.bind fun sf => sf.surfaceMaterialIdFromLocalIndex
        localMaterial.index.toNat)).getD SurfaceMaterialId.concrete
      hit := true
  for ci in [0:group.movingCorpuses.size] do
    let c := group.movingCorpuses[ci]!.corpus
    let location ← CHmsCorpus.locationIso c
    let (ok, candidate, candidateMaterial) ← intersectSegmentTree3 (← CHmsCorpus.collisionTree c)
      location start delta
    if ok && ratio.gt candidate then
      ratio := candidate
      material := candidateMaterial
      hit := true
  return (hit, ratio, material)

/-- `CHmsCollisionManager::SZone::~SZone()`: the registered corpora lose their registration and
    the bound dynamic zones are unbound (`DetachRegisteredCorpuses`, `DetachBoundDynamicZones`). -/
def destroy (z : Nat) : WM Unit := do
  let zr ← CollHeap.getZ z
  for c in zr.registeredCorpuses do
    CHmsCorpusRegistration.clearFor c z
  for dz in zr.boundDynamicZones do
    unbindZone z dz
  CollHeap.modifyZ z fun x => { x with registeredCorpuses := #[], boundDynamicZones := #[] }

end CollZone

end Engine
end Forever
