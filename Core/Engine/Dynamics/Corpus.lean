/-
  Port of the `CHmsCorpus` methods defined in ForeverValidator's
  `engine/physics/dynamics/`: `hms_item.cpp` (SetLocation, SetTranslation,
  RotateOf, RefreshFromSolid), `hms_corpus_callbacks.cpp`,
  `hms_corpus_water.cpp` (WaterGetPlaneEqInZone, Zone_UpdateWaterHeights) and
  `CHmsCorpus::ComputeOwnerForces` (compute_corpus_forces.cpp).

  `CHmsCorpus::GetLocation()` returns `&localIso` (collision_body_geometry.cpp),
  so `getLocation` is dyna-aware and fills `queriedLocation`. `CollisionTree()` is an input of the
  water query (`rootPresent`), and the shader/tree iteration of
  `WaterGetPlaneEqInZone` is an input list of candidates (see `WaterCandidate`).
-/
import Core.Engine.Dynamics.World

namespace Forever
namespace Engine

namespace CHmsCorpus

/-- `CHmsCorpus::GetLocation()` (collision_body_geometry.cpp): with a body, the write-state pose
    is copied into `queriedLocation` and returned; otherwise `localIso` is returned. -/
def getLocation (c : Nat) : WM Iso4 := do
  let cr ← getCorpus c
  match cr.dyna with
  | some d =>
    let loc := Iso4.set d.writeState.rotation d.writeState.position
    setCorpus c { cr with queriedLocation := loc }
    return loc
  | none => return cr.localIso

/-- Writes the dynamic body of a corpus, if it has one. -/
def modifyDyna (c : Nat) (f : HmsDyna → HmsDyna) : WM Unit :=
  modifyCorpus c fun cr => { cr with dyna := cr.dyna.map f }

/-- `CHmsCorpus::SetLocation(location)`. -/
def setLocation (c : Nat) (location : Iso4) : WM Unit := do
  modifyCorpus c fun cr => { cr with localIso := location }
  modifyDyna c fun d => d.setLocation location

/-- `CHmsCorpus::SetTranslation(translation)`. -/
def setTranslation (c : Nat) (translation : Vec3) : WM Unit := do
  modifyCorpus c fun cr => { cr with localIso := Iso4.setTranslation cr.localIso translation }
  modifyDyna c fun d => d.setTranslation translation

/-- `CHmsCorpus::RotateOf(rotation)`: dynamic bodies rotate through the dyna; others get a new location. -/
def rotateOf (c : Nat) (rotation : Mat3) : WM Unit := do
  let cr ← getCorpus c
  match cr.dyna with
  | some d => setCorpus c { cr with dyna := some (d.rotateOf rotation) }
  | none =>
    let rotated := Mat3.orthoNormalize (Mat3.setMult rotation cr.localIso.rotation)
    let location := Iso4.set rotated cr.localIso.translation
    setLocation c location

/-- `CHmsCorpus::RefreshFromSolid()`: copies the solid's physical parameters into the dyna. -/
def refreshFromSolid (c : Nat) : WM Unit := do
  let cr ← getCorpus c
  let some d := cr.dyna | return
  let some i := cr.item | return
  let some s := (← getItem i).solid | return
  let p := (← get).solids[s]!
  let params : HmsDynaParams :=
    { mass := p.mass
      bodyInertiaLike := p.impulseInertia
      linearDampingScale := p.linearFluidFriction
      angularDampingScale := p.physicalResponseCoefA
      maxStepDistance := p.physicalResponseCoefB
      forceScale := p.vehicleContactFeedbackScale
      localCenterOfMass := p.localCenterOfMass }
  setCorpus c { cr with dyna := some { d with dynaParams := params } }

/-- `CHmsCorpus::ComputeOwnerForces(dt)`. -/
def computeOwnerForces (c : Nat) (dt : B32) : WM Unit := do
  match (← getCorpus c).item with
  | some i => runComputeForcesCallback i dt
  | none => pure ()

/-- `CHmsCorpus::IsExcludedFromInitialForcePass()`. The C++ dereferences `item`
    unconditionally; the port returns `false` for a missing item (not reachable). -/
def isExcludedFromInitialForcePass (c : Nat) : WM Bool := do
  match (← getCorpus c).item with
  | some i => return (← getItem i).props.collisionGroup != 0
  | none => return false

/-- `CHmsCorpus::NotifyOwnerAfterContacts()`. -/
def notifyOwnerAfterContacts (c : Nat) : WM Unit := do
  match (← getCorpus c).item with
  | some i => runAfterContactsCallback i
  | none => pure ()

/-- One candidate of the `CPlugTree::CIteratorShader` walk in `WaterGetPlaneEqInZone`.
    `shaderPresent`/`treePresent`/`visualPresent` are the null tests; `treeToRoot` and
    `boundingCenterY` are the results of `GetThisToRootTransfo` and `BoundingBox().center.y`. -/
structure WaterCandidate where
  shaderPresent : Bool
  treePresent : Bool
  visualPresent : Bool
  archiveFlags : UInt32
  hasWaterBitmap : Bool
  treeToRoot : Iso4
  boundingCenterY : B32
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsCorpus::WaterGetPlaneEqInZone(plane)`. Returns the result and the (possibly unchanged)
    plane. `GetLocation()` is called only for the accepted candidate (the first one). -/
def waterGetPlaneEqInZone (c : Nat) (rootPresent : Bool) (candidates : List WaterCandidate)
    (plane : Vec4) : WM (Bool × Vec4) := do
  if !rootPresent then return (false, plane)
  match candidates with
  | [] => return (false, plane)
  | cand :: rest =>
    let provider := cand.treePresent && cand.visualPresent
    let skip := !cand.shaderPresent || !provider ||
      (cand.archiveFlags &&& 0x00c00000) != 0x00800000 || !cand.hasWaterBitmap
    if skip then waterGetPlaneEqInZone c rootPresent rest plane
    else
      let corpusLocation ← getLocation c
      let treeToWorld := Iso4.mult cand.treeToRoot corpusLocation
      let p0 : Vec4 := ⟨f0, f1, f0, -cand.boundingCenterY⟩
      return (true, Vec4.planeEqMult p0 treeToWorld)

/-- `Zone_UpdateWaterHeights(corpus)`. -/
def zoneUpdateWaterHeights (c : Nat) (rootPresent : Bool) (candidates : List WaterCandidate) :
    WM Unit := do
  let cr ← getCorpus c
  match cr.zone with
  | none => pure ()
  | some z =>
    let zeroPlane : Vec4 := ⟨f0, f0, f0, f0⟩
    let (found, plane) ← waterGetPlaneEqInZone c rootPresent candidates zeroPlane
    if found then CHmsZone.appendWaterPlaneEq z plane

end CHmsCorpus

end Engine
end Forever
