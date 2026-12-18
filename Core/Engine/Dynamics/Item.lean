/-
  Port of the `CHmsItem` methods in ForeverValidator's `engine/physics/dynamics/`:
  `hms_item.cpp` (all methods of CHmsItem except the CHmsCorpus ones),
  `hms_item_corpuses.cpp`, `hms_item_collision_properties.cpp`, and the
  `CHmsCorpus::DetachFromWorld` contract used by the destructor.

  Item methods take the item id `i` (the `this` pointer) first. The
  destructor's `OnPhysicsItemDestroyed` and `DetachFromWorld` are external:
  see `sceneMobilOnPhysicsItemDestroyed` and `CHmsCorpus.detachFromWorld`.

  Callback objects are event-only (see World.lean). The `CSceneMobil` owner is
  an id; its only effect is the logged `OnPhysicsItemDestroyed` event.
-/
import Core.Engine.Dynamics.Corpus
import Core.Engine.Dynamics.Registry

namespace Forever
namespace Engine

/-- `CHmsCollisionContactSide`. -/
inductive CollisionContactSide
  | groupA
  | groupB
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsItem::SHmsCollisionGroupPair`. -/
structure CollisionGroupPair where
  groupA : UInt32
  groupB : UInt32
  solveImpulse : Bool
  contactHandlerForGroupA : Bool
  contactHandlerForGroupB : Bool
  deriving DecidableEq, Repr, Inhabited

namespace CollisionGroupPair

/-- `ContactHandlerEnabledForResponse(side)`. -/
def contactHandlerEnabledForResponse (p : CollisionGroupPair) (side : CollisionContactSide) : Bool :=
  match side with
  | .groupA => p.contactHandlerForGroupA
  | .groupB => p.contactHandlerForGroupB

/-- `ContactSideForCollisionResponse(itemCollisionGroup)`. -/
def contactSideForCollisionResponse (p : CollisionGroupPair) (itemCollisionGroup : UInt32) :
    CollisionContactSide :=
  if itemCollisionGroup != p.groupA then .groupB else .groupA

/-- `OppositeContactSideForCollisionResponse(side)` (static). -/
def oppositeContactSideForCollisionResponse (side : CollisionContactSide) : CollisionContactSide :=
  match side with
  | .groupA => .groupB
  | .groupB => .groupA

end CollisionGroupPair

namespace CHmsCorpus

/-- `CHmsCorpus::DetachFromWorld()` (external). Modelled contract: logs the call, clears the
    corpus's back-pointer to the item and removes it from that item's list (what the
    destructor loop relies on to make progress), and drops its zone registration. -/
def detachFromWorld (c : Nat) : WM Unit := do
  emit (.detach c)
  let cr ← getCorpus c
  match cr.zone with
  | some z => CHmsZone.removeCorpus z c
  | none => pure ()
  let cr2 ← getCorpus c
  match cr2.item with
  | some i =>
    let it ← getItem i
    match it.corpuses.findIdx? (· == c) with
    | some idx => setItem i { it with corpuses := (it.corpuses.set! idx it.corpuses.back!).pop }
    | none => pure ()
  | none => pure ()
  modifyCorpus c fun x => { x with item := none }

end CHmsCorpus

namespace CHmsItem

/-- `CHmsItem::CHmsItem()`: every member at its default. -/
def ctor : ItemRec := {}

/-- `CHmsItem::~CHmsItem()`. Clears the callbacks and the owner, notifies the owner,
    detaches every corpus that still points here (the loop pops the others), and
    finally drops the solid. -/
partial def dtorLoop (i : Nat) : WM Unit := do
  let it ← getItem i
  if it.corpuses.isEmpty then return
  let c := it.corpuses.back!
  let cr ← getCorpus c
  if cr.item == some i then
    CHmsCorpus.detachFromWorld c
  else
    setItem i { it with corpuses := it.corpuses.pop }
  dtorLoop i

/-- `CallbackSet(type, callback)`: stores the callback only if it is of the matching dynamic type. -/
def callbackSet (i : Nat) (ty : Nat) (callback : Option Nat) : WM Unit := do
  let w ← get
  let accept (want : Nat) : Option Nat :=
    match callback with
    | none => none
    | some id => if w.callbacks[id]! == want then some id else none
  match ty with
  | 0 => modifyItem i fun it => { it with computeForces := accept 0 }
  | 1 => modifyItem i fun it => { it with afterContacts := accept 1 }
  | 2 => modifyItem i fun it => { it with absorbContact := accept 2 }
  | _ => pure ()

/-- `CallbackGet(type)`. -/
def callbackGet (i : Nat) (ty : Nat) : WM (Option Nat) := do
  let it ← getItem i
  match ty with
  | 0 => return it.computeForces
  | 1 => return it.afterContacts
  | 2 => return it.absorbContact
  | _ => return none

/-- `RunComputeForcesCallback(dt)`. -/
def runComputeForces (i : Nat) (dt : B32) : WM Unit := runComputeForcesCallback i dt

/-- `RunAfterContactsCallback()`. -/
def runAfterContacts (i : Nat) : WM Unit := runAfterContactsCallback i

/-- `WantsAbsorbContactCallback()`. -/
def wantsAbsorbContactCallback (i : Nat) : WM Bool := do return (← getItem i).absorbContact.isSome

/-- `RunAbsorbContactCallback(contact)`: 0 when there is no callback or no contact. -/
def runAbsorbContactCallback (i : Nat) (contact : Option Nat) : WM Bool := do
  match (← getItem i).absorbContact, contact with
  | some cb, some ct =>
    emit (.callAbsorb cb i ct)
    return true
  | _, _ => return false

/-- `RunAbsorbContactCallback(contact)` with the contact by value: the event is logged with the
    constant id 0 (as `runAbsorbContactCallback`), then the installed body runs on the contact and
    the contact after the call is returned. -/
def runAbsorbContactCallbackWith (i : Nat) (contact : PhysContact) : WM PhysContact := do
  match (← getItem i).absorbContact with
  | some cb =>
    emit (.callAbsorb cb i 0)
    match ← getHooks with
    | some h => h.absorb cb i contact
    | none => return contact
  | none => return contact

def props (i : Nat) : WM ItemProps := do return (← getItem i).props

def modifyProps (i : Nat) (f : ItemProps → ItemProps) : WM Unit :=
  modifyItem i fun it => { it with props := f it.props }

def setProperties (i : Nat) (newProperties : ItemProps) : WM Unit :=
  modifyProps i fun _ => newProperties

def getProperties (i : Nat) : WM ItemProps := props i

def setContactInterest (i : Nat) (value : UInt32) : WM Unit :=
  modifyProps i fun p => { p with contactInterest := value }

def setIsCollisionStatic (i : Nat) (enabled : UInt32) : WM Unit :=
  modifyProps i fun p => { p with collisionStatic := enabled != 0 }

def setIsKinematicOnly (i : Nat) (enabled : UInt32) : WM Unit :=
  modifyProps i fun p => { p with kinematicOnly := enabled != 0 }

def setIsForcePointDynamicCollisionResponse (i : Nat) (enabled : UInt32) : WM Unit :=
  modifyProps i fun p => { p with forcePointDynamicCollisionResponse := enabled != 0 }

def setShadowCasterGroupMask (i : Nat) (mask : UInt64) : WM Unit := do
  modifyProps i fun p => { p with shadowCasterGroupMask := mask.toUInt32 &&& 0xfff }
  let p ← props i
  if p.shadowTexCastedCount != 0 && p.shadowCasterGroupMask == 0 then
    modifyProps i fun q => { q with shadowCasterGroupMask := 1 }

def setShadowReceiverGroupMask (i : Nat) (mask : UInt64) : WM Unit :=
  modifyProps i fun p => { p with shadowReceiverGroupMask := mask.toUInt32 }

def setShadowFakeEnable (i : Nat) (enabled : UInt32) : WM Unit :=
  modifyProps i fun p => { p with shadowFakeEnabled := enabled != 0 }

def setLightLensFlareEnable (i : Nat) (enabled : UInt32) : WM Unit :=
  modifyProps i fun p => { p with lightLensFlareEnabled := enabled != 0 }

def setOccluderForLightMap (i : Nat) (enabled : UInt32) : WM Unit :=
  modifyProps i fun p => { p with occluderForLightMap := enabled != 0 }

/-- `GetCorpusCat()`: non-const, clears the shadow/vision flags for background items. -/
def getCorpusCat (i : Nat) : WM HmsCorpusCat := do
  let p ← props i
  if p.background then
    modifyProps i fun q => { q with shadowTexCastedCount := 0, shadowTexCastedEnabled := true, visionStatic := false }
    return .background
  if p.active then
    return if p.visionStatic then .staticVision else .dynamic
  return if p.visionStatic then .staticCat else .dormant

/-- `UpdateCorpusCat()`: pushes the item's category to every corpus that is in a zone. -/
def updateCorpusCat (i : Nat) : WM Unit := do
  let newCategory ← getCorpusCat i
  let it ← getItem i
  for idx in [0:it.corpuses.size] do
    let c := it.corpuses[idx]!
    match (← getCorpus c).zone with
    | some z => CHmsZone.changeCorpusCategory z c newCategory.rank
    | none => pure ()

def setIsVisionStatic (i : Nat) (enabled : UInt32) : WM Unit := do
  let visionStatic := enabled != 0
  if (← props i).visionStatic != visionStatic then
    modifyProps i fun p => { p with visionStatic := visionStatic }
    updateCorpusCat i

def setCountShadowTexCasted (i : Nat) (count : UInt8) (enabled : UInt32) : WM Unit := do
  let shadowEnabled := enabled != 0
  let p ← props i
  if p.shadowTexCastedCount != count || p.shadowTexCastedEnabled != shadowEnabled then
    modifyProps i fun q => { q with shadowTexCastedCount := count, shadowTexCastedEnabled := shadowEnabled }
    if count != 0 && (← props i).shadowCasterGroupMask == 0 then
      modifyProps i fun q => { q with shadowCasterGroupMask := 1 }
    updateCorpusCat i

def setDynamicType (i : Nat) (dynamicType : UInt32) : WM Unit := do
  if (← props i).dynamicType != dynamicType then
    modifyProps i fun p => { p with dynamicType := dynamicType }
    updateCorpusCat i

def setIsBackground (i : Nat) (enabled : UInt32) : WM Unit := do
  modifyProps i fun p => { p with background := enabled != 0 }
  updateCorpusCat i

/-- `SetCollisionGroup(group)`: corpuses in a zone are removed from it and re-added around the change. -/
def setCollisionGroup (i : Nat) (group : UInt32) : WM Unit := do
  if group != (← props i).collisionGroup then
    let n := (← getItem i).corpuses.size
    let mut corpusZones : Array (Option Nat) := Array.replicate n none
    for idx in [0:n] do
      let c := (← getItem i).corpuses[idx]!
      match (← getCorpus c).zone with
      | some z =>
        corpusZones := corpusZones.set! idx (some z)
        CHmsZone.removeCorpus z c
      | none => pure ()
    modifyProps i fun p => { p with collisionGroup := group }
    for idx in [0:n] do
      let c := (← getItem i).corpuses[idx]!
      match corpusZones[idx]! with
      | some z => CHmsZone.addCorpus z c
      | none => pure ()

/-- `SetLightEmitter(enabled)`: the `int` value is passed on to the zones unchanged. -/
def setLightEmitter (i : Nat) (enabled : UInt32) : WM Unit := do
  let lightEmitter := enabled != 0
  if (← props i).lightEmitter != lightEmitter then
    modifyProps i fun p => { p with lightEmitter := lightEmitter }
    let it ← getItem i
    for idx in [0:it.corpuses.size] do
      let c := it.corpuses[idx]!
      match (← getCorpus c).zone with
      | some z => CHmsZone.corpusChangeLightEmitter z c enabled
      | none => pure ()

/-- `VisibleIdSet(visibleId)`: the light emitter flag is bit 0 of the id. -/
def visibleIdSet (i : Nat) (value : UInt32) : WM Unit :=
  setLightEmitter i (if value &&& 1 != 0 then 1 else 0)

/-- `SetSolid(solid)`: a no-op when the solid is unchanged, otherwise refreshes all corpuses. -/
def setSolid (i : Nat) (solid : Option Nat) : WM Unit := do
  let it ← getItem i
  if solid == it.solid then return
  setItem i { it with solid := solid }
  let it2 ← getItem i
  for c in it2.corpuses do
    CHmsCorpus.refreshFromSolid c

def dtor (i : Nat) : WM Unit := do
  modifyItem i fun it => { it with computeForces := none, afterContacts := none, absorbContact := none }
  let it ← getItem i
  let owner := it.sceneMobilOwner
  modifyItem i fun x => { x with sceneMobilOwner := none }
  match owner with
  | some o => sceneMobilOnPhysicsItemDestroyed o i
  | none => pure ()
  dtorLoop i
  setSolid i none

def solid (i : Nat) : WM (Option Nat) := do return (← getItem i).solid

/-- `RefreshCorpusesFromSolid()`. -/
def refreshCorpusesFromSolid (i : Nat) : WM Unit := do
  let it ← getItem i
  for c in it.corpuses do
    CHmsCorpus.refreshFromSolid c

/-- `AddCorpus(corpus)`: appends unless null or already present. -/
def addCorpus (i : Nat) (corpus : Option Nat) : WM Unit := do
  let it ← getItem i
  match corpus with
  | none => return
  | some c =>
    if it.corpuses.contains c then return
    setItem i { it with corpuses := it.corpuses.push c }

/-- `RemoveCorpus(corpus)`: swaps the found element with the last one, then pops. -/
def removeCorpus (i : Nat) (corpus : Option Nat) : WM Unit := do
  let it ← getItem i
  match corpus with
  | none => return
  | some c =>
    match it.corpuses.findIdx? (· == c) with
    | none => return
    | some idx => setItem i { it with corpuses := (it.corpuses.set! idx it.corpuses.back!).pop }

/-- `IsZombieCorpus()`. -/
def isZombieCorpus (i : Nat) : WM Bool := do return (← props i).zombie

/-- `CorpusAt(index)`. -/
def corpusAt (i : Nat) (index : Nat) : WM Nat := do return (← getItem i).corpuses[index]!

/-- `CorpusCount()`. -/
def corpusCount (i : Nat) : WM Nat := do return (← getItem i).corpuses.size

/-- `HasPortals()`. -/
def hasPortals (i : Nat) : WM Bool := do return (← getItem i).hasPortals

/-- `GetCorpus(zone)`: the first corpus whose zone is `zone`. -/
def corpusOf (i : Nat) (zone : Option Nat) : WM (Option Nat) := do
  let it ← getItem i
  for c in it.corpuses do
    if (← get).corpuses[c]!.zone == zone then return some c
  return none

/-- `GetCorpusIndex(zone)`: the index of the first corpus whose zone is `zone`. -/
def getCorpusIndex (i : Nat) (zone : Option Nat) : WM (Option Nat) := do
  let it ← getItem i
  for idx in [0:it.corpuses.size] do
    if (← get).corpuses[it.corpuses[idx]!]!.zone == zone then return some idx
  return none

/-- `GetZone(index)`. -/
def zoneOfCorpusAt (i : Nat) (index : Nat) : WM (Option Nat) := do
  let c ← corpusAt i index
  return (← getCorpus c).zone

/-- `FirstDyna()`: the body of corpus 0, if any. -/
def firstDyna (i : Nat) : WM (Option HmsDyna) := do
  let it ← getItem i
  if it.corpuses.isEmpty then return none
  return (← getCorpus it.corpuses[0]!).dyna

/-- Applies a dyna method to every corpus that has a body, in corpus order. -/
def mapDynas (i : Nat) (f : HmsDyna → HmsDyna) : WM Unit := do
  let it ← getItem i
  for idx in [0:it.corpuses.size] do
    let c := it.corpuses[idx]!
    CHmsCorpus.modifyDyna c f

def getLinearSpeed (i : Nat) : WM Vec3 := do
  match ← firstDyna i with
  | none => return Vec3.zero
  | some d => return d.getLocalLinearSpeed

def getAngularSpeed (i : Nat) : WM Vec3 := do
  match ← firstDyna i with
  | none => return Vec3.zero
  | some d => return d.getLocalAngularSpeed

def getForce (i : Nat) : WM Vec3 := do
  match ← firstDyna i with
  | none => return Vec3.zero
  | some d => return d.getLocalForce

def setLinearSpeed (i : Nat) (speed : Vec3) : WM Unit := mapDynas i (·.setLocalLinearSpeed speed)
def setAngularSpeed (i : Nat) (speed : Vec3) : WM Unit := mapDynas i (·.setLocalAngularSpeed speed)
def setForce (i : Nat) (force : Vec3) : WM Unit := mapDynas i (·.setLocalForce force)
def setTorque (i : Nat) (torque : Vec3) : WM Unit := mapDynas i (·.setLocalTorque torque)
def addForce (i : Nat) (force : Vec3) : WM Unit := mapDynas i (·.addLocalForce force)
def addTorque (i : Nat) (torque : Vec3) : WM Unit := mapDynas i (·.addLocalTorque torque)
def addForceAtPoint (i : Nat) (force point : Vec3) : WM Unit :=
  mapDynas i (·.addLocalForceAtPoint force point)
def addImpulseAtPoint (i : Nat) (impulse point : Vec3) : WM Unit :=
  mapDynas i (·.addLocalImpulseAtPoint impulse point)
def addImpulse (i : Nat) (impulse : Vec3) : WM Unit := mapDynas i (·.addLocalImpulse impulse)

def setSceneMobilOwner (i : Nat) (owner : Option Nat) : WM Unit :=
  modifyItem i fun it => { it with sceneMobilOwner := owner }

def sceneMobilOwner (i : Nat) : WM (Option Nat) := do return (← getItem i).sceneMobilOwner

/-- `ApplyBlockMobilDefaults()`. -/
def applyBlockMobilDefaults (i : Nat) : WM Unit := do
  setLightEmitter i 1
  setIsCollisionStatic i 1
  setIsVisionStatic i 1
  setCollisionGroup i 4
  setCountShadowTexCasted i 0 1
  setShadowCasterGroupMask i 2

/-- `CollisionGroupForCollisionResponse()`. -/
def collisionGroupForCollisionResponse (i : Nat) : WM UInt32 := do return (← props i).collisionGroup

/-- `ContactInterestForCollisionResponse()`. -/
def contactInterestForCollisionResponse (i : Nat) : WM UInt32 := do return (← props i).contactInterest

/-- `RequestsLocalContactPayloadForCollisionResponse()`: interest above Basic (1). -/
def requestsLocalContactPayloadForCollisionResponse (i : Nat) : WM Bool := do
  return (← props i).contactInterest > 1

/-- `SetLocation(location, zone)`. Moves the corpus registered in `zone` to `location`
    and keeps the other corpuses of the item at their relative offsets. The C++ indexes
    the corpus of `zone` unchecked, so the port assumes that corpus exists. -/
def setLocation (i : Nat) (location : Iso4) (zone : Option Nat) : WM Unit := do
  let some corpusIndex ← getCorpusIndex i zone | return
  let it ← getItem i
  let count := it.corpuses.size
  let primary := it.corpuses[corpusIndex]!
  if count > 1 then
    let primaryLocation ← CHmsCorpus.getLocation primary
    let inversePrimaryLocation := Iso4.setInverse primaryLocation
    let relativeLocation0 := Iso4.setMult location inversePrimaryLocation
    let relativeRotation := Mat3.orthoNormalize relativeLocation0.rotation
    let relativeTranslation := relativeLocation0.translation
    let relativeLocation := Iso4.set relativeRotation relativeTranslation
    for otherIndex in [0:count] do
      if otherIndex != corpusIndex then
        let c := it.corpuses[otherIndex]!
        let currentLocation ← CHmsCorpus.getLocation c
        let corpusLocation := Iso4.mult relativeLocation currentLocation
        CHmsCorpus.setLocation c corpusLocation
  CHmsCorpus.setLocation primary location

end CHmsItem

end Engine
end Forever
