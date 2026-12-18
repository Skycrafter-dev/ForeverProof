/-
  Dynamics object-layer differential test: replays harness/dyna2_vectors.txt
  (generated from ForeverValidator's hms_item.cpp, compute_corpus_forces.cpp,
  hms_corpus_registry.cpp, hms_corpus_water.cpp, hms_item_corpuses.cpp,
  hms_item_collision_properties.cpp, hms_corpus_callbacks.cpp, hms_poc.cpp)
  through the Lean port.

  Each case reads the whole object heap (items, corpuses, zones, force fields,
  callbacks, solids), then its arguments, runs the port, and writes the whole heap
  back together with the external-call trace and the results. The word order is
  the one of `encWorld` / `encItem` / `encDyna` in harness/dyna2_vectors.cpp.
-/
import Tests.Harness
import Core.Engine.Dynamics.Item
import Core.Engine.Dynamics.Registry
import Core.Engine.Dynamics.ForceFields
import Core.Engine.Dynamics.Poc
open Forever Engine Harness

namespace Dyna2Harness

/-! ### Encoding helpers (same conventions as the generator) -/

def bn (b : Bool) : Nat := if b then 1 else 0

/-- Option pointer: 0 for none, index + 1 otherwise. -/
def oOpt (o : Option Nat) : List Nat :=
  match o with
  | none => [0]
  | some n => [n + 1]

def rOpt : R (Option Nat) := do
  let w ← word
  pure (if w == 0 then none else some (w - 1))

def oDynEnum : EDynamicType → Nat
  | .linearOnly => 0
  | .fullAngularDynamics => 1
  | .frozen => 2

def rDynEnum : R EDynamicType := do
  let w ← word
  pure (if w == 0 then .linearOnly else if w == 1 then .fullAngularDynamics else .frozen)

/-! ### Dynamic body -/

def rStateD : R HmsStateDyna := do
  let rq ← quat
  let r ← mat3
  let p ← vec3
  let ls ← vec3
  let lc ← vec3
  let av ← vec3
  let fo ← vec3
  let tq ← vec3
  let iw ← mat3
  let tv ← bool
  let tls ← vec3
  pure ⟨rq, r, p, ls, lc, av, fo, tq, iw, tv, tls⟩

def oStateD (s : HmsStateDyna) : List Nat :=
  oQ s.rotationQuat ++ oM s.rotation ++ oV s.position ++ oV s.linearSpeed ++
    oV s.linearCorrectionSpeed ++ oV s.angularSpeed ++ oV s.force ++ oV s.torque ++
    oM s.inverseInertiaWorld ++ [bn s.tweakedLinearSpeedValid] ++ oV s.tweakedLinearSpeed

def rParamsD : R HmsDynaParams := do
  let mass ← f32
  let body ← mat3
  let ld ← f32
  let ad ← f32
  let msd ← f32
  let fs ← f32
  let com ← vec3
  pure ⟨mass, body, ld, ad, msd, fs, com⟩

def oParamsD (p : HmsDynaParams) : List Nat :=
  [p.mass.bits] ++ oM p.bodyInertiaLike ++
    [p.linearDampingScale.bits, p.angularDampingScale.bits, p.maxStepDistance.bits,
     p.forceScale.bits] ++ oV p.localCenterOfMass

def rDyna : R HmsDyna := do
  let flag ← word
  let v ← f32
  let mas : Option B32 := if flag != 0 then some v else none
  let params ← rParamsD
  let t ← rStateD
  let wr ← rStateD
  let c ← rStateD
  let n ← nat
  let mut pend : Array Vec3 := #[]
  for _ in [0:n] do
    pend := pend.push (← vec3)
  let act ← bool
  let dyn ← rDynEnum
  pure ⟨mas, params, t, wr, c, pend, act, dyn⟩

def oDyna (d : HmsDyna) : List Nat :=
  (match d.maxAngularSpeed with
    | none => [0, 0]
    | some v => [1, v.bits]) ++
  oParamsD d.dynaParams ++ oStateD d.tempState ++ oStateD d.writeState ++
  oStateD d.currentState ++ [d.pendingCollisionReplacements.size] ++
  d.pendingCollisionReplacements.foldl (fun acc v => acc ++ oV v) [] ++
  [bn d.isDynamicActive, oDynEnum d.dynamicType]

/-! ### Item -/

def rProps : R ItemProps := do
  let ci ← word
  let cg ← word
  let dt ← word
  let active ← bool
  let collisionStatic ← bool
  let kinematicOnly ← bool
  let forcePoint ← bool
  let visionStatic ← bool
  let background ← bool
  let zombie ← bool
  let occluder ← bool
  let stcEnabled ← bool
  let shadowFake ← bool
  let lensFlare ← bool
  let lightEmitter ← bool
  let stc ← word
  let scm ← word
  let srm ← word
  pure { contactInterest := ci.toUInt32, collisionGroup := cg.toUInt32, dynamicType := dt.toUInt32,
         active, collisionStatic, kinematicOnly, forcePointDynamicCollisionResponse := forcePoint,
         visionStatic, background, zombie, occluderForLightMap := occluder,
         shadowTexCastedEnabled := stcEnabled, shadowFakeEnabled := shadowFake,
         lightLensFlareEnabled := lensFlare, lightEmitter, shadowTexCastedCount := stc.toUInt8,
         shadowCasterGroupMask := scm.toUInt32, shadowReceiverGroupMask := srm.toUInt32 }

def oProps (p : ItemProps) : List Nat :=
  [p.contactInterest.toNat, p.collisionGroup.toNat, p.dynamicType.toNat, bn p.active,
   bn p.collisionStatic, bn p.kinematicOnly, bn p.forcePointDynamicCollisionResponse,
   bn p.visionStatic, bn p.background, bn p.zombie, bn p.occluderForLightMap,
   bn p.shadowTexCastedEnabled, bn p.shadowFakeEnabled, bn p.lightLensFlareEnabled,
   bn p.lightEmitter, p.shadowTexCastedCount.toNat, p.shadowCasterGroupMask.toNat,
   p.shadowReceiverGroupMask.toNat]

def rItem : R ItemRec := do
  let props ← rProps
  let solid ← rOpt
  let hp ← bool
  let n ← nat
  let mut cs : Array Nat := #[]
  for _ in [0:n] do
    cs := cs.push (← nat)
  let owner ← rOpt
  let cf ← rOpt
  let af ← rOpt
  let ab ← rOpt
  pure { props, solid, hasPortals := hp, corpuses := cs, sceneMobilOwner := owner,
         computeForces := cf, afterContacts := af, absorbContact := ab }

def oItem (it : ItemRec) : List Nat :=
  oProps it.props ++ oOpt it.solid ++ [bn it.hasPortals] ++ [it.corpuses.size] ++
    it.corpuses.toList ++ oOpt it.sceneMobilOwner ++ oOpt it.computeForces ++
    oOpt it.afterContacts ++ oOpt it.absorbContact

/-! ### Corpus, zone, force field, solid -/

def rCorpus : R CorpusRec := do
  let iso ← iso4
  let item ← rOpt
  let hasDyna ← word
  let dyna ← if hasDyna != 0 then do pure (some (← rDyna)) else pure none
  let zone ← rOpt
  let queried ← iso4
  pure { localIso := iso, item, dyna, zone, queriedLocation := queried }

def oCorpus (c : CorpusRec) : List Nat :=
  oI c.localIso ++ oOpt c.item ++
    (match c.dyna with
      | none => [0]
      | some d => 1 :: oDyna d) ++
    oOpt c.zone ++ oI c.queriedLocation

def rZone : R ZoneRec := do
  let n ← nat
  let mut fs : Array Nat := #[]
  for _ in [0:n] do
    fs := fs.push (← nat)
  let lin ← f32
  let ang ← f32
  pure { fields := fs, linearDampingCoef := lin, angularDampingCoef := ang }

def oZone (z : ZoneRec) : List Nat :=
  [z.fields.size] ++ z.fields.toList ++ [z.linearDampingCoef.bits, z.angularDampingCoef.bits]

def rField : R FieldRec := do
  let zone ← rOpt
  let k ← word
  if k == 1 then
    let hv ← bool
    let v ← vec3
    pure { zone, kind := .uniform hv v }
  else if k == 2 then
    let c ← vec3
    let r ← f32
    let s ← f32
    let bc ← vec3
    let be ← vec3
    pure { zone, kind := .ball c r s ⟨bc, be⟩ }
  else
    pure { zone, kind := .base }

def oField (f : FieldRec) : List Nat :=
  oOpt f.zone ++
    (match f.kind with
      | .base => [0]
      | .uniform hv v => [1, bn hv] ++ oV v
      | .ball c r s b => [2] ++ oV c ++ [r.bits, s.bits] ++ oV b.center ++ oV b.halfExtents)

def rSolid : R PhysicalParams := do
  let mass ← f32
  let imp ← mat3
  let lf ← f32
  let ca ← f32
  let cb ← f32
  let vf ← f32
  let com ← vec3
  pure ⟨mass, imp, lf, ca, cb, vf, com⟩

def oSolid (p : PhysicalParams) : List Nat :=
  [p.mass.bits] ++ oM p.impulseInertia ++
    [p.linearFluidFriction.bits, p.physicalResponseCoefA.bits, p.physicalResponseCoefB.bits,
     p.vehicleContactFeedbackScale.bits] ++ oV p.localCenterOfMass

/-! ### Heap -/

def readWorld : R HmsWorld := do
  let ni ← nat
  let mut items : Array ItemRec := #[]
  for _ in [0:ni] do
    items := items.push (← rItem)
  let nc ← nat
  let mut corpuses : Array CorpusRec := #[]
  for _ in [0:nc] do
    corpuses := corpuses.push (← rCorpus)
  let nz ← nat
  let mut zones : Array ZoneRec := #[]
  for _ in [0:nz] do
    zones := zones.push (← rZone)
  let nf ← nat
  let mut fields : Array FieldRec := #[]
  for _ in [0:nf] do
    fields := fields.push (← rField)
  let ncb ← nat
  let mut callbacks : Array Nat := #[]
  for _ in [0:ncb] do
    callbacks := callbacks.push (← nat)
  let ns ← nat
  let mut solids : Array PhysicalParams := #[]
  for _ in [0:ns] do
    solids := solids.push (← rSolid)
  pure { items, corpuses, zones, fields, callbacks, solids }

def encEv : Ev → List Nat
  | .zoneAddCorpus z c => [0, z, c]
  | .zoneRemoveCorpus z c => [1, z, c]
  | .zoneChangeCat z c k => [2, z, c, k]
  | .zoneLightEmitter z c e => [3, z, c, e.toNat]
  | .zoneAddField z f => [4, z, f]
  | .zoneRemoveField z f => [5, z, f]
  | .zoneWater z p => [6, z] ++ oV4 p
  | .ownerDestroyed o i => [7, o, i]
  | .detach c => [8, c]
  | .callCompute cb i dt => [9, cb, i, dt.bits]
  | .callAfter cb i => [10, cb, i]
  | .callAbsorb cb i c => [11, cb, i, c]

def writeWorld (w : HmsWorld) : List Nat :=
  [w.items.size] ++ w.items.foldl (fun acc it => acc ++ oItem it) [] ++
  [w.corpuses.size] ++ w.corpuses.foldl (fun acc c => acc ++ oCorpus c) [] ++
  [w.zones.size] ++ w.zones.foldl (fun acc z => acc ++ oZone z) [] ++
  [w.fields.size] ++ w.fields.foldl (fun acc f => acc ++ oField f) [] ++
  [w.callbacks.size] ++ w.callbacks.toList ++
  [w.solids.size] ++ w.solids.foldl (fun acc p => acc ++ oSolid p) [] ++
  [w.trace.size] ++ w.trace.foldl (fun acc e => acc ++ encEv e) []

def oStore (s : CategoryStore) : List Nat :=
  s.categories.foldl (fun acc c => acc ++ [c.size] ++ c.toList) []

def rStore : R CategoryStore := do
  let mut cats : Array (Array Nat) := #[]
  for _ in [0:5] do
    let n ← nat
    let mut c : Array Nat := #[]
    for _ in [0:n] do
      c := c.push (← nat)
    cats := cats.push c
  pure { categories := cats }

/-- One case: read the heap and the arguments, run the action, write the heap and the results. -/
def wc {α β : Type} (args : R α) (act : α → WM β) (enc : β → List Nat) : Case := do
  let w ← readWorld
  let a ← args
  let (b, w') := Id.run ((act a).run w)
  pure (writeWorld w' ++ enc b)

def noEnc (_ : Unit) : List Nat := []

def u32 : R UInt32 := do pure (← word).toUInt32

def itemSetter (act : Nat → UInt32 → WM Unit) : Case :=
  wc (do let i ← nat; let v ← u32; pure (i, v))
    (fun (i, v) => act i v) noEnc

def oSS (s : HmsSoundSource) : List Nat :=
  [0, s.volume.bits, s.pitch.bits, s.pan.bits, bn s.playing]

def pairIn : R CollisionGroupPair := do
  let ga ← u32
  let gb ← u32
  let sol ← bool
  let ca ← bool
  let cb ← bool
  pure ⟨ga, gb, sol, ca, cb⟩

def oSide : CollisionContactSide → List Nat
  | .groupA => [0]
  | .groupB => [1]

def table : String → Option Case
  -- Items
  | "ICTOR" => some (wc (pure ()) (fun _ => pure CHmsItem.ctor) oItem)
  | "IDTOR" => some (wc nat (fun i => CHmsItem.dtor i) noEnc)
  | "ICALLBACKSET" => some (wc (do let i ← nat; let t ← nat; let c ← rOpt; pure (i, t, c))
      (fun (i, t, c) => CHmsItem.callbackSet i t c) noEnc)
  | "ICALLBACKGET" => some (wc (do let i ← nat; let t ← nat; pure (i, t))
      (fun (i, t) => CHmsItem.callbackGet i t) oOpt)
  | "IRUNCOMPUTE" => some (wc (do let i ← nat; let dt ← f32; pure (i, dt))
      (fun (i, dt) => CHmsItem.runComputeForces i dt) noEnc)
  | "IRUNAFTER" => some (wc nat (fun i => CHmsItem.runAfterContacts i) noEnc)
  | "IWANTSABSORB" => some (wc nat (fun i => CHmsItem.wantsAbsorbContactCallback i) (fun b => [bn b]))
  | "IRUNABSORB" => some (wc (do let i ← nat; let c ← rOpt; pure (i, c))
      (fun (i, c) => CHmsItem.runAbsorbContactCallback i c) (fun b => [bn b]))
  | "ISETCONTACT" => some (itemSetter CHmsItem.setContactInterest)
  | "ISETCOLLSTATIC" => some (itemSetter CHmsItem.setIsCollisionStatic)
  | "ISETKINEMATIC" => some (itemSetter CHmsItem.setIsKinematicOnly)
  | "ISETFORCEPOINT" => some (itemSetter CHmsItem.setIsForcePointDynamicCollisionResponse)
  | "ISETVISIONSTATIC" => some (itemSetter CHmsItem.setIsVisionStatic)
  | "ISETSHADOWFAKE" => some (itemSetter CHmsItem.setShadowFakeEnable)
  | "ISETLENSFLARE" => some (itemSetter CHmsItem.setLightLensFlareEnable)
  | "ISETOCCLUDER" => some (itemSetter CHmsItem.setOccluderForLightMap)
  | "ISETDYNTYPE" => some (itemSetter CHmsItem.setDynamicType)
  | "ISETBACKGROUND" => some (itemSetter CHmsItem.setIsBackground)
  | "ISETLIGHTEMITTER" => some (itemSetter CHmsItem.setLightEmitter)
  | "IVISIBLEID" => some (itemSetter CHmsItem.visibleIdSet)
  | "ISETSHADOWCASTER" => some (wc (do let i ← nat; let m ← nat; pure (i, m.toUInt64))
      (fun (i, m) => CHmsItem.setShadowCasterGroupMask i m) noEnc)
  | "ISETSHADOWRECV" => some (wc (do let i ← nat; let m ← nat; pure (i, m.toUInt64))
      (fun (i, m) => CHmsItem.setShadowReceiverGroupMask i m) noEnc)
  | "ISETCOUNTSHADOW" => some (wc (do let i ← nat; let c ← word; let e ← u32; pure (i, c.toUInt8, e))
      (fun (i, c, e) => CHmsItem.setCountShadowTexCasted i c e) noEnc)
  | "ISETCOLLGROUP" => some (itemSetter CHmsItem.setCollisionGroup)
  | "IGETCORPUSCAT" => some (wc nat (fun i => CHmsItem.getCorpusCat i) (fun c => [c.rank]))
  | "IUPDATECAT" => some (wc nat (fun i => CHmsItem.updateCorpusCat i) noEnc)
  | "ISETSOLID" => some (wc (do let i ← nat; let s ← rOpt; pure (i, s))
      (fun (i, s) => CHmsItem.setSolid i s) noEnc)
  | "ISOLID" => some (wc nat (fun i => CHmsItem.solid i) oOpt)
  | "IREFRESHSOLID" => some (wc nat (fun i => CHmsItem.refreshCorpusesFromSolid i) noEnc)
  | "ICORPUSAT" => some (wc (do let i ← nat; let k ← nat; pure (i, k))
      (fun (i, k) => CHmsItem.corpusAt i k) (fun c => [c]))
  | "ICORPUSCOUNT" => some (wc nat (fun i => CHmsItem.corpusCount i) (fun n => [n]))
  | "IHASPORTALS" => some (wc nat (fun i => CHmsItem.hasPortals i) (fun b => [bn b]))
  | "IGETCORPUS" => some (wc (do let i ← nat; let z ← rOpt; pure (i, z))
      (fun (i, z) => CHmsItem.corpusOf i z) oOpt)
  | "IGETCORPUSINDEX" => some (wc (do let i ← nat; let z ← rOpt; pure (i, z))
      (fun (i, z) => CHmsItem.getCorpusIndex i z) oOpt)
  | "ISETLOCATION" => some (wc (do let i ← nat; let l ← iso4; let z ← rOpt; pure (i, l, z))
      (fun (i, l, z) => CHmsItem.setLocation i l z) noEnc)
  | "IGETZONE" => some (wc (do let i ← nat; let k ← nat; pure (i, k))
      (fun (i, k) => CHmsItem.zoneOfCorpusAt i k) oOpt)
  | "IGETLINEAR" => some (wc nat (fun i => CHmsItem.getLinearSpeed i) oV)
  | "IGETANGULAR" => some (wc nat (fun i => CHmsItem.getAngularSpeed i) oV)
  | "IGETFORCE" => some (wc nat (fun i => CHmsItem.getForce i) oV)
  | "ISETLINEAR" => some (wc (do let i ← nat; let v ← vec3; pure (i, v))
      (fun (i, v) => CHmsItem.setLinearSpeed i v) noEnc)
  | "ISETANGULAR" => some (wc (do let i ← nat; let v ← vec3; pure (i, v))
      (fun (i, v) => CHmsItem.setAngularSpeed i v) noEnc)
  | "ISETFORCE" => some (wc (do let i ← nat; let v ← vec3; pure (i, v))
      (fun (i, v) => CHmsItem.setForce i v) noEnc)
  | "ISETTORQUE" => some (wc (do let i ← nat; let v ← vec3; pure (i, v))
      (fun (i, v) => CHmsItem.setTorque i v) noEnc)
  | "IADDFORCE" => some (wc (do let i ← nat; let v ← vec3; pure (i, v))
      (fun (i, v) => CHmsItem.addForce i v) noEnc)
  | "IADDTORQUE" => some (wc (do let i ← nat; let v ← vec3; pure (i, v))
      (fun (i, v) => CHmsItem.addTorque i v) noEnc)
  | "IADDFORCEPT" => some (wc (do let i ← nat; let f ← vec3; let p ← vec3; pure (i, f, p))
      (fun (i, f, p) => CHmsItem.addForceAtPoint i f p) noEnc)
  | "IADDIMPULSEPT" => some (wc (do let i ← nat; let f ← vec3; let p ← vec3; pure (i, f, p))
      (fun (i, f, p) => CHmsItem.addImpulseAtPoint i f p) noEnc)
  | "IADDIMPULSE" => some (wc (do let i ← nat; let v ← vec3; pure (i, v))
      (fun (i, v) => CHmsItem.addImpulse i v) noEnc)
  | "ISETPROPS" => some (wc (do let i ← nat; let p ← rProps; pure (i, p))
      (fun (i, p) => CHmsItem.setProperties i p) noEnc)
  | "IGETPROPS" => some (wc nat (fun i => CHmsItem.getProperties i) oProps)
  | "IAPPLYDEFAULTS" => some (wc nat (fun i => CHmsItem.applyBlockMobilDefaults i) noEnc)
  | "ISETOWNER" => some (wc (do let i ← nat; let o ← rOpt; pure (i, o))
      (fun (i, o) => CHmsItem.setSceneMobilOwner i o) noEnc)
  | "IGETOWNER" => some (wc nat (fun i => CHmsItem.sceneMobilOwner i) oOpt)
  | "IADDCORPUS" => some (wc (do let i ← nat; let c ← rOpt; pure (i, c))
      (fun (i, c) => CHmsItem.addCorpus i c) noEnc)
  | "IREMOVECORPUS" => some (wc (do let i ← nat; let c ← rOpt; pure (i, c))
      (fun (i, c) => CHmsItem.removeCorpus i c) noEnc)
  | "IZOMBIE" => some (wc nat (fun i => CHmsItem.isZombieCorpus i) (fun b => [bn b]))
  | "ICOLLRESP" => some (wc nat (fun i => CHmsItem.collisionGroupForCollisionResponse i) (fun v => [v.toNat]))
  | "ICONTACTRESP" => some (wc nat (fun i => CHmsItem.contactInterestForCollisionResponse i) (fun v => [v.toNat]))
  | "IREQLOCAL" => some (wc nat (fun i => CHmsItem.requestsLocalContactPayloadForCollisionResponse i) (fun b => [bn b]))
  | "IFIRSTDYNA" => some (wc nat (fun i => CHmsItem.firstDyna i)
      (fun d => match d with
        | none => [0]
        | some x => 1 :: oDyna x))
  -- Corpus
  | "CSETLOC" => some (wc (do let c ← nat; let l ← iso4; pure (c, l))
      (fun (c, l) => CHmsCorpus.setLocation c l) noEnc)
  | "CSETTRANS" => some (wc (do let c ← nat; let v ← vec3; pure (c, v))
      (fun (c, v) => CHmsCorpus.setTranslation c v) noEnc)
  | "CROTATE" => some (wc (do let c ← nat; let m ← mat3; pure (c, m))
      (fun (c, m) => CHmsCorpus.rotateOf c m) noEnc)
  | "CREFRESH" => some (wc nat (fun c => CHmsCorpus.refreshFromSolid c) noEnc)
  | "COWNER" => some (wc (do let c ← nat; let dt ← f32; pure (c, dt))
      (fun (c, dt) => CHmsCorpus.computeOwnerForces c dt) noEnc)
  | "CEXCL" => some (wc nat (fun c => CHmsCorpus.isExcludedFromInitialForcePass c) (fun b => [bn b]))
  | "CNOTIFY" => some (wc nat (fun c => CHmsCorpus.notifyOwnerAfterContacts c) noEnc)
  | "CDETACH" => some (wc nat (fun c => CHmsCorpus.detachFromWorld c) noEnc)
  | "CWATER" => some (wc (do
        let c ← nat
        let root ← bool
        let n ← nat
        let mut cands : List CHmsCorpus.WaterCandidate := []
        for _ in [0:n] do
          let sp ← bool
          let tp ← bool
          let vp ← bool
          let flags ← u32
          let bm ← bool
          let iso ← iso4
          let by_ ← f32
          cands := cands ++ [⟨sp, tp, vp, flags, bm, iso, by_⟩]
        let plane ← vec4
        pure (c, root, cands, plane))
      (fun (c, root, cands, plane) => CHmsCorpus.waterGetPlaneEqInZone c root cands plane)
      (fun (r, p) => [bn r] ++ oV4 p))
  | "CZWATER" => some (wc (do
        let c ← nat
        let root ← bool
        let n ← nat
        let mut cands : List CHmsCorpus.WaterCandidate := []
        for _ in [0:n] do
          let sp ← bool
          let tp ← bool
          let vp ← bool
          let flags ← u32
          let bm ← bool
          let iso ← iso4
          let by_ ← f32
          cands := cands ++ [⟨sp, tp, vp, flags, bm, iso, by_⟩]
        pure (c, root, cands))
      (fun (c, root, cands) => CHmsCorpus.zoneUpdateWaterHeights c root cands) noEnc)
  -- Zones
  | "ZRESET" => some (wc (do let z ← nat; let l ← f32; let a ← f32; pure (z, l, a))
      (fun (z, l, a) => CHmsZoneDynamic.resetForceFields z l a) noEnc)
  | "ZCOMPUTE" => some (wc (do let z ← nat; let c ← nat; let dt ← f32; pure (z, c, dt))
      (fun (z, c, dt) => CHmsZoneDynamic.computeCorpusForces z c dt) noEnc)
  -- Force fields
  | "FCTOR_BASE" => some (wc (pure ()) (fun _ => pure CHmsForceField.ctorBase) oField)
  | "FCTOR_UNI" => some (wc (pure ()) (fun _ => pure CHmsForceField.ctorUniform) oField)
  | "FCTOR_BALL" => some (wc (pure ()) (fun _ => pure CHmsForceField.ctorBall) oField)
  | "FSETZONE" => some (wc (do let f ← nat; let z ← rOpt; let l ← iso4; pure (f, z, l))
      (fun (f, z, _) => CHmsForceField.setZone f z) noEnc)
  | "FOWNER" => some (wc nat (fun f => CHmsForceField.owningZone f) oOpt)
  | "FDTOR" => some (wc nat (fun f => CHmsForceField.dtor f) noEnc)
  | "FGETVALUE" => some (wc (do let f ← nat; let p ← vec3; pure (f, p))
      (fun (f, p) => CHmsForceField.getValue f p)
      (fun o => match o with
        | none => [0]
        | some v => [1] ++ oV v))
  | "FUNICONFIG" => some (wc (do let f ← nat; let hv ← bool; let v ← vec3; pure (f, hv, v))
      (fun (f, hv, v) => CHmsForceField.uniformConfigure f hv v) noEnc)
  | "FBALLCONFIG" => some (wc (do let f ← nat; let c ← vec3; let r ← f32; let s ← f32; pure (f, c, r, s))
      (fun (f, c, r, s) => CHmsForceField.ballConfigure f c r s) noEnc)
  | "FBALLBOUNDS" => some (wc nat (fun f => CHmsForceField.ballComputeBoundingBoxOf f) noEnc)
  -- Corpus category registry
  | "RCLEAR" => some (wc rStore (fun s => pure (CHmsCorpusCategoryStore.clear s)) oStore)
  | "RCHANGE" => some (wc (do let s ← rStore; let c ← nat; let i ← nat; let t ← nat; pure (s, c, i, t))
      (fun (s, c, i, t) => pure (CHmsCorpusCategoryStore.changeCategory s ⟨c, i⟩ t))
      (fun (s', m) => oStore s' ++ [m.category, m.index]))
  | "RADD" => some (wc (do let s ← rStore; let c ← nat; let k ← nat; pure (s, c, k))
      (fun (s, c, k) => pure (CHmsCorpusCategoryStore.add s c k))
      (fun (s', m) => oStore s' ++ [m.category, m.index]))
  | "RFIND" => some (wc (do let s ← rStore; let c ← nat; pure (s, c))
      (fun (s, c) => pure (CHmsCorpusCategoryStore.find s c))
      (fun o => match o with
        | none => [0]
        | some m => [1, m.category, m.index]))
  | "RREMOVE" => some (wc (do let s ← rStore; let c ← nat; pure (s, c))
      (fun (s, c) => pure (CHmsCorpusCategoryStore.remove s c))
      (fun (s', b) => oStore s' ++ [bn b]))
  | "RFIRST" => some (wc rStore (fun s => pure (CHmsCorpusCategoryStore.firstOrNull s)) oOpt)
  | "RCORPUSID" => some (wc u32 (fun v => pure (HmsCorpusId.fromValue v, HmsCorpusId.fromRegistrationOrder v))
      (fun (id, reg) => [id.value.toNat, bn id.isAssigned, reg.value.toNat]))
  -- Sound source
  | "PCTOR" => some (wc (pure ()) (fun _ => pure HmsSoundSource.ctor) oSS)
  | "PRESET" => some (wc (do let v ← f32; let p ← f32; let n ← f32; let b ← bool; pure (v, p, n, b))
      (fun (v, p, n, b) => pure (HmsSoundSource.resetSoundParams { volume := v, pitch := p, pan := n, playing := b }))
      oSS)
  -- Collision group pairs
  | "PHANDLER" => some (wc (do let p ← pairIn; let s ← nat; pure (p, s))
      (fun (p, s) => pure (p.contactHandlerEnabledForResponse (if s == 0 then .groupA else .groupB)))
      (fun b => [bn b]))
  | "PSIDE" => some (wc (do let p ← pairIn; let g ← u32; pure (p, g))
      (fun (p, g) => pure (p.contactSideForCollisionResponse g))
      oSide)
  | "POPP" => some (wc nat (fun s => pure (CollisionGroupPair.oppositeContactSideForCollisionResponse
      (if s == 0 then .groupA else .groupB))) oSide)
  | _ => none

end Dyna2Harness

open Dyna2Harness in
def main (args : List String) : IO UInt32 :=
  Harness.runFile (args.headD "harness/dyna2_vectors.txt") table
