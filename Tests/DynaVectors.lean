/-
  Dynamics-core differential test: replays harness/dyna_vectors.txt
  (generated from ForeverValidator's dyna_core.cpp) through the Lean port.

  The C++ generator writes the object through `RuntimeClone`. Each case lists
  the sections it writes (see harness/dyna_vectors.cpp for the letters):
    P params, T tempState, W writeState, C currentState,
    M maxAngularSpeed + isDynamicActive + dynamicType, N pending replacements.
  Sections a case does not list are unread by the C++ function; the Lean side
  fills them with defaults, so a read of an unlisted field shows up as a mismatch.
-/
import Tests.Harness
import Core.Engine.Dynamics.DynaCore
open Forever Engine Harness

namespace DynaHarness

inductive Sec
  | P | T | W | C | M | N

def enumOf (n : Nat) : EDynamicType :=
  if n == 0 then .linearOnly else if n == 1 then .fullAngularDynamics else .frozen

def enumBits : EDynamicType → Nat
  | .linearOnly => 0
  | .fullAngularDynamics => 1
  | .frozen => 2

def pEnum : R EDynamicType := do pure (enumOf (← word))

def pOpt : R (Option B32) := do
  let flag ← word
  let v ← f32
  pure (if flag != 0 then some v else none)

def pParams : R HmsDynaParams := do
  let mass ← f32
  let body ← mat3
  let ld ← f32
  let ad ← f32
  let msd ← f32
  let fs ← f32
  let com ← vec3
  pure ⟨mass, body, ld, ad, msd, fs, com⟩

def pState : R HmsStateDyna := do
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

def pVecs : Nat → R (List Vec3)
  | 0 => pure []
  | n + 1 => do
    let v ← vec3
    let rest ← pVecs n
    pure (v :: rest)

def pPending : R (Array Vec3) := do
  let k ← word
  let vs ← pVecs k
  pure vs.toArray

/-- Reads one section into `d`, leaving the other fields as they are. -/
def readSec (d : HmsDyna) : Sec → R HmsDyna
  | .P => do let p ← pParams; pure { d with dynaParams := p }
  | .T => do let s ← pState; pure { d with tempState := s }
  | .W => do let s ← pState; pure { d with writeState := s }
  | .C => do let s ← pState; pure { d with currentState := s }
  | .M => do
    let o ← pOpt
    let a ← bool
    let t ← pEnum
    pure { d with maxAngularSpeed := o, isDynamicActive := a, dynamicType := t }
  | .N => do let n ← pPending; pure { d with pendingCollisionReplacements := n }

/-- Reads the listed sections in order; unlisted fields are defaults. -/
def readSecs (secs : List Sec) : R HmsDyna :=
  secs.foldlM readSec default

def readClone (secs : List Sec) : R HmsRuntimeClone := do
  let d ← readSecs secs
  pure ⟨d.maxAngularSpeed, d.dynaParams, d.tempState, d.writeState, d.currentState,
    d.pendingCollisionReplacements, d.isDynamicActive, d.dynamicType⟩

def oOpt : Option B32 → List Nat
  | some v => [1, v.bits]
  | none => [0, 0]

def oParams (p : HmsDynaParams) : List Nat :=
  oF p.mass ++ oM p.bodyInertiaLike ++ oF p.linearDampingScale ++ oF p.angularDampingScale ++
    oF p.maxStepDistance ++ oF p.forceScale ++ oV p.localCenterOfMass

def oState (s : HmsStateDyna) : List Nat :=
  oQ s.rotationQuat ++ oM s.rotation ++ oV s.position ++ oV s.linearSpeed ++
    oV s.linearCorrectionSpeed ++ oV s.angularSpeed ++ oV s.force ++ oV s.torque ++
    oM s.inverseInertiaWorld ++ oB s.tweakedLinearSpeedValid ++ oV s.tweakedLinearSpeed

def oPending (n : Array Vec3) : List Nat :=
  n.size :: n.toList.foldr (fun v acc => oV v ++ acc) []

/-- Output of the sections in order. -/
def outSecs (d : HmsDyna) (secs : List Sec) : List Nat :=
  secs.foldr (fun s acc =>
    (match s with
     | .P => oParams d.dynaParams
     | .T => oState d.tempState
     | .W => oState d.writeState
     | .C => oState d.currentState
     | .M => oOpt d.maxAngularSpeed ++ oB d.isDynamicActive ++ [enumBits d.dynamicType]
     | .N => oPending d.pendingCollisionReplacements) ++ acc) []

def outCloneSecs (c : HmsRuntimeClone) (secs : List Sec) : List Nat :=
  secs.foldr (fun s acc =>
    (match s with
     | .P => oParams c.dynaParams
     | .T => oState c.tempState
     | .W => oState c.writeState
     | .C => oState c.currentState
     | .M => oOpt c.maxAngularSpeed ++ oB c.isDynamicActive ++ [enumBits c.dynamicType]
     | .N => oPending c.pendingCollisionReplacements) ++ acc) []

def allSecs : List Sec := [.P, .T, .W, .C, .M, .N]

end DynaHarness

open DynaHarness

def table : String → Option Case
  | "HmsStateDyna.reset" => some do
    let s ← pState
    pure (oState s.reset)
  | "CHmsDyna.reset" => some do
    let d ← readSecs [.T, .W, .C, .M, .N]
    pure (outSecs d.reset [.T, .W, .C, .M, .N])
  | "CHmsDyna.inverseMass" => some do
    let d ← readSecs [.P]
    pure (oF d.inverseMass)
  | "CHmsDyna.usesFullAngularDynamics" => some do
    let d ← readSecs [.M]
    pure (oB d.usesFullAngularDynamics)
  | "CHmsDyna.usesAngularIntegration" => some do
    let d ← readSecs [.M]
    pure (oB d.usesAngularIntegration)
  | "CHmsDyna.isKinematicOrFrozen" => some do
    let d ← readSecs [.M]
    pure (oB d.isKinematicOrFrozen)
  | "CHmsDyna.activate" => some do
    let d ← readSecs [.M]
    pure (outSecs d.activate [.M])
  | "CHmsDyna.worldCenterOfMass" => some do
    let d ← readSecs [.P]
    let s ← pState
    pure (oV (d.worldCenterOfMass s))
  | "CHmsDyna.worldCenterOfMassForAddForceAtPoint" => some do
    let d ← readSecs [.P]
    let s ← pState
    pure (oV (d.worldCenterOfMassForAddForceAtPoint s))
  | "CHmsDyna.validateDynamicState" => some do
    let d ← readSecs [.C]
    pure (outSecs d.validateDynamicState [.W])
  | "CHmsDyna.copyStateToTemp" => some do
    let d ← readSecs [.C]
    pure (outSecs d.copyStateToTemp [.T])
  | "CHmsDyna.copyTempToState" => some do
    let d ← readSecs [.T]
    pure (outSecs d.copyTempToState [.W])
  | "CHmsDyna.setDynamicType" => some do
    let d ← readSecs [.M, .W, .C]
    let t ← pEnum
    pure (outSecs (d.setDynamicType t) [.M, .W, .C])
  | "CHmsDyna.setLocation" => some do
    let d ← readSecs [.P, .W, .C]
    let loc ← iso4
    pure (outSecs (d.setLocation loc) [.W, .C])
  | "CHmsDyna.setTranslation" => some do
    let d ← readSecs [.P, .W, .C]
    let t ← vec3
    pure (outSecs (d.setTranslation t) [.W, .C])
  | "CHmsDyna.rotateOf" => some do
    let d ← readSecs [.P, .W, .C]
    let m ← mat3
    pure (outSecs (d.rotateOf m) [.W, .C])
  | "CHmsDyna.applyReplacement" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.applyReplacement v) [.C])
  | "CHmsDyna.setForce" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.setForce v) [.C])
  | "CHmsDyna.setTorque" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.setTorque v) [.C])
  | "CHmsDyna.addForceAtPoint" => some do
    let d ← readSecs [.P, .C]
    let f ← vec3
    let p ← vec3
    pure (outSecs (d.addForceAtPoint f p) [.C])
  | "CHmsDyna.addForce" => some do
    let d ← readSecs [.C]
    let f ← vec3
    pure (outSecs (d.addForce f) [.C])
  | "CHmsDyna.getForce" => some do
    let d ← readSecs [.C]
    pure (oV d.getForce)
  | "CHmsDyna.addTorque" => some do
    let d ← readSecs [.C]
    let t ← vec3
    pure (outSecs (d.addTorque t) [.C])
  | "CHmsDyna.integrateStep" => some do
    let d ← readSecs [.P, .M]
    let src ← pState
    let dst ← pState
    let dt ← f32
    pure (oState (d.integrateStep src dst dt))
  | "CHmsDyna.doPreCollisionDynamic" => some do
    let d ← readSecs [.P, .M, .C, .N]
    let dt ← f32
    pure (outSecs (d.doPreCollisionDynamic dt) [.C, .N])
  | "CHmsDyna.addImpulseAtPoint" => some do
    let d ← readSecs [.P, .M, .C]
    let i ← vec3
    let p ← vec3
    pure (outSecs (d.addImpulseAtPoint i p) [.M, .C])
  | "CHmsDyna.addImpulse" => some do
    let d ← readSecs [.P, .M, .C]
    let i ← vec3
    pure (outSecs (d.addImpulse i) [.M, .C])
  | "CHmsDyna.getSpeed" => some do
    let d ← readSecs [.P, .M, .C]
    let p ← vec3
    pure (oV (d.getSpeed p))
  | "CHmsDyna.getLinearSpeed" => some do
    let d ← readSecs [.C]
    pure (oV d.getLinearSpeed)
  | "CHmsDyna.setLinearSpeed" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.setLinearSpeed v) [.C])
  | "CHmsDyna.getAngularSpeed" => some do
    let d ← readSecs [.C]
    pure (oV d.getAngularSpeed)
  | "CHmsDyna.setAngularSpeed" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.setAngularSpeed v) [.C])
  | "CHmsDyna.localDirectionToWorld" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (oV (d.localDirectionToWorld v))
  | "CHmsDyna.localPointToWorld" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (oV (d.localPointToWorld v))
  | "CHmsDyna.worldDirectionToLocal" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (oV (d.worldDirectionToLocal v))
  | "CHmsDyna.addLocalForceAtPoint" => some do
    let d ← readSecs [.P, .C]
    let lf ← vec3
    let lp ← vec3
    pure (outSecs (d.addLocalForceAtPoint lf lp) [.C])
  | "CHmsDyna.setLocalForce" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.setLocalForce v) [.C])
  | "CHmsDyna.addLocalForce" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.addLocalForce v) [.C])
  | "CHmsDyna.getLocalForce" => some do
    let d ← readSecs [.C]
    pure (oV d.getLocalForce)
  | "CHmsDyna.setLocalTorque" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.setLocalTorque v) [.C])
  | "CHmsDyna.addLocalTorque" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.addLocalTorque v) [.C])
  | "CHmsDyna.addLocalImpulseAtPoint" => some do
    let d ← readSecs [.P, .M, .C]
    let li ← vec3
    let lp ← vec3
    pure (outSecs (d.addLocalImpulseAtPoint li lp) [.M, .C])
  | "CHmsDyna.addLocalImpulse" => some do
    let d ← readSecs [.P, .M, .C]
    let li ← vec3
    pure (outSecs (d.addLocalImpulse li) [.M, .C])
  | "CHmsDyna.setLocalLinearSpeed" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.setLocalLinearSpeed v) [.C])
  | "CHmsDyna.getLocalLinearSpeed" => some do
    let d ← readSecs [.C]
    pure (oV d.getLocalLinearSpeed)
  | "CHmsDyna.setLocalAngularSpeed" => some do
    let d ← readSecs [.C]
    let v ← vec3
    pure (outSecs (d.setLocalAngularSpeed v) [.C])
  | "CHmsDyna.getLocalAngularSpeed" => some do
    let d ← readSecs [.C]
    pure (oV d.getLocalAngularSpeed)
  | "CHmsDyna.addReplacement" => some do
    let d ← readSecs [.M, .N]
    let v ← vec3
    pure (outSecs (d.addReplacement v) [.M, .N])
  | "CHmsDyna.clearCollisionReplacements" => some do
    let d ← readSecs [.N]
    pure (outSecs d.clearCollisionReplacements [.N])
  | "CHmsDyna.computeSynthetizedReplacement" => some do
    let d ← readSecs [.N]
    pure (oV d.computeSynthetizedReplacement)
  | "CHmsDyna.doPostCollisionDynamic" => some do
    let d ← readSecs [.C, .N]
    pure (outSecs d.doPostCollisionDynamic [.C])
  | "CHmsDyna.captureRuntimeClone" => some do
    let d ← readSecs allSecs
    pure (outCloneSecs d.captureRuntimeClone allSecs)
  | "CHmsDyna.captureRuntimeCloneInto" => some do
    let d ← readSecs allSecs
    pure (outCloneSecs d.captureRuntimeCloneInto allSecs)
  | "CHmsDyna.prepareRuntimeCloneRestore" => some do
    let c ← readClone allSecs
    pure (oB (HmsDyna.prepareRuntimeCloneRestore c))
  | "CHmsDyna.restoreRuntimeClone" => some do
    let c ← readClone allSecs
    pure (outSecs (HmsDyna.restoreRuntimeClone c) allSecs)
  -- ADD NEW CASES ABOVE THIS LINE
  | _ => none

def main (args : List String) : IO UInt32 :=
  Harness.runFile (args.headD "harness/dyna_vectors.txt") table
