/-
  Shared helpers for differential tests: decode the harness's hex words into
  engine values and encode results back to words.
-/
import Core.Engine.Gm.Transform
open Forever Engine

namespace Harness

def hex (s : String) : Nat :=
  s.toList.foldl (fun acc c =>
    let v := if c.isDigit then c.toNat - '0'.toNat else (c.toLower.toNat - 'a'.toNat + 10)
    acc * 16 + v) 0

/-- Reader over the input words. -/
abbrev R := StateM (List Nat)
def word : R Nat := do
  let ws ← get
  match ws with
  | w :: rest => set rest; pure w
  | [] => pure 0
def f32 : R B32 := do pure ⟨← word⟩
def bool : R Bool := do pure ((← word) != 0)
def vec3 : R Vec3 := do pure ⟨← f32, ← f32, ← f32⟩
def vec4 : R Vec4 := do pure ⟨← f32, ← f32, ← f32, ← f32⟩
def quat : R Quat := do pure ⟨← f32, ← f32, ← f32, ← f32⟩
def mat3 : R Mat3 := do pure ⟨← vec3, ← vec3, ← vec3⟩
def iso4 : R Iso4 := do pure ⟨← mat3, ← vec3⟩
def spring : R Spring := do pure ⟨← f32, ← f32, ← f32, ← f32, ← f32⟩
/-- `GmAxis` (0 = X, 1 = Y, 2 = Z). -/
def axis : R Axis := do
  let n ← word
  pure (if n == 0 then Axis.X else if n == 1 then Axis.Y else Axis.Z)
def nat : R Nat := word
/-- Discard one decoded input (for `*this` of methods that overwrite it). -/
def skip {α : Type} (r : R α) : R Unit := do let _ ← r; pure ()

/-- Encoders for outputs. -/
def oF (x : B32) : List Nat := [x.bits]
def oB (b : Bool) : List Nat := [if b then 1 else 0]
def oV (v : Vec3) : List Nat := [v.x.bits, v.y.bits, v.z.bits]
def oV4 (v : Vec4) : List Nat := [v.x.bits, v.y.bits, v.z.bits, v.w.bits]
def oQ (q : Quat) : List Nat := [q.w.bits, q.x.bits, q.y.bits, q.z.bits]
def oM (m : Mat3) : List Nat := oV m.basisX ++ oV m.basisY ++ oV m.basisZ
def oI (t : Iso4) : List Nat := oM t.rotation ++ oV t.translation
def oS (s : Spring) : List Nat := [s.stiffness.bits, s.damping.bits, s.value.bits, s.target.bits, s.velocity.bits]

/-- A test case: decode inputs, compute the port, encode outputs. -/
abbrev Case := R (List Nat)

/-- Run every line of a vector file through a dispatch table. -/
def runFile (path : String) (table : String → Option Case) : IO UInt32 := do
  let lines ← IO.FS.lines path
  let mut counts : Std.HashMap String (Nat × Nat) := {}
  let mut unknown : Std.HashMap String Nat := {}
  for line in lines do
    match line.splitOn " ; " with
    | [lhs, rhs] =>
      let parts := (lhs.splitOn " ").filter (· ≠ "")
      let name := parts.headD ""
      let ins := (parts.drop 1).map hex
      let outs := ((rhs.splitOn " ").filter (· ≠ "")).map hex
      match table name with
      | none => unknown := unknown.insert name (unknown.getD name 0 + 1)
      | some c =>
        let got := (c.run ins).1
        let ok := got == outs
        let (k, f) := counts.getD name (0, 0)
        if !ok && f < 3 then IO.println s!"MISMATCH {line}\n   model: {got.map (fun n => String.ofList (Nat.toDigits 16 n))}"
        counts := counts.insert name (k + 1, f + (if ok then 0 else 1))
    | _ => pure ()
  let mut total := 0
  for (k, (c, f)) in counts.toList.toArray.qsort (fun a b => a.1 < b.1) do
    IO.println s!"{k}: {c} vectors, {f} mismatches"
    total := total + f
  for (k, c) in unknown.toList do
    IO.println s!"{k}: {c} vectors, NOT PORTED (no Lean case)"
    total := total + c
  return (if total == 0 then 0 else 1)

end Harness
