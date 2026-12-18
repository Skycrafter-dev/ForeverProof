import Core.Engine.Binary32Math
open Forever Engine

def hex (s : String) : Nat :=
  s.toList.foldl (fun acc c =>
    let v := if c.isDigit then c.toNat - '0'.toNat else (c.toLower.toNat - 'a'.toNat + 10)
    acc * 16 + v) 0

def main (args : List String) : IO UInt32 := do
  let path := args.headD "harness/b32math_vectors.txt"
  let lines ← IO.FS.lines path
  let mut counts : Std.HashMap String (Nat × Nat) := {}
  for line in lines do
    match line.splitOn " " with
    | [name, a, b, r] =>
      let x : B32 := ⟨hex a⟩
      let y : B32 := ⟨hex b⟩
      let got : B32 := match name with
        | "sqrt" => ciSqrt false x
        | "sqrtn" => ciSqrt true x
        | "exp" => ciExp x
        | "sin" => ciSin x
        | "cos" => ciCos x
        | "tan" => ciTan x
        | "atan2" => ciAtan2 x y
        | "acos" => ciAcos false x
        | "asin" => ciAsin false x
        | _ => fromDouble ⟨hex a⟩
      let ok := got.bits == hex r
      let (c, f) := counts.getD name (0, 0)
      if !ok && f < 3 then IO.println s!"MISMATCH {line} model={got.bits}"
      counts := counts.insert name (c + 1, f + (if ok then 0 else 1))
    | _ => pure ()
  let mut total := 0
  for (k, (c, f)) in counts.toList do
    IO.println s!"{k}: {c} vectors, {f} mismatches"
    total := total + f
  return (if total == 0 then 0 else 1)
