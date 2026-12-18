/-
  Exact SSE arithmetic results, NaN encodings included (oracle: harness/arith_vectors.cpp).
-/
import Tests.Harness
open Forever Harness

def main (args : List String) : IO UInt32 := do
  let lines ← IO.FS.lines (args.headD "harness/arith_vectors.txt")
  let mut counts : Std.HashMap String (Nat × Nat) := {}
  for line in lines do
    match line.splitOn " " with
    | [k, op, a, b, r] =>
      let got : Nat :=
        if k == "f" then
          let x : B32 := ⟨hex a⟩; let y : B32 := ⟨hex b⟩
          (match op with
           | "add" => x + y | "sub" => x - y | "mul" => x * y | "div" => x / y
           | "sqrt" => Fp.sqrt x | _ => -x).bits
        else if k == "d" then
          let x : B64 := ⟨hex a⟩; let y : B64 := ⟨hex b⟩
          (match op with
           | "add" => x + y | "sub" => x - y | "mul" => x * y | "div" => x / y
           | _ => Fp.sqrt x).bits
        else if op == "f2d" then (Fp.toB64 (⟨hex a⟩ : B32)).bits
        else (Fp.toB32 (⟨hex a⟩ : B64)).bits
      let key := k ++ " " ++ op
      let (c, f) := counts.getD key (0, 0)
      let ok := got == hex r
      if !ok && f < 3 then IO.println s!"MISMATCH {line} model={String.ofList (Nat.toDigits 16 got)}"
      counts := counts.insert key (c + 1, f + (if ok then 0 else 1))
    | _ => pure ()
  let mut total := 0
  for (k, (c, f)) in counts.toList do
    IO.println s!"{k}: {c} vectors, {f} mismatches"
    total := total + f
  return (if total == 0 then 0 else 1)
