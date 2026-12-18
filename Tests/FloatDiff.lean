import Core.Float.Convert
open Forever

def nextRand (s : UInt64) : UInt64 :=
  let s := s ^^^ (s >>> 12)
  let s := s ^^^ (s <<< 25)
  s ^^^ (s >>> 27)

def gen32 (r : UInt64) : UInt32 :=
  let raw : UInt32 := (r >>> 32).toUInt32
  match (r % 8).toNat with
  | 0 => raw &&& 0x807FFFFF
  | 1 => (raw &&& 0x80FFFFFF) ||| 0x7E000000
  | 2 => (raw &&& 0x81FFFFFF) ||| 0x3F000000
  | 3 => (raw &&& 0x803FFFFF) ||| 0x3F800000
  | _ => raw

def gen64 (r : UInt64) : UInt64 :=
  match (r % 8).toNat with
  | 0 => r &&& 0x800FFFFFFFFFFFFF
  | 1 => (r &&& 0x801FFFFFFFFFFFFF) ||| 0x7FC0000000000000
  | 2 => (r &&& 0x803FFFFFFFFFFFFF) ||| 0x3FE0000000000000
  | 3 => (r &&& 0x8001FFFFFFFFFFFF) ||| 0x3FF0000000000000
  | _ => r * 0x9E3779B97F4A7C15

def ops : List String := ["add", "sub", "mul", "div", "sqrt"]

def hw32 (op : String) (a b : UInt32) : Nat :=
  let x := Float32.ofBits a; let y := Float32.ofBits b
  (match op with
   | "add" => x + y | "sub" => x - y | "mul" => x * y | "div" => x / y
   | _ => Float32.sqrt x).toBits.toNat

def hw64 (op : String) (a b : UInt64) : Nat :=
  let x := Float.ofBits a; let y := Float.ofBits b
  (match op with
   | "add" => x + y | "sub" => x - y | "mul" => x * y | "div" => x / y
   | _ => Float.sqrt x).toBits.toNat

def model {f : Fmt} (op : String) (x y : Fp f) : Fp f :=
  match op with
  | "add" => x + y | "sub" => x - y | "mul" => x * y | "div" => x / y
  | _ => Fp.sqrt x

/-- Note: Lean's runtime canonicalizes NaN results, so NaN encodings are only checked
    for NaN-ness here; exact SSE NaN bits are checked by `arithvectors` (C++ oracle). -/
def main (args : List String) : IO UInt32 := do
  let n := (args.headD "200000").toNat!
  let mut s : UInt64 := 0x9E3779B97F4A7C15
  let mut fails := 0
  for op in ops do
    let mut f32 := 0
    let mut f64 := 0
    for i in [0:n] do
      s := nextRand s; let a := gen32 s
      s := nextRand s; let b0 := gen32 s
      let b := if i % 3 == 0 then (b0 &&& 0x807FFFFF) ||| (a &&& 0x7F800000) else b0
      let h := hw32 op a b
      let m : B32 := model op ⟨a.toNat⟩ ⟨b.toNat⟩
      let hN := (Fp.isNaN (⟨h⟩ : B32))
      if !(if hN then m.isNaN else m.bits == h) then f32 := f32 + 1
      s := nextRand s; let c := gen64 s
      s := nextRand s; let d0 := gen64 s
      let d := if i % 3 == 0 then (d0 &&& 0x800FFFFFFFFFFFFF) ||| (c &&& 0x7FF0000000000000) else d0
      let h64 := hw64 op c d
      let m64 : B64 := model op ⟨c.toNat⟩ ⟨d.toNat⟩
      let hN64 := (Fp.isNaN (⟨h64⟩ : B64))
      if !(if hN64 then m64.isNaN else m64.bits == h64) then
        f64 := f64 + 1
        if f64 ≤ 3 then IO.println s!"  b64 {op} {c} {d}: hw {h64} model {m64.bits}"
    IO.println s!"{op}: binary32 {n} cases {f32} mismatches; binary64 {n} cases {f64} mismatches"
    fails := fails + f32 + f64
  return (if fails == 0 then 0 else 1)
