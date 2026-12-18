/-
  Conversions and libm-style helpers used by the engine (exactly as C/C++
  defines them on IEEE-754 binary32/binary64).
-/
import Core.Float.Basic

namespace Forever
namespace Fp
variable {f g : Fmt}

/-- Convert between formats: exact when widening, rounded when narrowing. -/
def convert (g : Fmt) (x : Fp f) : Fp g :=
  if x.isNaN then
    -- SSE cvtss2sd / cvtsd2ss: keep the sign, align the payload to the top of the
    -- target fraction (shift left when widening, truncate when narrowing), set quiet.
    let fs := fracBits f
    let gs := fracBits g
    let payload := if gs ≥ fs then x.fracField * 2 ^ (gs - fs) else x.fracField / 2 ^ (fs - gs)
    let q := 2 ^ (gs - 1)
    let payload := if payload / q % 2 == 1 then payload else payload + q
    let base : Fp g := ⟨(expMax g) * 2 ^ gs + payload⟩
    if x.signBit then base.neg else base
  else if x.isInf then inf g x.signBit
  else if x.isZero then zero g x.signBit
  else roundScaled g x.signBit x.sigNat 1 x.unitExp

/-- `static_cast<double>(float)`. -/
def toB64 (x : B32) : B64 := convert fmt64 x
/-- Rounded `static_cast<float>(double)` (correct RNE conversion). -/
def toB32 (x : B64) : B32 := convert fmt32 x

/-- Round an integer to the format (`static_cast<double>(int)` etc.). -/
def ofInt (f : Fmt) (i : Int) : Fp f :=
  if i == 0 then zero f false else roundScaled f (decide (i < 0)) i.natAbs 1 0

/-- Truncation toward zero to an integer, for finite values
    (`static_cast<int64_t>` / `<int>` / `<uint64_t>` within range). -/
def truncInt (x : Fp f) : Int :=
  if !x.isFinite then 0
  else
    let e := x.unitExp
    let m : Nat := if 0 ≤ e then x.sigNat <<< e.toNat else x.sigNat >>> (-e).toNat
    if x.signBit then -(m : Int) else m

/-- `std::trunc`. -/
def trunc (x : Fp f) : Fp f :=
  if !x.isFinite || x.isZero then x
  else
    let t := x.truncInt
    if t == 0 then zero f x.signBit else ofInt f t

/-- `std::ldexp(x, e)`: exact scaling, rounded once (overflow/underflow per RNE). -/
def ldexp (x : Fp f) (e : Int) : Fp f :=
  if !x.isFinite || x.isZero then x
  else roundScaled f x.signBit x.sigNat 1 (x.unitExp + e)

/-- `std::frexp(x)` for finite nonzero x: (m, e) with x = m·2^e, 0.5 ≤ |m| < 1. -/
def frexp (x : Fp f) : Fp f × Int :=
  if !x.isFinite || x.isZero then (x, 0)
  else
    let n := x.sigNat
    let e := x.unitExp + (Nat.log2 n : Int) + 1
    (ldexp x (-e), e)

/-- `std::fmod(x, y)`: exact remainder with the sign of `x` (always representable). -/
def fmod (x y : Fp f) : Fp f :=
  if x.isNaN || y.isNaN || x.isInf || y.isZero then defaultNaN f
  else if y.isInf || x.isZero then x
  else
    -- |x| mod |y| at the common exponent; the remainder takes the sign of `x`
    let ex := x.unitExp
    let ey := y.unitExp
    let e := min ex ey
    let r := (x.sigNat <<< (ex - e).toNat) % (y.sigNat <<< (ey - e).toNat)
    if r == 0 then zero f x.signBit else roundScaled f x.signBit r 1 e

end Fp
end Forever
