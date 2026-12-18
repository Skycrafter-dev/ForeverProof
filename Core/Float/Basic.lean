/-
  IEEE-754 binary floating point, generic over the format. Every operation is
  "round the exact result once, round-to-nearest-even": the exact result of
  `+ - * /` and `sqrt` on finite operands is a value `±(N / D) · 2^e` with
  natural numbers `N, D` (a dyadic for `+ - *`, a quotient for `/`), and
  `roundScaled` rounds it. Only integer arithmetic (shifts, small products) is
  used, so the definitions are also fast to execute. `toRat?` gives the exact
  rational value of a float, for statements and proofs.

  Instances: `B32` (binary32) and `B64` (binary64). Special values follow
  IEEE-754 as implemented by x86 SSE2.
-/
import Std

/-- The rationals (core `Rat`); Mathlib's `ℚ` notation without importing Mathlib. -/
notation "ℚ" => Rat

namespace Forever

/-- A binary interchange format: `p` significand bits (with the hidden bit),
    `ebits` exponent bits, `emax` the largest unbiased exponent (= bias). -/
structure Fmt where
  p : Nat
  ebits : Nat
  emax : Nat
  defaultNaNBits : Nat
  deriving DecidableEq, Repr

def fmt32 : Fmt := ⟨24, 8, 127, 0xFFC00000⟩
def fmt64 : Fmt := ⟨53, 11, 1023, 0xFFF8000000000000⟩

/-- A floating-point value of format `f`, given by its encoding. -/
structure Fp (f : Fmt) where
  bits : Nat
  deriving DecidableEq, Repr, Inhabited

abbrev B32 := Fp fmt32
abbrev B64 := Fp fmt64

namespace Fp
variable {f : Fmt}

@[inline] def fracBits (f : Fmt) : Nat := f.p - 1
@[inline] def expMax (f : Fmt) : Nat := (1 <<< f.ebits) - 1
/-- Unit exponent of subnormals, e.g. -149 for binary32. -/
@[inline] def minUnitExp (f : Fmt) : Int := 1 - (f.emax : Int) - (fracBits f : Int)
@[inline] def signMask (f : Fmt) : Nat := 1 <<< (f.ebits + fracBits f)

@[inline] def signBit (x : Fp f) : Bool := (x.bits >>> (f.ebits + fracBits f)) &&& 1 == 1
@[inline] def expField (x : Fp f) : Nat := (x.bits >>> fracBits f) &&& expMax f
@[inline] def fracField (x : Fp f) : Nat := x.bits &&& ((1 <<< fracBits f) - 1)

@[inline] def isNaN (x : Fp f) : Bool := x.expField == expMax f && x.fracField != 0
@[inline] def isInf (x : Fp f) : Bool := x.expField == expMax f && x.fracField == 0
@[inline] def isFinite (x : Fp f) : Bool := x.expField != expMax f
@[inline] def isZero (x : Fp f) : Bool := x.expField == 0 && x.fracField == 0

/-- Integer significand: a finite `x` is `±sigNat x · 2^(unitExp x)`. -/
@[inline] def sigNat (x : Fp f) : Nat :=
  if x.expField == 0 then x.fracField else x.fracField + (1 <<< fracBits f)

@[inline] def unitExp (x : Fp f) : Int :=
  if x.expField == 0 then minUnitExp f
  else (x.expField : Int) - (f.emax : Int) - (fracBits f : Int)

/-- `2^e` as a rational, for any integer `e`. -/
def pow2 (e : Int) : ℚ :=
  if 0 ≤ e then ((2 : ℚ) ^ e.toNat) else 1 / ((2 : ℚ) ^ (-e).toNat)

/-- Exact value of a finite float (`none` for infinities and NaNs). -/
def toRat? (x : Fp f) : Option ℚ :=
  if x.isFinite then
    let m : ℚ := (x.sigNat : ℚ) * pow2 x.unitExp
    some (if x.signBit then -m else m)
  else none

def zero (f : Fmt) (negative : Bool) : Fp f := ⟨if negative then signMask f else 0⟩
def inf (f : Fmt) (negative : Bool) : Fp f :=
  ⟨(if negative then signMask f else 0) + (expMax f <<< fracBits f)⟩
def defaultNaN (f : Fmt) : Fp f := ⟨f.defaultNaNBits⟩

def neg (x : Fp f) : Fp f :=
  ⟨if x.signBit then x.bits - signMask f else x.bits + signMask f⟩
def abs (x : Fp f) : Fp f := ⟨x.bits &&& (signMask f - 1)⟩
def copysign (x s : Fp f) : Fp f := if x.signBit == s.signBit then x else x.neg
/-- Quiet a NaN (set the top fraction bit). -/
def quiet (x : Fp f) : Fp f :=
  if (x.bits >>> (fracBits f - 1)) &&& 1 == 1 then x else ⟨x.bits + (1 <<< (fracBits f - 1))⟩

/-! ### Rounding -/

/-- Floor of log2 of a positive rational `n / d`. -/
def floorLog2 (n d : Nat) : Int :=
  let e0 : Int := (Nat.log2 n : Int) - (Nat.log2 d : Int)
  let ge : Bool :=
    if 0 ≤ e0 then decide (n ≥ d <<< e0.toNat) else decide (n <<< (-e0).toNat ≥ d)
  if ge then e0 else e0 - 1

/-- Nearest integer to `N / D`, ties to even. -/
def roundHalfEven (N D : Nat) : Nat :=
  let q := N / D
  let r := N % D
  if 2 * r > D then q + 1
  else if 2 * r == D then (if q % 2 == 0 then q else q + 1)
  else q

/-- Encode `±n * 2^qe` (rounded: `n ≤ 2^p`, `qe ≥ minUnitExp`); overflows to ∞. -/
def encode (f : Fmt) (negative : Bool) (n : Nat) (qe : Int) : Fp f :=
  let (n, qe) := if n == 1 <<< f.p then (1 <<< fracBits f, qe + 1) else (n, qe)
  let s := if negative then signMask f else 0
  if n < 1 <<< fracBits f then ⟨s + n⟩
  else
    let ef := qe + (f.emax : Int) + (fracBits f : Int)
    if ef ≥ (expMax f : Int) then inf f negative
    else ⟨s + (ef.toNat <<< fracBits f) + (n - (1 <<< fracBits f))⟩

/-- Round `±(N / D) · 2^e` (`N, D > 0`) to the format, round-to-nearest-even.
    `qe` is the unit exponent of the result: the value's leading-bit exponent
    minus the fraction width, but never below the subnormal unit. -/
def roundScaled (f : Fmt) (negative : Bool) (N D : Nat) (e : Int) : Fp f :=
  let qe : Int := max (floorLog2 N D + e - (fracBits f : Int)) (minUnitExp f)
  let s := e - qe
  let n := if 0 ≤ s then roundHalfEven (N <<< s.toNat) D else roundHalfEven N (D <<< (-s).toNat)
  if n == 0 then zero f negative else encode f negative n qe

/-- Round an exact rational, round-to-nearest-even. Exact zero gives `+0`. -/
def roundRat (f : Fmt) (q : ℚ) : Fp f :=
  if q == 0 then zero f false
  else roundScaled f (decide (q < 0)) q.num.natAbs q.den 0

/-! ### Arithmetic -/

def propagate (x y : Fp f) : Fp f := if x.isNaN then x.quiet else y.quiet

/-- Exact sum of two finite floats, rounded once. Shortcut: when the exponents are
    more than `p + 2` apart, the smaller operand is below a quarter of the larger
    one's unit in the last place (and the larger one is a nonzero normal), so the
    exact sum rounds back to the larger operand. -/
def add (x y : Fp f) : Fp f :=
  if x.isNaN || y.isNaN then propagate x y
  else if x.isInf && y.isInf then (if x.signBit == y.signBit then x else defaultNaN f)
  else if x.isInf then x
  else if y.isInf then y
  else
    let ex := x.unitExp
    let ey := y.unitExp
    if ex > ey + (f.p + 2 : Nat) then x
    else if ey > ex + (f.p + 2 : Nat) then y
    else
      let e := min ex ey
      let ax := x.sigNat <<< (ex - e).toNat
      let ay := y.sigNat <<< (ey - e).toNat
      let sx := x.signBit
      let sy := y.signBit
      let (neg, mag) : Bool × Nat :=
        if sx == sy then (sx, ax + ay)
        else if ax ≥ ay then (sx, ax - ay) else (sy, ay - ax)
      if mag == 0 then zero f (x.isZero && y.isZero && sx && sy)
      else roundScaled f neg mag 1 e

/-- `x - y`. NaN operands propagate unchanged (SSE `subss`/`subsd`): the
    NaN must not pass through the negation of `y`. -/
def sub (x y : Fp f) : Fp f :=
  if x.isNaN || y.isNaN then propagate x y else add x y.neg

def mul (x y : Fp f) : Fp f :=
  let sgn := x.signBit != y.signBit
  if x.isNaN || y.isNaN then propagate x y
  else if (x.isInf && y.isZero) || (x.isZero && y.isInf) then defaultNaN f
  else if x.isInf || y.isInf then inf f sgn
  else
    let m := x.sigNat * y.sigNat
    if m == 0 then zero f sgn else roundScaled f sgn m 1 (x.unitExp + y.unitExp)

def div (x y : Fp f) : Fp f :=
  let sgn := x.signBit != y.signBit
  if x.isNaN || y.isNaN then propagate x y
  else if (x.isInf && y.isInf) || (x.isZero && y.isZero) then defaultNaN f
  else if x.isInf then inf f sgn
  else if y.isInf then zero f sgn
  else if y.isZero then inf f sgn
  else if x.isZero then zero f sgn
  else roundScaled f sgn x.sigNat y.sigNat (x.unitExp - y.unitExp)

/-- Correctly rounded square root via integer sqrt and a sticky bit
    (a square root is never an exact rounding tie). -/
def sqrt (x : Fp f) : Fp f :=
  if x.isNaN then x.quiet
  else if x.isZero then x
  else if x.signBit then defaultNaN f
  else if x.isInf then x
  else
    let n0 := x.sigNat
    let k0 := x.unitExp
    let (n, k) : Nat × Int := if k0 % 2 == 0 then (n0, k0) else (2 * n0, k0 - 1)
    let P : Nat := f.p + 2
    let m := n <<< (2 * P)
    let s := Nat.sqrt m
    let sticky : Nat := if s * s == m then 0 else 1
    roundScaled f false (2 * s + sticky) 1 (k / 2 - (P : Int) - 1)

/-- Ordering key of a non-NaN value: IEEE order of finite values and infinities is
    the order of the sign-magnitude encodings (`+0` and `-0` both map to 0). -/
@[inline] def orderKey (x : Fp f) : Int :=
  let m : Int := (x.bits &&& (signMask f - 1) : Nat)
  if x.signBit then -m else m

/-- IEEE comparison (`none` when unordered). -/
def cmpRat (x y : Fp f) : Option Ordering :=
  if x.isNaN || y.isNaN then none else some (compare x.orderKey y.orderKey)

def lt (x y : Fp f) : Bool := x.cmpRat y == some .lt
def le (x y : Fp f) : Bool := x.cmpRat y == some .lt || x.cmpRat y == some .eq
def eq (x y : Fp f) : Bool := x.cmpRat y == some .eq
def gt (x y : Fp f) : Bool := lt y x
def ge (x y : Fp f) : Bool := le y x

/-- `==` on floats is IEEE equality, as in C++ (`+0 == -0`, NaN ≠ NaN).
    Compare encodings explicitly with `.bits` when that is what is meant. -/
instance (priority := high) : BEq (Fp f) := ⟨eq⟩

instance : Add (Fp f) := ⟨add⟩
instance : Sub (Fp f) := ⟨sub⟩
instance : Mul (Fp f) := ⟨mul⟩
instance : Div (Fp f) := ⟨div⟩
instance : Neg (Fp f) := ⟨neg⟩

end Fp
end Forever
