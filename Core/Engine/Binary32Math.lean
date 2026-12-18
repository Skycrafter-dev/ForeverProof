/-
  Port of ForeverValidator `src/engine/core/binary32_math.cpp`: the engine's
  deterministic transcendentals, evaluated in binary64 in the same operation
  order, then converted to binary32 with round-to-nearest-even.
-/
import Core.Float.Literal

namespace Forever
namespace Engine
open Fp

local infixl:65 " +. " => @Fp.add fmt64
local infixl:65 " -. " => @Fp.sub fmt64
local infixl:70 " *. " => @Fp.mul fmt64
local infixl:70 " /. " => @Fp.div fmt64

def kPi : B64 := dlit "3.14159265358979323846264338327950288"
def kHalfPi : B64 := dlit "1.57079632679489661923132169163975144"
def kQuarterPi : B64 := dlit "0.785398163397448309615660845819875721"
def kTwoOverPi : B64 := dlit "0.636619772367581343075535053490057448"
def kHalfPiHigh : B64 := dlit "1.570796326734125614166"
def kHalfPiLow : B64 := dlit "6.07710050650619224932e-11"
def kLog2E : B64 := dlit "1.44269504088896340735992468100189214"
def kLn2High : B64 := dlit "0.693147180559945286227"
def kLn2Low : B64 := dlit "2.31904681384629955842e-17"

def one : B64 := dint 1
/-- `1.0 / K` folded by the compiler (correctly rounded). -/
def inv (k : Int) : B64 := one /. dint k

/-- `std::numeric_limits<float>::quiet_NaN()`. -/
def quietNaN32 : B32 := ⟨0x7FC00000⟩

def powerOfTwo (e : Int) : B64 :=
  if e < -1022 then zero fmt64 false
  else if e > 1023 then inf fmt64 false
  else ldexp one e

def atanUnit (value : B64) : B64 := Id.run do
  let aroundOne := value.gt (dlit "0.4142135623730950488")
  let reduced := if aroundOne then (value -. one) /. (value +. one) else value
  let square := reduced *. reduced
  let mut power := reduced
  let mut result := reduced
  for termIndex in [1:25] do
    power := power *. square.neg
    result := result +. power /. dint (termIndex * 2 + 1)
  return if aroundOne then kQuarterPi +. result else result

def atan2d (y x : B64) : B64 :=
  let yNegative := y.signBit
  let xNegative := x.signBit
  let absY := y.abs
  let absX := x.abs
  if absY.isZero then
    (if xNegative then (if yNegative then kPi.neg else kPi) else y)
  else if absX.isZero then
    (if yNegative then kHalfPi.neg else kHalfPi)
  else
    let angle := if absY.le absX then atanUnit (absY /. absX) else kHalfPi -. atanUnit (absX /. absY)
    let angle := if xNegative then kPi -. angle else angle
    if yNegative then angle.neg else angle

def sinPolynomial (value : B64) : B64 :=
  let square := value *. value
  let c := (inv 121645100408832000).neg
  let c := inv 355687428096000 +. square *. c
  let c := (inv 1307674368000).neg +. square *. c
  let c := inv 6227020800 +. square *. c
  let c := (inv 39916800).neg +. square *. c
  let c := inv 362880 +. square *. c
  let c := (inv 5040).neg +. square *. c
  let c := inv 120 +. square *. c
  let c := (inv 6).neg +. square *. c
  value +. value *. square *. c

def cosPolynomial (value : B64) : B64 :=
  let square := value *. value
  let c := (inv 6402373705728000).neg
  let c := inv 20922789888000 +. square *. c
  let c := (inv 87178291200).neg +. square *. c
  let c := inv 479001600 +. square *. c
  let c := (inv 3628800).neg +. square *. c
  let c := inv 40320 +. square *. c
  let c := (inv 720).neg +. square *. c
  let c := inv 24 +. square *. c
  let c := (dlit "-0.5") +. square *. c
  one +. square *. c

/-- The 192 fractional bits of 2/π used by the large-angle reduction. -/
def twoOverPiFixed : Nat :=
  0xa2f9836e4e441529 * 2 ^ 128 + 0xfc2757d1f534ddc0 * 2 ^ 64 + 0xdb6295993c439041

def reduceLargeAngle (input : B32) : B64 × Nat := Id.run do
  let (_, binaryExponent) := frexp input.abs
  let exponent := binaryExponent - 1
  -- significand = frexp mantissa * 2^24, an exact 24-bit integer
  let significand : Nat := input.abs.sigNat * 2 ^ (24 - (Nat.log2 input.abs.sigNat + 1))
  let product := significand * twoOverPiFixed
  let bit (i : Int) : Bool := 0 ≤ i && i < 256 && product / 2 ^ i.toNat % 2 == 1
  let binaryPoint : Int := 215 - exponent
  let mut nearest : Nat := (if bit binaryPoint then 1 else 0) + (if bit (binaryPoint + 1) then 2 else 0)
  let halfwayBit := bit (binaryPoint - 1)
  let belowHalfway := product % 2 ^ (binaryPoint - 1).toNat != 0
  let roundUp := halfwayBit && (belowHalfway || nearest % 2 == 1)
  if roundUp then nearest := (nearest + 1) % 4
  let mut fraction := zero fmt64 false
  let mut weight := dlit "0.5"
  for offset in [1:65] do
    if bit (binaryPoint - offset) then fraction := fraction +. weight
    weight := weight *. dlit "0.5"
  if roundUp then fraction := fraction -. one
  if input.signBit then
    fraction := fraction.neg
    nearest := (4 - nearest) % 4
  return (fraction *. kHalfPi, nearest)

def reduceAngle (input : B32) : B64 × Nat :=
  if input.abs.gt (flit "1000000.0") then reduceLargeAngle input
  else
    let value := toB64 input
    let scaled := value *. kTwoOverPi
    let nearest : Int :=
      if scaled.ge (zero fmt64 false) then (scaled +. dlit "0.5").truncInt else (scaled -. dlit "0.5").truncInt
    let count := dint nearest
    ((value -. count *. kHalfPiHigh) -. count *. kHalfPiLow, (nearest % 4).toNat)

/-- `Binary32::FromDouble`: correctly rounded binary64 → binary32
    (NaN becomes the quiet NaN with the input's sign). -/
def fromDouble (x : B64) : B32 :=
  if x.isNaN then (if x.signBit then (⟨0xFFC00000⟩ : B32) else ⟨0x7FC00000⟩)
  else toB32 x

/-- `CIsqrt`; `native` mirrors `NativeSqrtScope` (SSE `sqrtss`). -/
def ciSqrt (native : Bool) (value : B32) : B32 :=
  if native && (value.bits ≤ 0x7f800000 || value.bits == 0x80000000) then Fp.sqrt value
  else fromDouble (Fp.sqrt (toB64 value))

def ciAtan2 (y x : B32) : B32 :=
  if x.isNaN || y.isNaN then quietNaN32 else fromDouble (atan2d (toB64 y) (toB64 x))

def ciAcos (native : Bool) (value : B32) : B32 :=
  if value.isNaN || value.lt (flit "-1.0") || value.gt (flit "1.0") then quietNaN32
  else
    let pf := Fp.add (flit "1.0") value
    let nf := Fp.sub (flit "1.0") value
    ciAtan2 (ciSqrt native (Fp.mul pf nf)) value

def ciAsin (native : Bool) (value : B32) : B32 :=
  if value.isNaN || value.lt (flit "-1.0") || value.gt (flit "1.0") then quietNaN32
  else
    let pf := Fp.add (flit "1.0") value
    let nf := Fp.sub (flit "1.0") value
    ciAtan2 value (ciSqrt native (Fp.mul pf nf))

def ciTan (value : B32) : B32 :=
  if !value.isFinite then quietNaN32
  else
    let (r, q) := reduceAngle value
    let sine := sinPolynomial r
    let cosine := cosPolynomial r
    fromDouble (if q % 2 == 0 then sine /. cosine else cosine.neg /. sine)

def ciExp (value : B32) : B32 :=
  if value.isNaN then value
  else if value.gt (flit "89.0") then inf fmt32 false
  else if value.lt (flit "-110.0") then zero fmt32 false
  else
    let input := toB64 value
    let scaled := input *. kLog2E
    let exponent : Int :=
      if scaled.ge (zero fmt64 false) then (scaled +. dlit "0.5").truncInt else (scaled -. dlit "0.5").truncInt
    let ed := dint exponent
    let reduced := (input -. ed *. kLn2High) -. ed *. kLn2Low
    let t := inv 355687428096000
    let t := inv 20922789888000 +. reduced *. t
    let t := inv 1307674368000 +. reduced *. t
    let t := inv 87178291200 +. reduced *. t
    let t := inv 6227020800 +. reduced *. t
    let t := inv 479001600 +. reduced *. t
    let t := inv 39916800 +. reduced *. t
    let t := inv 3628800 +. reduced *. t
    let t := inv 362880 +. reduced *. t
    let t := inv 40320 +. reduced *. t
    let t := inv 5040 +. reduced *. t
    let t := inv 720 +. reduced *. t
    let t := inv 120 +. reduced *. t
    let t := inv 24 +. reduced *. t
    let t := inv 6 +. reduced *. t
    let t := dlit "0.5" +. reduced *. t
    let polynomial := one +. reduced *. (one +. reduced *. t)
    fromDouble (polynomial *. powerOfTwo exponent)

def ciSin (value : B32) : B32 :=
  if !value.isFinite then quietNaN32
  else
    let (r, q) := reduceAngle value
    fromDouble (match q with
      | 0 => sinPolynomial r
      | 1 => cosPolynomial r
      | 2 => (sinPolynomial r).neg
      | _ => (cosPolynomial r).neg)

def ciCos (value : B32) : B32 :=
  if !value.isFinite then quietNaN32
  else
    let (r, q) := reduceAngle value
    fromDouble (match q with
      | 0 => cosPolynomial r
      | 1 => (sinPolynomial r).neg
      | 2 => (cosPolynomial r).neg
      | _ => sinPolynomial r)

def ciFmod (value modulus : B32) : B32 := fmod value modulus

end Engine
end Forever
