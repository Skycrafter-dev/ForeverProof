/-
  Port of ForeverValidator `engine/core/func_keys_real.cpp`: the real-valued key curve
  (`CFuncKeysReal`) used by every vehicle tuning curve.

  Index conventions: C++ `unsigned long` is 64-bit on the target, so indices are `UInt64`
  with wraparound. `InvalidEngineIndex` is `UINT32_MAX` widened to `unsigned long`.
  The curve storage is a value (the C++ holds it by reference): the port threads the
  mutated curve back to the caller where the C++ mutates it (`SetInterpolation`).
-/
import Core.Engine.Gm.Types

namespace Forever
namespace Engine

/-- `x - y` in binary32 with the SSE rule for NaN operands: a NaN operand is returned quieted,
    first operand first, with its sign unchanged. `Fp.sub` is `add x (neg y)`, which flips the
    sign of a NaN second operand, so the module subtracts through this helper. -/
def subF32 (x y : B32) : B32 :=
  if x.isNaN || y.isNaN then Fp.propagate x y else x - y

/-- `x - y` in binary64 with the SSE rule for NaN operands (see `subF32`). -/
def subF64 (x y : B64) : B64 :=
  if x.isNaN || y.isNaN then Fp.propagate x y else x - y

/-- `InvalidEngineIndex` (`static_cast<unsigned long>(UINT32_MAX)`). -/
def invalidEngineIndex : UInt64 := 4294967295

/-- `CFuncKeysReal::ERealInterp`. -/
inductive RealInterp | linear | constant
  deriving DecidableEq, Repr, Inhabited

/-- `CFuncKeysReal` storage: key positions, values and the interpolation mode. -/
structure FuncKeysReal where
  keyPositions : Array B32 := #[]
  values : Array B32 := #[]
  interpolation : RealInterp := .linear
  deriving Inhabited

namespace FuncKeysReal

/-- `KeyEpsilon = 1.0e-5f`. -/
def keyEpsilon : B32 := flit "1.0e-5"

/-- `LowerKeyBound(key) = Binary32::FromDouble(double(key) - double(KeyEpsilon))`. -/
def lowerKeyBound (key : B32) : B32 :=
  fromDouble (subF64 (Fp.toB64 key) (Fp.toB64 keyEpsilon))

/-- `UpperKeyBound(key) = Binary32::FromDouble(double(key) + double(KeyEpsilon))`. -/
def upperKeyBound (key : B32) : B32 :=
  fromDouble (Fp.toB64 key + Fp.toB64 keyEpsilon)

/-- `IsWithinKeyBounds(x, lower, upper)`. -/
def isWithinKeyBounds (x lower upper : B32) : Bool :=
  let lowerBound := lowerKeyBound lower
  let upperBound := upperKeyBound upper
  !x.isNaN && !lowerBound.isNaN && !upperBound.isNaN && x.ge lowerBound && x.le upperBound

def keyCount (c : FuncKeysReal) : UInt64 := c.keyPositions.size.toUInt64

/-- `XAt(index)`; the C++ indexes without a check, so callers keep `index < keyCount`. -/
def xAt (c : FuncKeysReal) (index : UInt64) : B32 := c.keyPositions[index.toNat]!

/-- `ValueAt(index)`. -/
def valueAt (c : FuncKeysReal) (index : UInt64) : B32 := c.values[index.toNat]!

/-- `CFuncKeys::GetBoundingIndices`: returns `(keyIndex, nextKeyIndex)`. -/
def getBoundingIndices (c : FuncKeysReal) (x : B32) (keyIndex : UInt64)
    (searchForward : Bool) : UInt64 × UInt64 := Id.run do
  let count := c.keyCount
  if count == 0 then
    return (invalidEngineIndex, invalidEngineIndex)
  if count == 1 || x.lt (lowerKeyBound (c.xAt 0)) then
    return (0, 0)
  if (upperKeyBound (c.xAt (count - 1))).lt x then
    return (count - 1, count - 1)
  if searchForward then
    let mut current : UInt64 := if keyIndex < count then keyIndex else 0
    for _ in [0:count.toNat + 1] do
      let next : UInt64 := if current + 1 < count then current + 1 else 0
      if isWithinKeyBounds x (c.xAt current) (c.xAt next) then
        return (current, next)
      current := next
    return (current, if current + 1 < count then current + 1 else 0)
  else
    let mut next : UInt64 := if keyIndex + 1 < count then keyIndex + 1 else 0
    for _ in [0:count.toNat + 1] do
      let current : UInt64 := if next == 0 then count - 1 else next - 1
      if isWithinKeyBounds x (c.xAt current) (c.xAt next) then
        return (current, next)
      next := current
    return (if next == 0 then count - 1 else next - 1, next)

/-- `CFuncKeys::GetPreviousKey`: the key whose segment contains `x` (`keyIndex` is the hint). -/
def getPreviousKey (c : FuncKeysReal) (x : B32) (keyIndex : UInt64) : UInt64 := Id.run do
  let count := c.keyCount
  if count == 0 then
    return invalidEngineIndex
  if count == 1 || x.lt (lowerKeyBound (c.xAt 0)) then
    return 0
  if (upperKeyBound (c.xAt (count - 1))).lt x then
    return count - 1
  let mut current : UInt64 := if keyIndex < count then keyIndex else 0
  for _ in [0:count.toNat + 1] do
    let next : UInt64 := if current + 1 < count then current + 1 else 0
    if isWithinKeyBounds x (c.xAt current) (c.xAt next) then
      return current
    current := next
  return current

/-- `CFuncKeys::ComputeBlendCoef`: returns `(ok, keyIndex, nextKeyIndex, blendCoef)`. -/
def computeBlendCoef (c : FuncKeysReal) (x : B32) (keyIndex : UInt64) (blendCoef : B32)
    (searchForward : Bool) : Bool × UInt64 × UInt64 × B32 :=
  let (ki, nki) := c.getBoundingIndices x keyIndex searchForward
  if ki == invalidEngineIndex then
    (false, ki, nki, blendCoef)
  else if ki == nki then
    (true, ki, nki, f0)
  else
    let x0 := c.xAt ki
    let span := subF32 (c.xAt nki) x0
    (true, ki, nki, if (Fp.abs span).ge keyEpsilon then subF32 x x0 / span else f0)

/-- `CFuncKeysReal::GetRealAt`: returns `(out, keyIndex, nextKeyIndex, blendCoef)`. The input
    `nextKeyIndex` is overwritten by the bounding search, so it does not influence the result. -/
def getRealAt (c : FuncKeysReal) (x : B32) (keyIndex _nextKeyIndex : UInt64) (blendCoef : B32)
    (interpolation : RealInterp) (searchForward : Bool) : B32 × UInt64 × UInt64 × B32 :=
  let (ok, ki, nki, bc) := c.computeBlendCoef x keyIndex blendCoef searchForward
  if !ok then
    (f0, ki, nki, bc)
  else if interpolation == .constant then
    (c.valueAt ki, ki, nki, bc)
  else
    let value0 := c.valueAt ki
    let value1 := c.valueAt nki
    ((subF32 f1 bc * value0 + bc * value1), ki, nki, bc)

/-- `CFuncKeysReal::GetValue(x, out, keyIndex)` and `GetValue(x, keyIndex*)`:
    evaluates with the stored interpolation, search forward; returns `(out, keyIndex)`. -/
def getValue (c : FuncKeysReal) (x : B32) (keyIndex : UInt64) : B32 × UInt64 :=
  let (out, ki, _, _) := c.getRealAt x keyIndex (keyIndex + 1) f0 c.interpolation true
  (out, ki)

/-- `CFuncKeysReal::SetInterpolation`. -/
def setInterpolation (c : FuncKeysReal) (interpolation : RealInterp) : FuncKeysReal :=
  { c with interpolation := interpolation }

end FuncKeysReal

end Engine
end Forever
