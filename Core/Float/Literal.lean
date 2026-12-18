/-
  Decimal literals, rounded to a format exactly as a C++ compiler does
  (correctly rounded, round-to-nearest-even).
-/
import Core.Float.Convert

namespace Forever

/-- Exact rational value of a decimal literal such as `"6.07710050650619224932e-11"`. -/
def decimalToRat (s : String) : ℚ := Id.run do
  let cs := s.toList
  let mut neg := false
  let mut digits : Nat := 0
  let mut fracDigits : Nat := 0
  let mut inFrac := false
  let mut inExp := false
  let mut expNeg := false
  let mut ex : Nat := 0
  for c in cs do
    if inExp then
      if c == '-' then expNeg := true
      else if c == '+' then pure ()
      else ex := ex * 10 + (c.toNat - '0'.toNat)
    else if c == '-' then neg := true
    else if c == '.' then inFrac := true
    else if c == 'e' || c == 'E' then inExp := true
    else
      digits := digits * 10 + (c.toNat - '0'.toNat)
      if inFrac then fracDigits := fracDigits + 1
  let scale : Int := (if expNeg then -(ex : Int) else ex) - fracDigits
  let v : ℚ := (digits : ℚ) * (if 0 ≤ scale then (10 : ℚ) ^ scale.toNat
    else 1 / (10 : ℚ) ^ (-scale).toNat)
  return if neg then -v else v

/-- A `double` literal. -/
def dlit (s : String) : B64 := Fp.roundRat fmt64 (decimalToRat s)
/-- A `float` literal (`...f`). -/
def flit (s : String) : B32 := Fp.roundRat fmt32 (decimalToRat s)
/-- An exactly representable integer as a double. -/
def dint (n : Int) : B64 := Fp.ofInt fmt64 n

end Forever
