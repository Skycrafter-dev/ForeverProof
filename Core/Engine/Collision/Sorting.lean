/-
  Port of ForeverValidator `engine/physics/collision/collision_sorting.cpp`:
  `CHmsCollisionBuffer::SortForCollisionResponse`, a hand-written quicksort (median of three,
  insertion sort below 9 elements, explicit stack of 30 ranges). It is NOT `std::sort`, so the
  order of equal keys is fixed by this exact control flow and reproduced token for token.
  The comparator never returns 0: equal keys compare as "left after right".
-/
import Core.Engine.Collision.Buffer

namespace Forever
namespace Engine

namespace CollSort

/-- The `compareAt` lambda: compare the contacts at two positions of the current array. -/
def compareAt (arr : Array PhysCollision) (left right : Nat) : Int :=
  PhysCollision.compareForCollisionResponseSort arr[left]! arr[right]!

/-- The `swapAt` lambda (no-op when the positions are equal). -/
def swapAt (arr : Array PhysCollision) (left right : Nat) : Array PhysCollision :=
  if left != right then
    let a := arr[left]!
    let b := arr[right]!
    (arr.set! left b).set! right a
  else arr

/-- The `shortSort(low, high)` lambda: selection sort on [low, high] by descending comparison. -/
def shortSort (arr0 : Array PhysCollision) (low high0 : Nat) : Array PhysCollision := Id.run do
  let mut arr := arr0
  let mut high := high0
  while high > low do
    let mut selected := low
    for cursor in [low + 1:high + 1] do
      if compareAt arr cursor selected > 0 then
        selected := cursor
    arr := swapAt arr selected high
    high := high - 1
  return arr

/-- `CHmsCollisionBuffer::SortForCollisionResponse` on the contact array. -/
def sortForCollisionResponse (arr0 : Array PhysCollision) : Array PhysCollision := Id.run do
  if arr0.size < 2 then return arr0
  let mut arr := arr0
  let mut lowStack : Array Nat := #[]
  let mut highStack : Array Nat := #[]
  let mut low := 0
  let mut high := arr0.size - 1
  repeat
    let count := high - low + 1
    let mut popNext := true
    if count ≤ 8 then
      arr := shortSort arr low high
    else
      let mut middle := low + count / 2
      if compareAt arr low middle > 0 then arr := swapAt arr low middle
      if compareAt arr low high > 0 then arr := swapAt arr low high
      if compareAt arr middle high > 0 then arr := swapAt arr middle high
      let mut lowCursor := low
      let mut highCursor := high
      repeat
        if middle > lowCursor then
          lowCursor := lowCursor + 1
          while lowCursor < middle && compareAt arr lowCursor middle ≤ 0 do
            lowCursor := lowCursor + 1
        if middle ≤ lowCursor then
          lowCursor := lowCursor + 1
          while lowCursor ≤ high && compareAt arr lowCursor middle ≤ 0 do
            lowCursor := lowCursor + 1
        highCursor := highCursor - 1
        while highCursor > middle && compareAt arr highCursor middle > 0 do
          highCursor := highCursor - 1
        if highCursor < lowCursor then
          break
        arr := swapAt arr lowCursor highCursor
        if middle == highCursor then
          middle := lowCursor
        else if middle == lowCursor then
          middle := highCursor
      highCursor := highCursor + 1
      if middle < highCursor then
        highCursor := highCursor - 1
        while highCursor > middle && compareAt arr highCursor middle == 0 do
          highCursor := highCursor - 1
      if middle ≥ highCursor then
        highCursor := highCursor - 1
        while highCursor > low && compareAt arr highCursor middle == 0 do
          highCursor := highCursor - 1
      let leftSpan := highCursor - low
      let rightSpan := high - lowCursor
      if leftSpan ≥ rightSpan then
        if low < highCursor then
          lowStack := lowStack.push low
          highStack := highStack.push highCursor
        if lowCursor < high then
          low := lowCursor
          popNext := false
      else
        if lowCursor < high then
          lowStack := lowStack.push lowCursor
          highStack := highStack.push high
        if low < highCursor then
          high := highCursor
          popNext := false
    if popNext then
      if lowStack.isEmpty then
        break
      low := lowStack.back!
      high := highStack.back!
      lowStack := lowStack.pop
      highStack := highStack.pop
  return arr

end CollSort

namespace CollHeap

/-- `CHmsCollisionBuffer::SortForCollisionResponse()` on a heap buffer. -/
def bufSortForCollisionResponse (b : Nat) : WM Unit := do
  setBuf b (CollSort.sortForCollisionResponse (← getBuf b))

end CollHeap

end Engine
end Forever
