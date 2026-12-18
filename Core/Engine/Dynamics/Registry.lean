/-
  Port of ForeverValidator `engine/physics/dynamics/hms_corpus_registry.cpp`
  and `hms_corpus_registry.h`: `CHmsCorpusCategoryStore` (five category
  vectors of corpus pointers, corpus ids here) and `CHmsCorpusId`.

  Corpus pointers are corpus ids (`Nat`). Every operation is a pure function
  on the store value; the C++ member functions that mutate `*this` return the
  new store. Element order inside each category is preserved exactly, since
  `Find` and `FirstOrNull` depend on it.
-/
import Core.Engine.Dynamics.World

namespace Forever
namespace Engine

/-- `CHmsCorpusCategoryStore::Membership`: category rank and index in that category. -/
structure Membership where
  category : Nat
  index : Nat
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsCorpusCategoryStore::categories_`: index = category rank (0..4). -/
structure CategoryStore where
  categories : Array (Array Nat) := #[#[], #[], #[], #[], #[]]
  deriving DecidableEq, Repr, Inhabited

namespace CHmsCorpusCategoryStore

/-- `Clear`. -/
def clear (_s : CategoryStore) : CategoryStore := {}

/-- `RemoveByLastAt(category, index)`: returns the new category and the removed element. -/
def removeByLastAt (category : Array Nat) (index : Nat) : Array Nat × Nat :=
  let removed := category[index]!
  let moved := if index + 1 != category.size then category.set! index category.back! else category
  (moved.pop, removed)

/-- `RemoveByFirstAt(category, index)`: swaps the element with the first one, then erases the first. -/
def removeByFirstAt (category : Array Nat) (index : Nat) : Array Nat × Nat :=
  let removed := category[index]!
  let swapped :=
    if index != 0 then (category.set! 0 category[index]!).set! index category[0]! else category
  (swapped.extract 1 swapped.size, removed)

/-- The upward loop of `ChangeCategory` (`while (membership.category < newCategory)`). -/
partial def changeUp (cats : Array (Array Nat)) (m : Membership) (target : Nat) :
    Array (Array Nat) × Membership :=
  if m.category < target then
    let (source, moving) := removeByLastAt cats[m.category]! m.index
    let cats1 := cats.set! m.category source
    let dstIdx := m.category + 1
    let dst := cats1[dstIdx]!
    let cats2 := cats1.set! dstIdx (#[moving] ++ dst)
    changeUp cats2 { category := dstIdx, index := 0 } target
  else (cats, m)

/-- The downward loop of `ChangeCategory` (`while (membership.category > newCategory)`). -/
partial def changeDown (cats : Array (Array Nat)) (m : Membership) (target : Nat) :
    Array (Array Nat) × Membership :=
  if target < m.category then
    let (source, moving) := removeByFirstAt cats[m.category]! m.index
    let cats1 := cats.set! m.category source
    let dstIdx := m.category - 1
    let dst := cats1[dstIdx]!
    let cats2 := cats1.set! dstIdx (dst.push moving)
    changeDown cats2 { category := dstIdx, index := dst.size } target
  else (cats, m)

/-- `ChangeCategory(membership, newCategory)`. -/
def changeCategory (s : CategoryStore) (m : Membership) (newCategory : Nat) :
    CategoryStore × Membership :=
  let (cats1, m1) := changeUp s.categories m newCategory
  let (cats2, m2) := changeDown cats1 m1 newCategory
  ({ categories := cats2 }, m2)

/-- `Add(corpus, category)`: appended to background, then moved to `category`. -/
def add (s : CategoryStore) (corpus : Nat) (category : Nat) : CategoryStore × Membership :=
  let background := s.categories[4]!
  let m0 : Membership := { category := 4, index := background.size }
  let s0 : CategoryStore := { categories := s.categories.set! 4 (background.push corpus) }
  if category != 4 then changeCategory s0 m0 category else (s0, m0)

/-- `Find(corpus)`: the first membership in category order. -/
def find (s : CategoryStore) (corpus : Nat) : Option Membership := Id.run do
  for ci in [0:5] do
    let category := s.categories[ci]!
    for index in [0:category.size] do
      if category[index]! == corpus then
        return some { category := ci, index := index }
  return none

/-- `Remove(corpus)`: moves the corpus to background, then drops it. Returns whether it was found. -/
def remove (s : CategoryStore) (corpus : Nat) : CategoryStore × Bool :=
  match find s corpus with
  | none => (s, false)
  | some m0 =>
    let (s1, m1) := if m0.category != 4 then changeCategory s m0 4 else (s, m0)
    let (background, _) := removeByLastAt s1.categories[4]! m1.index
    ({ categories := s1.categories.set! 4 background }, true)

/-- `FirstOrNull()`: the LAST element of the first non-empty category (C++ returns `back()`). -/
def firstOrNull (s : CategoryStore) : Option Nat := Id.run do
  for ci in [0:5] do
    let category := s.categories[ci]!
    if !category.isEmpty then
      return some category.back!
  return none

end CHmsCorpusCategoryStore

/-- `CHmsCorpusId`: value 0 means unassigned. -/
structure HmsCorpusId where
  value : UInt32 := 0
  deriving DecidableEq, Repr, Inhabited

namespace HmsCorpusId
def fromRegistrationOrder (registrationOrder : UInt32) : HmsCorpusId := ⟨registrationOrder + 1⟩
def fromValue (v : UInt32) : HmsCorpusId := ⟨v⟩
def isAssigned (id : HmsCorpusId) : Bool := id.value != 0
end HmsCorpusId

end Engine
end Forever
