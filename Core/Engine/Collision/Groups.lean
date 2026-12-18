/-
  Port of ForeverValidator `engine/physics/collision/collision_groups.cpp`:
  `CHmsCollisionManager::SGroup` and `SGroup::SAgainstGroup` (membership, pair scheduling,
  static octree construction, the per-substep speed filter `ComputeIsToPerformCollisions`).

  A group is `GroupRec` at `CollZoneRec.groups[g]` of zone `z` (`CollHeap.getG z g`).
  `targetGroup` pointers are group indices of the same zone. `CollisionPairSchedule` is the
  `AgainstRec.schedule` list; its `Find` is first-match, as in the C++.

  Not ported (no effect on values): the `SAgainstGroup` constructors and destructors, the
  `Reset` of `SAgainstGroup` (it clears pointers that the zone sets right after), and
  `GmBoxAligned::LongestAxis`, which is in the geometry module (Engine/BoxOps.lean).
-/
import Core.Engine.Collision.Contacts
import Core.Engine.Collision.Body

namespace Forever
namespace Engine

/-! ### CollisionPairSchedule (collision_pair_schedule.h) -/

namespace PairSchedule

/-- `CollisionPairSchedule::Include(source, target)`: appends `(source, target, false)` unless
    the pair is already present. -/
def includePair (sched : Array PairEntry) (source target : Nat) : Array PairEntry :=
  if sched.any (fun p => p.source == source && p.target == target) then sched
  else sched.push { source := source, target := target, enabled := false }

/-- `CollisionPairSchedule::RemoveSource(source)`: order-preserving `remove_if`. -/
def removeSource (sched : Array PairEntry) (source : Nat) : Array PairEntry :=
  sched.filter (fun p => p.source != source)

/-- `CollisionPairSchedule::RemoveTarget(target)`. -/
def removeTarget (sched : Array PairEntry) (target : Nat) : Array PairEntry :=
  sched.filter (fun p => p.target != target)

/-- `CollisionPairSchedule::SetEnabled(source, target, enabled)`: only an existing pair changes. -/
def setEnabled (sched : Array PairEntry) (source target : Nat) (enabled : Bool) :
    Array PairEntry :=
  match sched.findIdx? (fun p => p.source == source && p.target == target) with
  | some i => sched.modify i (fun p => { p with enabled := enabled })
  | none => sched

/-- `CollisionPairSchedule::IsEnabled(source, target)`. -/
def isEnabled (sched : Array PairEntry) (source target : Nat) : Bool :=
  match sched.find? (fun p => p.source == source && p.target == target) with
  | some p => p.enabled
  | none => false

end PairSchedule

/-! ### SGroup / SAgainstGroup (collision_groups.cpp) -/

namespace CollGroup

/-- `SGroup::FindAgainstGroupTargeting(target)`: index of the first against entry whose
    target is `target`. -/
def findAgainstTargeting (gr : GroupRec) (target : Nat) : Option Nat :=
  gr.againstGroups.findIdx? (fun a => a.targetGroup == some target)

/-- Edits the schedule of one against entry of group `(z, g)`. -/
def modifySched (z g ai : Nat) (f : Array PairEntry → Array PairEntry) : WM Unit :=
  CollHeap.modifyG z g fun gr =>
    { gr with againstGroups := gr.againstGroups.modify ai fun a => { a with schedule := f a.schedule } }

/-- `SGroup::RegisterCollisionPairsFor(corpus)`: includes the corpus against every moving
    corpus of each target group, and the reverse pairs in the reciprocal against entry. -/
def registerCollisionPairsFor (z g corpus : Nat) : WM Unit := do
  let n := (← CollHeap.getG z g).againstGroups.size
  for ai in [0:n] do
    match (← CollHeap.getG z g).againstGroups[ai]!.targetGroup with
    | none => pure ()
    | some t =>
      let targetMoving := (← CollHeap.getG z t).movingCorpuses
      for ms in targetMoving do
        modifySched z g ai fun s => PairSchedule.includePair s corpus ms.corpus
      match findAgainstTargeting (← CollHeap.getG z t) g with
      | none => pure ()
      | some ri =>
        for ms in targetMoving do
          modifySched z t ri fun s => PairSchedule.includePair s ms.corpus corpus

/-- `SGroup::UnregisterCollisionPairsFor(corpus)`. -/
def unregisterCollisionPairsFor (z g corpus : Nat) : WM Unit := do
  let n := (← CollHeap.getG z g).againstGroups.size
  for ai in [0:n] do
    modifySched z g ai fun s => PairSchedule.removeSource s corpus
    match (← CollHeap.getG z g).againstGroups[ai]!.targetGroup with
    | none => pure ()
    | some t =>
      match findAgainstTargeting (← CollHeap.getG z t) g with
      | some ri => modifySched z t ri fun s => PairSchedule.removeTarget s corpus
      | none => pure ()

/-- `SGroup::AddNonStaticCorpus(corpus)`. -/
def addNonStaticCorpus (z g corpus : Nat) : WM Unit := do
  CollHeap.modifyG z g fun gr =>
    { gr with movingCorpuses := gr.movingCorpuses.push { corpus := corpus, linearSpeedSquared := f0 } }
  registerCollisionPairsFor z g corpus

/-- `SGroup::AddCorpus(corpus)`. -/
def addCorpus (z g corpus : Nat) : WM Unit := do
  CollHeap.modifyG z g fun gr => { gr with allCorpuses := gr.allCorpuses.push corpus }
  addNonStaticCorpus z g corpus

/-- `SGroup::RemoveNonStaticCorpus(corpus)`: unregisters, then swap-removes it. -/
def removeNonStaticCorpus (z g corpus : Nat) : WM Unit := do
  match (← CollHeap.getG z g).movingCorpuses.findIdx? (fun m => m.corpus == corpus) with
  | none => pure ()
  | some idx =>
    unregisterCollisionPairsFor z g corpus
    CollHeap.modifyG z g fun gr =>
      { gr with movingCorpuses := (gr.movingCorpuses.set! idx gr.movingCorpuses.back!).pop }

/-- `SGroup::ClearAllStatic()`: every corpus not already moving becomes moving again, then the
    static octree is reset. -/
def clearAllStatic (z g : Nat) : WM Unit := do
  for c in (← CollHeap.getG z g).allCorpuses do
    if !((← CollHeap.getG z g).movingCorpuses.any (fun m => m.corpus == c)) then
      addNonStaticCorpus z g c
  CollHeap.modifyG z g fun gr => { gr with staticTrees := #[] }

/-- `SGroup::AddStaticSurfacesFromTree(corpus, tree, parentIso, records)`: children first, then
    the tree's own surface when it allows a static record. -/
partial def addStaticSurfacesFromTree (corpus tree : Nat) (parentIso : Iso4)
    (records : Array (StaticOctree.StaticCell StaticSurfRec)) :
    WM (Array (StaticOctree.StaticCell StaticSurfRec)) := do
  let t ← CollHeap.getTree tree
  if !t.collisionEnabled then
    return records
  let iso := if t.usesLocation then Iso4.setMult t.localIso parentIso else parentIso
  let mut out := records
  for child in t.children do
    out ← addStaticSurfacesFromTree corpus child iso out
  match t.surface with
  | none => return out
  | some surface =>
    if !surface.allowsStaticCollisionRecordAppend then
      return out
    let bounds := BoxAligned.setMult surface.geomBox iso
    return out.push (StaticOctree.StaticCell.surfaceCell bounds
      { location := iso, tree := tree, corpus := corpus })

/-- `SGroup::RemoveCorpus`-side rebuild: `SGroup::UpdateStaticCollisionTrees(mode)` (mode is
    unused in the C++). Moving corpora with a static collision tree leave the moving list,
    their static surfaces are collected in corpus order, and the octree is built with
    `useBintree = 1`, `maxDepth = 0`, `minLeafCount = 0`, `volumeThreshold = 0`. -/
def updateStaticCollisionTrees (z g : Nat) : WM Unit := do
  clearAllStatic z g
  let mut records : Array (StaticOctree.StaticCell StaticSurfRec) := #[]
  for c in (← CollHeap.getG z g).allCorpuses do
    let cr ← getCorpus c
    let some i := cr.item | continue
    if !(← CHmsItem.props i).collisionStatic then
      continue
    removeNonStaticCorpus z g c
    let corpusIso ← CHmsCorpus.locationIso c
    match (← CHmsCorpus.collisionTree c) with
    | some t => records ← addStaticSurfacesFromTree c t corpusIso records
    | none => pure ()
  CollHeap.modifyG z g fun gr =>
    { gr with staticTrees := StaticOctree.build records true 0 0 f0 }

/-- `SGroup::RemoveCorpus(corpus)`. -/
def removeCorpus (z g corpus : Nat) : WM Unit := do
  match (← CollHeap.getG z g).allCorpuses.findIdx? (· == corpus) with
  | none => pure ()
  | some idx =>
    CollHeap.modifyG z g fun gr => { gr with allCorpuses := (gr.allCorpuses.toList.eraseIdx idx).toArray }
    if (← CollHeap.getG z g).movingCorpuses.any (fun m => m.corpus == corpus) then
      removeNonStaticCorpus z g corpus
    else
      updateStaticCollisionTrees z g

/-- `SGroup::ComputeNonStaticCorpusInfos()`: caches each moving corpus' squared linear speed. -/
def computeNonStaticCorpusInfos (z g : Nat) : WM Unit := do
  let gr ← CollHeap.getG z g
  if gr.disabled then
    return
  let mut moving := gr.movingCorpuses
  for i in [0:moving.size] do
    let c := moving[i]!.corpus
    let speed : Vec3 ← match (← getCorpus c).dyna with
      | some d => pure d.getLinearSpeed
      | none => pure Vec3.zero
    moving := moving.set! i { moving[i]! with linearSpeedSquared := speed.lengthSquaredForCollision }
  CollHeap.modifyG z g fun gr => { gr with movingCorpuses := moving }

/-- `SGroup::ComputeIsToPerformCollisions()`: enables or disables every (source, target) pair
    of every against entry from the cached speeds and the group order. -/
def computeIsToPerformCollisions (z g : Nat) : WM Unit := do
  let gr0 ← CollHeap.getG z g
  if gr0.disabled then
    return
  for ai in [0:gr0.againstGroups.size] do
    match (← CollHeap.getG z g).againstGroups[ai]!.targetGroup with
    | none => pure ()
    | some t =>
      let other ← CollHeap.getG z t
      let me ← CollHeap.getG z g
      for si in [0:me.movingCorpuses.size] do
        let source := me.movingCorpuses[si]!
        for ti in [0:other.movingCorpuses.size] do
          let target := other.movingCorpuses[ti]!
          let mut perform := true
          if !other.disabled then
            let diff := source.linearSpeedSquared - target.linearSpeedSquared
            let epsilon := PhysicsTolerance.collisionSpeedSquared
            perform := false
            if diff.gt epsilon then
              perform := true
            else if diff.le epsilon then
              if (me.groupIndex == other.groupIndex && ti != si) || me.groupIndex < other.groupIndex then
                perform := true
          modifySched z g ai fun s => PairSchedule.setEnabled s source.corpus target.corpus perform

/-- `CHmsCollisionManager::SGroup::SAgainstGroup::Reset()`: target, pair and schedule cleared. -/
def resetAgainst (z g ai : Nat) : WM Unit :=
  CollHeap.modifyG z g fun gr => { gr with againstGroups := gr.againstGroups.set! ai {} }

end CollGroup

end Engine
end Forever
