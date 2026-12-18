/-
  Port of ForeverValidator `engine/physics/collision/collision_contact_routing.cpp` (sphere
  contact buffers, output buffer choice, tagging of new contacts, surface dispatch) and
  `engine/physics/collision/collision_detection.cpp` (corpus pairs, plug-tree traversal,
  static-tree detection, `DetectCollisionsCorpus`).

  Tree pointers are tree ids (`TreeRec` arena). `SPlugTreeLocatedPair` is `TreeLocatedPair`.
  Traversal recursion is `partial` (the tree is finite; a fuel/measure version is a later task).
-/
import Core.Engine.Collision.Zone

namespace Forever
namespace Engine

/-- `CHmsCollisionManager::SZone::SPlugTreeLocatedPair`. -/
structure TreeLocatedPair where
  treeA : Nat
  isoA : Iso4
  treeB : Nat
  isoB : Iso4

namespace CollRouting

/-- `EnsureTreeSphereContact(tree)`: the owned contact of `tree`, created on first use.
    Returns its index in `ownedSphereContacts`. -/
def ensureTreeSphereContact (z tree : Nat) : WM Nat := do
  let zr ← CollHeap.getZ z
  match zr.ownedSphereContacts.findIdx? (fun c => c.tree == tree) with
  | some idx => return idx
  | none =>
    let buffer := (← get).buffers.size
    modify fun w => { w with buffers := w.buffers.push #[] }
    CollHeap.modifyZ z fun x =>
      { x with ownedSphereContacts := x.ownedSphereContacts.push { tree := tree, buffer := buffer } }
    return zr.ownedSphereContacts.size

/-- `AddSphereContactOnce(contact)`. -/
def addSphereContactOnce (z contact : Nat) : WM Unit :=
  CollHeap.modifyZ z fun x =>
    match x.ownedSphereContacts[contact]? with
    | some c =>
      if c.queued then x
      else
        { x with ownedSphereContacts := x.ownedSphereContacts.set! contact { c with queued := true },
                 sphereBufferContacts := x.sphereBufferContacts.push contact }
    | none => x

/-- `MergeQueuedSphereContacts(collisionBuffer)`: each queued contact merges into `target`
    (`SHmsSphereBufferContact::MergeAndAddToCollisions`, which clears its queued flag), then
    the queue is emptied. -/
def mergeQueuedSphereContacts (z target : Nat) : WM Unit := do
  let queue := (← CollHeap.getZ z).sphereBufferContacts
  for contact in queue do
    let c := (← CollHeap.getZ z).ownedSphereContacts[contact]!
    CollHeap.mergeAndAddToCollisions target c.buffer
    CollHeap.modifyZ z fun x =>
      { x with ownedSphereContacts := x.ownedSphereContacts.set! contact { c with queued := false } }
  CollHeap.modifyZ z fun x => { x with sphereBufferContacts := #[] }

/-- `BeginReplayStaticCollisionPass(buffer, sourceCorpus)`. -/
def beginReplayStaticCollisionPass (z buffer : Nat) (sourceCorpus : Option Nat) : WM Unit :=
  CollHeap.modifyZ z fun x => { x with activeBuffer := some buffer, activeCorpusA := sourceCorpus }

/-- `SelectReplayStaticCollisionTarget(against)`. -/
def selectReplayStaticCollisionTarget (z g ai : Nat) : WM Unit := do
  let against := (← CollHeap.getG z g).againstGroups[ai]!
  CollHeap.modifyZ z fun x =>
    { x with activeGroupPair := against.pairIdx, activeStaticTarget := against.targetGroup }

/-- `ChooseCollisionOutputBuffer(treeA, surfaceA, &sphereContactOut)`. Returns the buffer id and
    the sphere contact (index) when the surface routes to one. -/
def chooseCollisionOutputBuffer (z treeA : Nat) (surfaceA : PlugSurface) :
    WM (Nat × Option Nat) := do
  if surfaceA.usesSphereContactBuffer then
    let contact ← ensureTreeSphereContact z treeA
    let buffer := (← CollHeap.getZ z).ownedSphereContacts[contact]!.buffer
    return (buffer, some contact)
  return ((← CollHeap.getZ z).activeBuffer.getD 0, none)

/-- `TagNewCollisions(buffer, firstNew, treeA, treeB)`. -/
def tagNewCollisions (z buffer firstNew treeA treeB : Nat) : WM Unit := do
  let zr ← CollHeap.getZ z
  let arr ← CollHeap.getBuf buffer
  let mut out := arr
  for i in [firstNew:arr.size] do
    out := out.set! i (out[i]!.bindCollisionActors zr.activeCorpusA (some treeA)
      zr.activeCorpusB (some treeB) zr.activeGroupPair)
  CollHeap.setBuf buffer out

/-- `TagNewStaticCollisions(buffer, firstNew, movingTree, record)`. -/
def tagNewStaticCollisions (z buffer firstNew movingTree : Nat) (record : StaticSurfRec) :
    WM Unit := do
  let zr ← CollHeap.getZ z
  let arr ← CollHeap.getBuf buffer
  let mut out := arr
  for i in [firstNew:arr.size] do
    out := out.set! i (out[i]!.bindCollisionActors zr.activeCorpusA (some movingTree)
      (some record.corpus) (some record.tree) zr.activeGroupPair)
  CollHeap.setBuf buffer out

/-- `ComputeSurfaceCollisionAndTag(treeA, isoA, surfaceA, treeB, isoB, surfaceB)`. -/
def computeSurfaceCollisionAndTag (z treeA : Nat) (isoA : Iso4) (surfaceA : PlugSurface)
    (treeB : Nat) (isoB : Iso4) (surfaceB : PlugSurface) : WM Bool := do
  let (buffer, sphere) ← chooseCollisionOutputBuffer z treeA surfaceA
  let geometry ← CollHeap.bufAsGeometry buffer
  let firstNew := geometry.size
  let pair : PlugSurfaceLocatedPair :=
    { first := surfaceA, firstIso := isoA, second := surfaceB, secondIso := isoB }
  let (ok, out) := plugComputeCollision pair geometry
  CollHeap.bufAbsorbGeometry buffer out
  if !ok then
    return false
  if let some contact := sphere then
    addSphereContactOnce z contact
  tagNewCollisions z buffer firstNew treeA treeB
  return true

end CollRouting

namespace CollDetect

open CollRouting

/-- `ComputeCollisionTree1RootOnly(pair, boxA)`: tree B's subtree against the fixed box of A. -/
partial def computeCollisionTree1RootOnly (z : Nat) (pair : TreeLocatedPair) (boxA : BoxAligned) :
    WM Bool := do
  let treeA ← CollHeap.getTree pair.treeA
  let treeB ← CollHeap.getTree pair.treeB
  if !treeB.allowsSurfaceCollision then
    return false
  let boxB := treeB.transformedCollisionBox pair.isoB
  if !boxB.testInter boxA then
    return false
  let isoB := treeB.composeCollisionIso pair.isoB
  let mut hit := false
  if let some surfaceA := treeA.surface then
    if let some surfaceB := treeB.surface then
      hit ← computeSurfaceCollisionAndTag z pair.treeA pair.isoA surfaceA pair.treeB isoB surfaceB
  for child in treeB.children do
    if (← computeCollisionTree1RootOnly z { treeA := pair.treeA, isoA := pair.isoA, treeB := child, isoB := isoB } boxA) then
      hit := true
  return hit

/-- `ComputeCollisionTree2RootOnly(pair, boxB)`: tree A's subtree against the fixed box of B. -/
partial def computeCollisionTree2RootOnly (z : Nat) (pair : TreeLocatedPair) (boxB : BoxAligned) :
    WM Bool := do
  let treeA ← CollHeap.getTree pair.treeA
  let treeB ← CollHeap.getTree pair.treeB
  if !treeA.allowsSurfaceCollision then
    return false
  let boxA := treeA.transformedCollisionBox pair.isoA
  if !boxA.testInter boxB then
    return false
  let isoA := treeA.composeCollisionIso pair.isoA
  let mut hit := false
  if let some surfaceA := treeA.surface then
    if let some surfaceB := treeB.surface then
      hit ← computeSurfaceCollisionAndTag z pair.treeA isoA surfaceA pair.treeB pair.isoB surfaceB
  for child in treeA.children do
    if (← computeCollisionTree2RootOnly z { treeA := child, isoA := isoA, treeB := pair.treeB, isoB := pair.isoB } boxB) then
      hit := true
  return hit

/-- `ComputeCollision(pair)`: the tree-tree traversal. -/
partial def computeCollision (z : Nat) (pair : TreeLocatedPair) : WM Bool := do
  let treeA ← CollHeap.getTree pair.treeA
  let treeB ← CollHeap.getTree pair.treeB
  if !treeA.allowsSurfaceCollision || !treeB.hasWorldBox then
    return false
  let boxA := treeA.transformedCollisionBox pair.isoA
  let boxB := treeB.transformedCollisionBox pair.isoB
  if !boxA.testInter boxB then
    return false
  let isoA := treeA.composeCollisionIso pair.isoA
  let isoB := treeB.composeCollisionIso pair.isoB
  let mut hit := false
  if let some surfaceA := treeA.surface then
    if let some surfaceB := treeB.surface then
      hit ← computeSurfaceCollisionAndTag z pair.treeA isoA surfaceA pair.treeB isoB surfaceB
  let childrenB := treeB.children
  let childrenA := treeA.children
  if treeA.surface.isSome then
    for childB in childrenB do
      if (← computeCollisionTree1RootOnly z { treeA := pair.treeA, isoA := isoA, treeB := childB, isoB := isoB } boxA) then
        hit := true
  if treeB.surface.isSome then
    for childA in childrenA do
      if (← computeCollisionTree2RootOnly z { treeA := childA, isoA := isoA, treeB := pair.treeB, isoB := isoB } boxB) then
        hit := true
  for childA in childrenA do
    for childB in childrenB do
      if (← computeCollision z { treeA := childA, isoA := isoA, treeB := childB, isoB := isoB }) then
        hit := true
  return hit

/-- `SZone::DetectCollisionBetween(a, b)`. -/
def detectCollisionBetween (z a b : Nat) : WM Unit := do
  CollHeap.modifyZ z fun x => { x with activeCorpusA := some a, activeCorpusB := some b }
  let treeA ← CHmsCorpus.collisionTree a
  let isoA ← CHmsCorpus.locationIso a
  let treeB ← CHmsCorpus.collisionTree b
  let isoB ← CHmsCorpus.locationIso b
  let pair : TreeLocatedPair := { treeA := treeA.getD 0, isoA := isoA, treeB := treeB.getD 0, isoB := isoB }
  let _ ← computeCollision z pair

/-- `SZone::DetectCollisionBetweenTreeAndStaticCollisionTree(movingIso, movingTree)`: recurses
    over the moving tree, and for each static surface record whose bounds meet the moving box
    of a tree with a surface, computes the surface contacts. -/
partial def detectCollisionBetweenTreeAndStaticCollisionTree (z : Nat) (movingIso : Iso4)
    (movingTree : Nat) : WM Unit := do
  let tree ← CollHeap.getTree movingTree
  if !tree.hasWorldBox then
    return
  let localIso := tree.composeCollisionIso movingIso
  for child in tree.children do
    detectCollisionBetweenTreeAndStaticCollisionTree z localIso child
  let some movingSurface := tree.surface | return
  let movingBox := tree.transformedCollisionBox movingIso
  let some staticTarget := (← CollHeap.getZ z).activeStaticTarget | return
  let mut idx := 0
  while idx < (← CollHeap.getG z staticTarget).staticTrees.size do
    let cell := (← CollHeap.getG z staticTarget).staticTrees[idx]!
    if !movingBox.testInter cell.bounds then
      idx := idx + cell.subtreeEntryCount
      continue
    if cell.containsSurface then
      let record := cell.surface.get!
      let staticTree ← CollHeap.getTree record.tree
      if staticTree.allowsSurfaceCollision then
        let some staticSurface := staticTree.surface | pure ()
        let (buffer, sphere) ← CollRouting.chooseCollisionOutputBuffer z movingTree movingSurface
        let geometry ← CollHeap.bufAsGeometry buffer
        let firstNew := geometry.size
        let pair : PlugSurfaceLocatedPair :=
          { first := movingSurface, firstIso := localIso, second := staticSurface,
            secondIso := record.location }
        let (ok, out) := plugComputeCollision pair geometry
        CollHeap.bufAbsorbGeometry buffer out
        if ok then
          if let some contact := sphere then
            CollRouting.addSphereContactOnce z contact
          CollRouting.tagNewStaticCollisions z buffer firstNew movingTree record
    idx := idx + 1

/-- `SZone::DetectCollisionsCorpus(collisionBuffer, corpus)`: the corpus against every enabled
    moving corpus of its against groups, then against static trees; then the queued sphere
    contacts are merged into `collisionBuffer`. -/
def detectCollisionsCorpus (z buffer corpus : Nat) : WM Unit := do
  CollHeap.modifyZ z fun x => { x with activeBuffer := some buffer }
  let some i := (← getCorpus corpus).item | return
  let groupIndex := (← CHmsItem.collisionGroup i).toNat
  let againstCount := (← CollHeap.getG z (groupIndex - 1)).againstGroups.size
  for ai in [0:againstCount] do
    let against := (← CollHeap.getG z (groupIndex - 1)).againstGroups[ai]!
    CollHeap.modifyZ z fun x => { x with activeGroupPair := against.pairIdx }
    if let some target := against.targetGroup then
      let targets := (← CollHeap.getG z target).movingCorpuses
      for ms in targets do
        if PairSchedule.isEnabled against.schedule corpus ms.corpus then
          detectCollisionBetween z corpus ms.corpus
      CollHeap.modifyZ z fun x => { x with activeStaticTarget := some target }
      if (← CollHeap.getG z target).staticTrees.size > 1 then
        CollHeap.modifyZ z fun x => { x with activeCorpusA := some corpus }
        let isoM ← CHmsCorpus.locationIso corpus
        let movingTree ← CHmsCorpus.collisionTree corpus
        detectCollisionBetweenTreeAndStaticCollisionTree z isoM (movingTree.getD 0)
  CollRouting.mergeQueuedSphereContacts z buffer

end CollDetect

end Engine
end Forever
