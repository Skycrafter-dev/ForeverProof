/-
  Heap accessors for the collision module. Every object of the collision manager lives in the
  `HmsWorld` heap (see Dynamics/World.lean): collision zones (`CHmsCollisionManager::SZone`),
  their groups, collision buffers, and the plug-tree arena. A pointer is an index.
-/
import Core.Engine.Dynamics.World

namespace Forever
namespace Engine

namespace CollHeap

def getBuf (b : Nat) : WM (Array PhysCollision) := do return (← get).buffers[b]!

def setBuf (b : Nat) (x : Array PhysCollision) : WM Unit :=
  modify fun w => { w with buffers := w.buffers.set! b x }

def modifyBuf (b : Nat) (f : Array PhysCollision → Array PhysCollision) : WM Unit := do
  setBuf b (f (← getBuf b))

def getTree (t : Nat) : WM TreeRec := do return (← get).trees[t]!

def getZ (z : Nat) : WM CollZoneRec := do return (← get).collZones[z]!

def setZ (z : Nat) (x : CollZoneRec) : WM Unit :=
  modify fun w => { w with collZones := w.collZones.set! z x }

def modifyZ (z : Nat) (f : CollZoneRec → CollZoneRec) : WM Unit := do
  setZ z (f (← getZ z))

def getG (z g : Nat) : WM GroupRec := do return (← getZ z).groups[g]!

def setG (z g : Nat) (x : GroupRec) : WM Unit :=
  modifyZ z fun zr => { zr with groups := zr.groups.set! g x }

def modifyG (z g : Nat) (f : GroupRec → GroupRec) : WM Unit := do
  setG z g (f (← getG z g))

end CollHeap

end Engine
end Forever
