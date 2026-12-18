/-
  Port of ForeverValidator `engine/physics/dynamics/hms_dyna.h`: the data
  types used by `dyna_core.cpp` (`CHmsDyna`, `CHmsDyna::CHmsStateDyna`,
  `CHmsDynaParams`, `CHmsDyna::EDynamicType`, `CHmsDyna::RuntimeClone`).

  Fields: every field of the C++ structs is kept (the runtime clone copies
  the whole params struct, and the state structs are copied whole).
  Skipped C++ members: none in the data types. Methods declared in the
  header but not defined in dyna_core.cpp (constructor/destructor,
  `AngularEffectiveMassTermForSolveImpulse`, the inline accessors) are not
  ported here.
-/
import Core.Engine.Gm.Transform

namespace Forever
namespace Engine

/-- `CHmsDyna::EDynamicType` (u32 in C++). -/
inductive EDynamicType
  | linearOnly
  | fullAngularDynamics
  | frozen
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsDynaParams`. -/
structure HmsDynaParams where
  mass : B32
  bodyInertiaLike : Mat3
  linearDampingScale : B32
  angularDampingScale : B32
  maxStepDistance : B32
  forceScale : B32
  localCenterOfMass : Vec3
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsDyna::CHmsStateDyna`. Field order as in the C++ struct. -/
structure HmsStateDyna where
  rotationQuat : Quat
  rotation : Mat3
  position : Vec3
  linearSpeed : Vec3
  linearCorrectionSpeed : Vec3
  angularSpeed : Vec3
  force : Vec3
  torque : Vec3
  inverseInertiaWorld : Mat3
  tweakedLinearSpeedValid : Bool
  tweakedLinearSpeed : Vec3
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsDyna`. The private members of the C++ class, in declaration order. -/
structure HmsDyna where
  maxAngularSpeed : Option B32
  dynaParams : HmsDynaParams
  tempState : HmsStateDyna
  writeState : HmsStateDyna
  currentState : HmsStateDyna
  pendingCollisionReplacements : Array Vec3
  isDynamicActive : Bool
  dynamicType : EDynamicType
  deriving DecidableEq, Repr, Inhabited

/-- `CHmsDyna::RuntimeClone`. Same fields as `HmsDyna`; `std::vector` is `Array`. -/
structure HmsRuntimeClone where
  maxAngularSpeed : Option B32
  dynaParams : HmsDynaParams
  tempState : HmsStateDyna
  writeState : HmsStateDyna
  currentState : HmsStateDyna
  pendingCollisionReplacements : Array Vec3
  isDynamicActive : Bool
  dynamicType : EDynamicType
  deriving DecidableEq, Repr, Inhabited

end Engine
end Forever
