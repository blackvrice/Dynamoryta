# Dynamoryta API (v0.3)

```cmake
find_package(Dynamoryta 0.3 CONFIG REQUIRED COMPONENTS Physics)
target_link_libraries(app PRIVATE Dynamoryta::Physics)
```

`#include <dynamoryta/physics.hpp>` 가 공개 API 전체를 포함한다. 이름공간은 `dynamoryta` (inline ABI 태그 `abi_v0_3`)이다.
오류는 `Result<T>` / `Status` (`axiontela::Error`)로 반환하며 예외를 던지지 않는다.

## 모듈별 헤더

| 모듈 | 헤더 | 주요 내용 |
|---|---|---|
| `core` | `core/Config.hpp` | `DYNAMORYTA_API`, `kSdkVersion`, `linkedVersion()` |
| `core` | `core/Math.hpp` | Axiontela `Vec2/Vec3/Quat` 재사용 + `Mat3`, `Transform3`, `Aabb3`, `Rot2`, `Transform2`, `Aabb2`, `eigenSymmetric`, `quatFromMat3` |
| `core` | `core/Types.hpp` | 세대 핸들(`BodyId`, `ColliderId`, `BodyId2D`, `ColliderId2D` 등), `BodyType`, `MotionQuality`, `AxisLock`, `CollisionFilter`, `shouldCollide` |
| `core` | `core/Settings.hpp` | `PhysicsLimits`, `PhysicsTolerance`, `PhysicsSettings`, `ExecutionMode`, `PhysicsStatistics`, 입력 검증 도우미 |
| `materials` | `materials/Material.hpp` | `Material`, `CombineMode`, `CombinedMaterial`, `combineMaterials`, `isValidMaterial` |
| `collision` | `collision/Circle2D.hpp` | Sandbox 호환 2D 원 커널(`circleOverlapPush`, `resolveCircleTiles`, `sweepCircle`, `circlesTouch`) |
| `collision` | `collision/Shape2D.hpp` | 2D 불변 도형(`Circle`, `Box`, `Capsule`, `Segment`, `ConvexPolygon`, `Compound`) 및 질량 특성 |
| `collision` | `collision/Shape3D.hpp` | 3D 불변 도형(`Sphere`, `Box`, `Capsule`, `Cylinder`, `ConvexHull`, `TriangleMesh`, `HeightField`, `Plane`, `Compound`) |
| `collision` | `collision/Contact.hpp` | `ContactPoint2D/3D`, `ContactManifold2D/3D`, `ContactPairKey` |
| `spatial` | `spatial/BroadPhase.hpp` | `DynamicTree2D`, `DynamicTree3D`, `BroadPhasePair`, `BroadPhaseStatistics` |
| `dynamics` | `dynamics/VelocityCommand2D.hpp` | Sandbox 호환 질점 속도 명령(`applyVelocityCommand`) |
| `dynamics` | `dynamics/RigidBody.hpp` | `BodyDesc2D/3D`, `ColliderDesc2D/3D` |
| `query` | `query/Query.hpp` | `QueryFilter2D/3D`, `RaycastHit2D/3D`, `OverlapHit2D/3D`, `ShapeCastHit2D/3D`, `ClosestPointHit2D/3D`, `Ray2D/3D` |
| `simulation` | `simulation/CommandBuffer.hpp` | `PhysicsCommandBuffer2D/3D` (지연 명령 기록 및 `sortBySequenceKey`) |
| `world` | `world/Events.hpp` | `CollisionEvent2D/3D`, `TriggerEvent2D/3D`, `BodySleepEvent2D/3D`, `WorldEventCallbacks2D/3D` |
| `world` | `world/PhysicsWorld2D.hpp` | 2D 강체 물리 월드 (`step`, `stepFixed`, `applyCommands`, Body/Collider CRUD, 질의, 배치 질의, 통계) |
| `world` | `world/PhysicsWorld3D.hpp` | 3D 강체 물리 월드 (`step`, `stepFixed`, `applyCommands`, Body/Collider CRUD, 질의, 배치 질의, 통계) |

## 스레드 안전성 정책
- 불변 도형(`Shape2D`, `Shape3D`) 및 v0.1 2D 커널: 다중 스레드 동시 호출 안전.
- `PhysicsWorld2D` / `PhysicsWorld3D`:
  - 서로 다른 월드 인스턴스는 완전히 독립적으로 동시 실행 가능.
  - 동일 월드의 구조 변경(`createBody`, `destroyBody`, `step`)은 단일 스레드 소유. 이벤트 콜백 중 구조 변경 시 `ErrorCode::PermissionDenied` 반환.
  - 스텝 외부에서 읽기 전용 질의(`raycast*`, `overlap*`, `batchRaycastClosest`, `batchClosestPoint`)는 동시 읽기 안전.
  - 멀티스레드에서 생성한 명령은 `PhysicsCommandBuffer`에 기록 후 스텝 전 `applyCommands()`로 적용.
