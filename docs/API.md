# Dynamoryta API (v0.1)

```cmake
find_package(Dynamoryta 0.1 CONFIG REQUIRED)
target_link_libraries(app PRIVATE Dynamoryta::Physics)
```

`#include <dynamoryta/physics.hpp>` 가 아래 전부를 연다. 이름공간 `dynamoryta` (ABI 태그 `abi_v0_1` 이 inline 으로 들어간다).
오류는 `Result<T>` (Axiontela `std::expected<T, Error>`) — 예외를 던지지 않는다.

## core

| 헤더 | 내용 |
|---|---|
| `core/Config.hpp` | `DYNAMORYTA_API`, `kSdkVersion`, `linkedVersion()` |
| `core/Math.hpp` | Axiontela `Vec2 · Vec3 · Quat` 재사용 + `Mat3`, `Transform3`, `Aabb3`, `Rot2`, `Transform2`, `Aabb2`, `eigenSymmetric`, `quatFromMat3` |
| `core/Types.hpp` | `BodyId` 등 세대 핸들, `BodyType`, `MotionQuality`, `AxisLock`, `CollisionFilter` + `shouldCollide` |

## collision — 2D 원 커널 (Sandbox 호환, 검증됨)

Sandbox (Genesyra) 의 단계 16 충돌 · 스크립트 질의에서 추출. 같은 입력에 **비트 단위로 같은** 결과 (tests/compatibility).

| 함수 | 뜻 |
|---|---|
| `circleOverlapPush(selfPos, selfR, selfKey, otherPos, otherR, otherKey)` | 겹침 여부 + self 를 밀어낼 양 (겹친 깊이의 반). 같은 위치면 키가 작은 쪽이 −x |
| `resolveCircleTiles(pos, r, isSolid, user)` | 막힌 타일 밖으로 밀어낸 위치 (타일 (y, x) 오름차순) |
| `sweepCircle(x0, y0, dx, dy, cx, cy, r)` | 선분이 원에 처음 닿는 t ∈ [0, 1] (f64). 원 쓸기는 r 에 쓸기 반지름을 더한다 |
| `circlesTouch(x, y, r, cx, cy, cr)` | 두 원이 겹치거나 닿는가 (f64) |

이웃을 더하는 순서가 결과 (f32 합) 에 들어간다 — 호출자가 결정적 순서로 부른다.

## dynamics

`applyVelocityCommand(v, kind, value, dt)` — 질량 1 질점의 Force (v + value·dt) · Impulse (v + value) · SetVelocity.

## collision — 3D 모양 (구현 · 단위 시험됨, 시뮬레이션 월드는 아직 없음)

`SphereShape · BoxShape · CapsuleShape · CylinderShape · PlaneShape` (잘못된 인자 → nullptr),
`ConvexHullShape · TriangleMeshShape · HeightFieldShape · CompoundShape` (→ `Result<ShapeRef3D>`).
`Shape3D::massProperties(density)` · `localBounds()` · `supportsDynamic()`. 모양은 불변 공유 데이터 (`shared_ptr<const Shape3D>`).

GJK · EPA · 접촉 다양체 (SAT + 면 자르기) 는 내부 구현 (`src/collision`) — 공개 월드 API (`PhysicsWorld3D`) 와 함께 v0.2 이후에 연다.

## 스레드 안전

모든 v0.1 함수는 상태가 없거나 (커널) 불변 (모양) 이라 여러 스레드에서 동시에 써도 된다.
