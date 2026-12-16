# Dynamoryta Source Map

AI 코딩 에이전트와 개발자가 필요한 파일만 빠르게 찾기 위한 구조 지도이다.

## 공개 헤더 (`include/dynamoryta/`)
- `physics.hpp`: 전체 공개 헤더 진입점
- `core/Config.hpp`: `DYNAMORYTA_API`, 버전, ABI 네임스페이스
- `core/Math.hpp`: `Mat3`, `Transform2/3`, `Aabb2/3`, `Rot2`, 고유분해, 쿼터니언 적분
- `core/Types.hpp`: 세대 핸들(`BodyId`, `ColliderId`, `BodyId2D`, `ColliderId2D` 등), `BodyType`, `CollisionFilter`
- `core/Settings.hpp`: `PhysicsLimits`, `PhysicsTolerance`, `PhysicsSettings`, `ExecutionMode`, `PhysicsStatistics`
- `materials/Material.hpp`: `Material`, `CombineMode`, `combineMaterials`, `isValidMaterial`
- `collision/Circle2D.hpp`: Sandbox 호환 2D 원 커널
- `collision/Shape2D.hpp`: 2D 충돌 형상 (`Circle`, `Box`, `Capsule`, `Segment`, `ConvexPolygon`, `Compound`)
- `collision/Shape3D.hpp`: 3D 충돌 형상 (`Sphere`, `Box`, `Capsule`, `Cylinder`, `ConvexHull`, `TriangleMesh`, `HeightField`, `Plane`, `Compound`)
- `collision/Contact.hpp`: `ContactPoint2D/3D`, `ContactManifold2D/3D`, `ContactPairKey`
- `spatial/BroadPhase.hpp`: `DynamicTree2D`, `DynamicTree3D`
- `dynamics/VelocityCommand2D.hpp`: Sandbox 호환 질점 속도 명령
- `dynamics/RigidBody.hpp`: `BodyDesc2D/3D`, `ColliderDesc2D/3D`
- `query/Query.hpp`: Raycast/Overlap/ShapeCast/ClosestPoint 타입
- `simulation/CommandBuffer.hpp`: `PhysicsCommandBuffer2D/3D`
- `world/Events.hpp`: Collision/Trigger/Sleep 이벤트 및 콜백
- `world/PhysicsWorld2D.hpp`: 2D 강체 물리 월드
- `world/PhysicsWorld3D.hpp`: 3D 강체 물리 월드

## 구현 소스 (`src/`)
- `core/Version.cpp`: `linkedVersion()`
- `collision/Circle2D.cpp`, `dynamics/VelocityCommand2D.cpp`: Sandbox 호환 커널
- `collision/Shape2D.cpp`, `collision/Contact2D.hpp/.cpp`: 2D 도형 및 Narrow Phase
- `collision/Shape3D.cpp`, `collision/ConvexHullBuilder.hpp/.cpp`, `collision/Gjk3D.hpp/.cpp`, `collision/Contact3D.hpp/.cpp`: 3D 도형, GJK/EPA, SAT/Contact3D
- `spatial/DynamicTree.cpp`: 2D/3D Dynamic AABB Tree
- `island/IslandBuilder.hpp`: Union-Find 기반 Island 구축 및 Small Island Batching
- `world/PhysicsWorld2D.cpp`, `world/PhysicsWorld3D.cpp`: 2D/3D 물리 월드, 병렬 TaskGraph 파이프라인, Sequential Impulse Solver, 질의, 이벤트

## 테스트 · 벤치마크 · 도구
- `tests/unit/`: `test_shape3d.cpp`, `test_collision3d.cpp`, `test_broadphase.cpp`, `test_shape2d_contact2d.cpp`
- `tests/integration/`: `test_world2d.cpp`, `test_world3d.cpp`
- `tests/determinism/`: `test_parallel_determinism.cpp`
- `tests/compatibility/`: `test_sandbox_circle.cpp`
- `tests/consumer/`: 외부 패키지 소비자 프로젝트
- `benchmarks/bench_physics.cpp`: v0.1~v0.3 성능 벤치마크
- `tools/`: `package.cmake`, `test_consumer.cmake`, `check_module_deps.cmake`
