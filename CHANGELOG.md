# Changelog

## [0.3.0] — Parallel Physics & Multi-core Optimization (2026-12-16)
### Added
- **Physics Task Pipeline**: Axiontela `TaskGraph` 및 `JobSystem` 기반 5단계 병렬 파이프라인 (`IntegrateForces` → `BroadPhase` → `NarrowPhase` → `Islands & Solver` → `IntegratePositions & Sleep`).
- **Parallel Broad Phase**: 읽기 전용 Dynamic AABB Tree 위에서 `collectLeaves` / `computePairsForLeafRange` 기반 병렬 Pair 수집 및 정규화 정렬.
- **Parallel Narrow Phase**: 충돌 Pair 병렬 평가(`NarrowResult` 버퍼) 후 정규 순서 `ContactCache` 병합(공유 캐시 경합 0).
- **Physics Island System (`src/island/IslandBuilder.hpp`)**: Union-Find 기반 Dynamic-Dynamic 연결 컴포넌트 구축(Static/Kinematic 공유 분리), Small Island Batching, Island 단위 수면.
- **Parallel Island Solver**: 독립 Island 배치 병렬 풀이 및 Dense Body Index 직접 참조(솔버 내 SlotMap 조회 제거).
- **Deferred Physics Commands (`simulation/CommandBuffer.hpp`)**: `PhysicsCommandBuffer2D` / `PhysicsCommandBuffer3D` 및 `sortBySequenceKey()`, `applyCommands()`.
- **Parallel Batch Queries**: `batchRaycastClosest`, `batchClosestPoint` 병렬 처리 (`parallelFor`).
- **Determinism & Sanitizer Verification**: 0/1/2/4/8/16 워커 간 비트 단위 결정론 테스트(`tests/determinism`) 및 MSVC AddressSanitizer 5/5 통과.

### Changed
- ABI 네임스페이스 `abi_v0_2` → `abi_v0_3`.
- 매 스텝 임시 버퍼(`bpLeaves`, `chunkPairs`, `narrowResults`, `bodyToDense`, `islandBuilder`) 재사용으로 반복 Heap Allocation 감소.

## [0.2.0] — Physics Foundation Enhancement (2026-12-16)
### Added
- **Axiontela v0.3.0 업그레이드**: `axiontela.lock.json` 및 CMake 컴포넌트(`Base`, `Math`, `Diagnostics`, `Utility`, `Time`, `Collections`, `Memory`, `Threading`, `Profiling`, `Task`) 연동.
- **Core & Settings**: `PhysicsLimits`, `PhysicsTolerance`, `PhysicsSettings`, `PhysicsStatistics`, `ExecutionMode`, 세대 핸들(`ColliderId`, `ColliderId2D`, `ConstraintId`, `ContactId`, `WorldId`, `IslandId`), NaN/Infinity 입력 검증.
- **2D Shapes & Narrow Phase**: `Circle`, `Box`(OBB), `Capsule`, `Segment`, `ConvexPolygon`(Andrew's monotone chain), `Compound` 및 SAT+클리핑 2D 충돌 검출.
- **Broad Phase**: `DynamicTree2D` / `DynamicTree3D` (SAH 삽입, AVL 회전 밸런싱, Fat AABB + 속도 예측, Overlap/Raycast/Pair 생성, Brute Force 완전성 검증).
- **Contact Manifold & Solver**: Persistent Manifold, Warm Starting, Sequential Impulse Solver (2D/3D), Coulomb 마찰(정지/동적/표면 속도), Split Impulse 위치 안정화, 3D World Inverse Inertia Tensor, AxisLock.
- **Physics World**: 독립 실행 가능한 `PhysicsWorld2D` / `PhysicsWorld3D` (다중 Collider, Fixed Timestep 누적기, Raycast/Overlap/ShapeCast/ClosestPoint, 안전한 Collision/Trigger/Sleep 이벤트 + World Lock).
- **Tooling & Benchmarks**: `tools/check_module_deps.cmake` 순환 의존성 검사기 및 `benchmarks/bench_physics.cpp`.

### Changed
- ABI 네임스페이스 `abi_v0_1` → `abi_v0_2`.

## [0.1.0] — Initial Baseline (2026-12-10)
### Added
- Sandbox(Genesyra) 호환 2D 원 커널(`Circle2D`, `VelocityCommand2D`) 및 비트 단위 호환성 테스트.
- 3D 기본 수학(`Mat3`, `Transform3`, `Aabb3`, `Rot2`, `Transform2`, `Aabb2`), 3D 도형(`Shape3D`), 내부 GJK/EPA/Contact3D.
- 바이너리 패키징(`tools/package.cmake`) 및 외부 소비자 검증(`tools/test_consumer.cmake`).
