# Dynamoryta Physics SDK

Axiontela Core SDK v0.3.0을 기반으로 하는 독립적인 크로스 플랫폼 C++23 2D/3D 강체 물리 엔진 SDK입니다.
특정 게임 엔진, ECS, 렌더링 또는 네트워크 정책에 종속되지 않으며, 단일 CMake 타깃 `Dynamoryta::Physics`로 배포됩니다.

## 주요 기능 (v0.3.0)
- **2D / 3D 독립 강체 물리 월드**: `PhysicsWorld2D`, `PhysicsWorld3D` (Static / Kinematic / Dynamic, 다중 Collider, 세대 기반 Handle)
- **충돌 형상**:
  - 2D: `Circle`, `Box`(OBB), `Capsule`, `Segment`, `ConvexPolygon`, `Compound`
  - 3D: `Sphere`, `Box`, `Capsule`, `Cylinder`, `ConvexHull`, `TriangleMesh`(BVH), `HeightField`, `Plane`, `Compound`
- **광역/협역 충돌 검출 & 다양체**: Dynamic AABB Tree (SAH + Fat AABB), 2D SAT+클리핑, 3D GJK/EPA/SAT+면 클리핑, Persistent Manifold & Warm Starting
- **솔버 & 수면**: Sequential Impulse Solver, Coulomb 마찰(정지/동적), Split Impulse 위치 안정화, Physics Island 기반 수면/깨우기
- **멀티코어 병렬 물리 (v0.3.0)**: Axiontela `JobSystem` / `TaskGraph` / `parallelFor` 기반 병렬 Broad/Narrow Phase, Island Builder & Parallel Island Solver, Small Island Batching, Parallel Batch Query, Deferred `PhysicsCommandBuffer`
- **결정론**: `ExecutionMode::Deterministic` 모드에서 동일 플랫폼 기준 0/1/2/4/8/16 워커 간 비트 단위 동일 결과 검증
- **Sandbox(Genesyra) 호환 커널**: `circleOverlapPush`, `resolveCircleTiles`, `sweepCircle`, `circlesTouch`, `applyVelocityCommand` (비트 단위 호환)

## 빠른 시작 (CMake)
```cmake
find_package(Dynamoryta 0.3 CONFIG REQUIRED COMPONENTS Physics)
target_link_libraries(app PRIVATE Dynamoryta::Physics)
```

## 빌드 및 테스트 (Windows x64 MSVC)
```powershell
.\build.cmd --preset windows-msvc
.\build.cmd --build --preset windows-msvc-debug
.\build.cmd --build --preset windows-msvc-release
.\build.cmd ctest --preset windows-msvc-debug
.\build.cmd ctest --preset windows-msvc-release
```

## 바이너리 패키징 및 소비자 검증
```powershell
.\build.cmd -DPRESET=windows-msvc -P tools/package.cmake
.\build.cmd "-DPACKAGE_DIR=out/packages/Dynamoryta-0.3.0-windows-x64-msvc" -P tools/test_consumer.cmake
```

## 문서
- [API 레퍼런스](docs/API.md)
- [아키텍처](docs/ARCHITECTURE.md)
- [결정론 정책](docs/DETERMINISM.md)
- [성능 벤치마크](docs/PERFORMANCE.md)
- [소스 맵](docs/SOURCE_MAP.md)
- [버전 로드맵](docs/roadmap/VERSION_ROADMAP.md)
- [변경 이력](CHANGELOG.md)
