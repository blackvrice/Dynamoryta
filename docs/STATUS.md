# Dynamoryta — 분석 결과와 진행 현황 (2026-12-09)

## 1. 기존 저장소 분석 (로컬 체크아웃 기준)

| 저장소 | 상태 | Dynamoryta 와의 관계 |
|---|---|---|
| Axiontela | v0.1.0 릴리스 (Windows x64 MSVC · Linux x64 GCC · macOS arm64 패키지), 정적 라이브러리, C++23 | 필수 의존. Vec2 · Vec3 · Quat · Mat4 · Handle · Result/Error · JobSystem/parallelFor · Profiler · Fnv1a · Assert · Memory 재사용. **Mat3 · AABB · Transform · 2D 회전은 없음** → Dynamoryta core/Math.hpp 에서 추가 |
| Sandbox (Genesyra) | 물리는 최소 수준 | 아래 참고 |
| Serivexa | v0.1.0 릴리스 | 선택 의존 (직렬화 어댑터) — 미착수 |
| Nexoryta | v0.1.0 릴리스 | 선택 의존 (네트워크 동기화 어댑터) — 미착수 |
| Cytoryta | **GitHub 저장소 없음, 로컬 커밋 없음** → 바이너리 패키지로 의존할 수 없음 | ECS 어댑터는 Cytoryta 릴리스 이후 |
| GraphicsSDK | 저장소 있음 | 디버그 렌더링 어댑터 — 미착수 |

### Sandbox 물리 코드의 실제 구현 수준

- `core/systems/CollisionSystem.cpp`: **2D 원-원 겹침 밀어내기만** (겹친 깊이의 반씩, 한 틱 한 번, 반복 없는 Jacobi). 질량 · 반발 · 마찰 · 회전 없음.
  타일 지형 (moveCost 0) 밀어내기, layer/mask 필터, `core.trigger` (겹침만), 접촉 쌍 수집 → 단계 16a 의 Enter/Exit 이벤트.
- `core/world/SpatialIndex.hpp`: 매 틱 재구성하는 균일 격자 (8×8 타일 셀, 카운팅 정렬, SoA 위치, 결정적 순서 (셀, saveId)).
- `core/simulation/PhysicsCommand.hpp`: Force · Impulse · SetVelocity · Teleport 명령 (질량 1 가정, saveId 순 적용, 고정 틱 30 Hz).
- ScriptHost `ctx.raycast` / `ctx.shapeCast` (원 쓸기 = 반지름 키운 raycast, ADR-0155).
- 강체 동역학 · 3D · 관절 · 솔버 · CCD 는 **없음**.

재사용: layer/mask 필터 규칙 (`CollisionFilter`), 결정적 정렬 원칙, 접촉 Enter/Exit 쌍 비교 방식, 고정 틱 구조.
개선/신규: 그 밖의 모든 물리 기능 (강체 · 충돌 형상 · 솔버 · 관절 · 질의 · CCD 등).

## 2. 지금까지 만든 것 (컴파일 · 테스트 전)

- CMake 루트 (`CMakeLists.txt`), 컴파일러 설정 (결정론용 `/fp:precise /fp:contract-`, `-ffp-contract=off`), 버전 헤더 템플릿,
  Axiontela 잠금 파일 · `AxiontelaDependency.cmake` (Serivexa 와 같은 PACKAGE/SYSTEM/SOURCE 방식).
- 공개 헤더: `core/Config.hpp` (DYNAMORYTA_API, ABI 이름공간), `core/Math.hpp` (Mat3 · 고유분해 · Transform3 · Aabb3 · 2D),
  `core/Types.hpp` (핸들 · 오류 · BodyType · MotionQuality · CollisionFilter), `materials/Material.hpp` (혼합 규칙),
  `collision/Shape3D.hpp` (Sphere · Box · Capsule · Cylinder · ConvexHull · TriangleMesh · HeightField · Plane · Compound).
- 구현: `src/collision/Shape3D.cpp` (질량 특성 · 메시 BVH · 높이장), `ConvexHullBuilder.cpp` (증분 볼록 껍질 + 같은 평면 면 합치기),
  `Gjk3D.cpp` (GJK · EPA · 보수적 전진 쓸기), `Contact3D.cpp` (SAT + 면 자르기, 해석식 구/캡슐/상자, 평면, 다양체 축소).

## 3. 남은 일 (미완성)

1. `src/CMakeLists.txt`, `tests/`, `examples/`, `benchmarks/`, `cmake/DynamorytaInstall.cmake` — **아직 없어서 빌드되지 않는다**.
2. 광역 단계 (동적 AABB 트리), PhysicsWorld3D (pimpl, 핸들 슬롯맵), 순차 충격량 솔버 (warm start · 마찰 · split impulse),
   섬 · 수면, 투기적 접촉 · TOI, 관절, 질의 (raycast · shape cast · overlap), 이벤트 · 명령 버퍼, 스냅샷 · 상태 해시.
3. 2D 물리 전체, 캐릭터 컨트롤러, 어댑터 (Serivexa · Nexoryta · GraphicsSDK · Cytoryta).
4. 테스트 실행, 벤치마크, 패키징 검증, GitHub Actions.

모든 항목은 실행 · 검증 전이다. 위 코드는 한 번도 컴파일되지 않았다.
