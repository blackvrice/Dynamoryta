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

## 2. v0.1.0 — 만든 것과 검증 (2026-12-10)

**Sandbox 호환 2D 커널** (Sandbox 에서 추출 — 식 · 연산 순서 그대로):
`collision/Circle2D.hpp` (`circleOverlapPush` · `resolveCircleTiles` · `sweepCircle` · `circlesTouch`),
`dynamics/VelocityCommand2D.hpp` (`applyVelocityCommand`). Sandbox 의 CollisionSystem · ScriptHost · SimulationWorld 가 이것을 쓴다
(Sandbox ADR-0295, 브랜치 `feature/dynamoryta-integration`).

**3D 기반 (신규)**: `core/Math.hpp` (Mat3 · 고유분해 · Transform3 · Aabb3 · 2D), `core/Types.hpp`, `materials/Material.hpp`,
`collision/Shape3D.hpp` (Sphere · Box · Capsule · Cylinder · ConvexHull · TriangleMesh · HeightField · Plane · Compound — 질량 특성 ·
메시 BVH), 볼록 껍질 생성, GJK · EPA · 보수적 전진 쓸기, 접촉 다양체 (SAT + 면 자르기, 해석식 구/캡슐/상자, 평면).
**공개 API 로 노출된 것은 모양 · 질량뿐**이다 — GJK · 접촉 생성은 내부 (src/) 이고 월드가 아직 없어 바깥에서 부를 수 없다.

**빌드 · 패키지**: CMake (C++23, Axiontela 0.1.0 PACKAGE), 설치 · `Dynamoryta::Physics` 내보내기, `tools/package.cmake`
(Debug + Release 한 패키지, 심볼 별도, manifest · checksums), `tools/test_consumer.cmake`, `packaging/consumer/DynamorytaDependency.cmake`.

**검증 (Windows x64, MSVC 19.44, /WX)** — 실제로 실행한 것만:
- Debug · Release ctest 2/2: Unit 14 케이스 / 111 단언, Compatibility 5 케이스 / 753,114 단언 (옛 Sandbox 식과 비트 단위 같음).
- 패키지 `Dynamoryta-0.1.0-windows-x64-msvc.zip` (SHA-256 796e3793…0612): 체크섬 22 파일, 소비자 프로젝트를 FIND_PACKAGE · LOCKFILE
  (빈 캐시 → 검증된 내려받기) 두 모드 × Debug · Release 로 빌드 · 실행 통과.
- Linux · macOS · ARM64 · 공유 라이브러리 빌드는 **해 보지 않았다**. CI 워크플로도 아직 없다.

## 3. 남은 일 (미완성)

1. 광역 단계 (동적 AABB 트리), PhysicsWorld3D (pimpl, 핸들 슬롯맵), 순차 충격량 솔버 (warm start · 마찰 · split impulse),
   섬 · 수면, 투기적 접촉 · TOI, 관절, 질의 (raycast · shape cast · overlap), 이벤트 · 명령 버퍼, 스냅샷 · 상태 해시.
2. 2D 강체 물리 전체, 캐릭터 컨트롤러, 어댑터 (Serivexa · Nexoryta · GraphicsSDK · Cytoryta — Cytoryta 는 저장소가 아직 없다).
3. 벤치마크, GitHub Actions (빌드 · 시험 · 패키지 · 릴리스), Linux · macOS 패키지.
4. GitHub 저장소 · v0.1.0 릴리스 — Sandbox 의 `dynamoryta.lock.json` 이 가리키는 URL. 올리기 전에는 Sandbox 가 로컬 캐시로만 빌드된다.
