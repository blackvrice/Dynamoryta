# Dynamoryta Architecture (v0.3.0)

## 1. 모듈 계층 및 의존성 규칙
`tools/check_module_deps.cmake`가 모든 공개/내부 헤더의 `#include` 방향을 자동 검사하여 순환 의존성을 금지한다.

```text
core (의존 없음)
 ├── materials → core
 ├── spatial   → core
 ├── collision → core, materials
 ├── dynamics  → core, materials, collision
 ├── query     → core, collision, spatial
 ├── island    → core, dynamics, contact
 ├── simulation→ core, materials, collision, spatial, dynamics, island, query
 └── world     → 모든 하위 모듈 통합
```

외부 SDK 의존성은 **Axiontela v0.3.0** 하나뿐이며, Cytoryta(ECS), Nexoryta(네트워크), Serivexa(직렬화), GraphicsSDK(렌더링) 등 상위 SDK에 의존하지 않는다.

## 2. Physics Task Pipeline (v0.3.0)
병렬/결정론/자동 모드에서는 Axiontela `TaskGraph` 및 `JobSystem`을 통해 5단계 DAG로 물리 스텝을 실행한다.

```text
[1] Integrate Forces (parallelFor over bodies)
        │
[2] Broad Phase: Proxy Sync → Parallel Leaf Pair Generation → Canonical Pair Sort
        │
[3] Narrow Phase: Parallel Pair Evaluation → Sequential Deterministic Cache Merge & Warm Start
        │
[4] Island Build (Union-Find, Dynamic-Dynamic only) → Parallel Island Batch Solver (SI + Split Impulse)
        │
[5] Integrate Positions (parallelFor) → Island-level Sleeping → Proxy Sync → Events & Statistics
```

## 3. 병렬 안전성 및 데이터 지향 설계
- **독립 Island 병렬 풀이**: Union-Find 시 Dynamic-Dynamic 접촉만 병합하므로 Static 바닥을 공유하는 여러 물체 군집이 거대한 단일 섬으로 합쳐지지 않는다. 각 Island는 자기 소속 Dynamic Body만 수정하며 Static/Kinematic Body에는 쓰지 않아 데이터 경합이 발생하지 않는다.
- **Dense Index 직접 참조**: `SolverConstraint`가 `BodyId` 대신 `SlotMap` 내부 밀집 배열 인덱스를 직접 참조하여 솔버 핫 루프에서 해시/슬롯 조회를 제거했다.
- **메모리 재사용**: `axiontela::Arena`(프레임 단위 리셋)와 재사용 벡터(`bpLeaves`, `chunkPairs`, `narrowResults`, `islandBuilder`)를 사용하여 매 스텝 힙 할당을 최소화한다.
