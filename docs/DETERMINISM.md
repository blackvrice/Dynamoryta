# Dynamoryta Determinism Policy (v0.3.0)

## 1. 실행 모드
- `ExecutionMode::Sequential`: 단일 스레드 순차 실행.
- `ExecutionMode::Parallel`: 멀티코어 병렬 실행.
- `ExecutionMode::Deterministic`: 워커 수(0, 1, 2, 4, 8, 16)와 무관하게 **동일 플랫폼·동일 컴파일 설정에서 비트 단위 동일한 결과**를 보장한다.
- `ExecutionMode::Auto`: 작업 규모가 임계값(128) 미만이면 자동으로 순차 실행하여 JobSystem 오버헤드를 회피하고, 이상이면 병렬 실행한다.

## 2. 결정론 보장 메커니즘
1. **부동소수점 규칙**: MSVC `/fp:precise`, GCC/Clang `-ffp-contract=off -fno-fast-math` 적용.
2. **Broad Phase 정규화**: 병렬 Pair 수집 결과를 `(proxyA, proxyB)` 오름차순으로 정렬하여 워커 완료 순서에 무관한 Pair 순서 보장.
3. **Narrow Phase 순차 병합**: 병렬 평가 결과(`narrowResults[i]`)를 인덱스 `0..N-1` 순으로 `ContactCache`에 병합하고 `manifolds`를 구성.
4. **Island 결정론적 구성**: Union-Find 시 항상 작은 인덱스를 루트로 삼고, Island 및 내부 Constraint 순서를 정규화된 Pair 순서로 유지.
5. **독립 Island 병렬 풀이**: 서로 다른 Island 간 공유 Dynamic Body가 없으므로 워커 스케줄링 순서가 어떤 Island의 부동소수점 연산 순서에도 영향을 주지 않음.
6. **지연 명령 정렬**: `PhysicsCommandBuffer::sortBySequenceKey()`로 논리 키 기준 안정 정렬 후 적용.

## 3. 보장 범위 및 제한 사항
- **검증됨**: Windows x64 / MSVC 19.44에서 `workerCount = 0, 1, 2, 4, 8, 16` 간 2D(90 동적 강체, 30 섬) 및 3D(75 동적 강체, 25 섬) 시나리오 100% 비트 단위 일치 (`tests/determinism`).
- **제한 사항**: 서로 다른 OS/CPU 아키텍처/컴파일러 간 비트 단위 동일성(cross-platform bit-exact determinism)은 표준 삼각함수(`sin`/`cos`/`atan2`) 및 하드웨어 반올림 차이로 인해 보장하지 않으며, 동일 플랫폼·동일 컴파일 설정 내 재현성을 보장한다.
