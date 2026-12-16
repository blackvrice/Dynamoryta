# Dynamoryta — 진행 현황 (2026-12-16)

## 완료된 버전
- **v0.1.0**: Sandbox 호환 2D 원 커널(`Circle2D`, `VelocityCommand2D`), 3D 도형(`Shape3D`), 내부 GJK/EPA/Contact3D, 바이너리 패키징 및 소비자 검증 완료.
- **v0.2.0**: Axiontela v0.3.0 업그레이드, 2D/3D 강체·다중 콜라이더·재질, Dynamic AABB Tree Broad Phase, 2D/3D Narrow Phase, Persistent Manifold & Warm Starting, Sequential Impulse + Split Impulse Solver, 독립 실행 가능한 `PhysicsWorld2D/3D`, 공간 질의, 안전한 이벤트 시스템, 모듈 순환 의존성 검사기, 패키지 및 소비자 검증 완료.
- **v0.3.0**: Axiontela `JobSystem`/`TaskGraph`/`parallelFor` 기반 병렬 파이프라인, Parallel Broad/Narrow Phase, Physics Island Builder & Parallel Island Solver, Small Island Batching, `PhysicsCommandBuffer2D/3D`, Parallel Batch Query, 0/1/2/4/8/16 워커 결정론 검증, MSVC AddressSanitizer 5/5 통과, 대규모 벤치마크 및 패키지/소비자 검증 완료.

## 플랫폼별 검증 현황
| 플랫폼 | 빌드 | 단위/통합/결정론 | Sanitizer | 패키징 & 소비자 |
|---|---|---|---|---|
| Windows x64 / MSVC 19.44 | 완료 (Debug/Release, `/W4 /WX`) | 완료 (5/5 통과) | 완료 (ASan 5/5 통과) | 완료 (`FIND_PACKAGE` & `LOCKFILE`) |
| Linux x64 / GCC | 미검증 (환경 미보유) | 미검증 | 미검증 | 미검증 |
| Linux x64 / Clang | 미검증 (환경 미보유) | 미검증 | 미검증 | 미검증 |
| macOS ARM64 / Apple Clang | 미검증 (환경 미보유) | 미검증 | 미검증 | 미검증 |

## 후속 계획
`docs/roadmap/VERSION_ROADMAP.md` 참조 (v0.4.0 CCD/TOI, v0.5.0 Joints, v0.6.0 Character Controller 등).
