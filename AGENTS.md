# Dynamoryta — AI Agent Guide

Dynamoryta는 Axiontela v0.3.0 기반의 독립적인 C++23 크로스 플랫폼 2D/3D 강체 물리 SDK이다.

## 핵심 규칙
- **단일 공개 타깃**: `Dynamoryta::Physics` (정적 기본, `BUILD_SHARED_LIBS=ON` 선택).
- **의존성 정책**: Axiontela 외 다른 SDK(Cytoryta, Nexoryta, Serivexa, GraphicsSDK 등)에 필수 의존성을 추가하지 않는다.
- **Sandbox 호환성**: `collision/Circle2D.hpp` 및 `dynamics/VelocityCommand2D.hpp`의 계산식·정밀도·연산 순서를 변경하지 않는다 (`tests/compatibility`에서 비트 단위 검증).
- **모듈 순환 금지**: `cmake -P tools/check_module_deps.cmake`가 항상 0 위반을 통과해야 한다.
- **결정론**: `-ffast-math` / `/fp:fast` 금지. 병렬 처리 시 공유 가변 상태에 직접 쓰지 않고 정규 순서 병합 또는 독립 Island 분할을 유지한다.
- **오류 처리**: 공개 API는 예외를 던지지 않고 `Result<T>` / `Status` (`axiontela::Error`)를 반환한다.
- **빌드/테스트 (Windows MSVC)**: `.\build.cmd --preset windows-msvc`, `.\build.cmd --build --preset windows-msvc-release`, `.\build.cmd ctest --preset windows-msvc-release`.
- **소스 탐색**: `docs/SOURCE_MAP.md`를 먼저 참조한다.
