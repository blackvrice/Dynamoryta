#pragma once
// 공통 설정 (core 모듈): 내보내기 매크로 · ABI 이름공간 · 기본 타입 별칭.
// 모든 공개 헤더는 이 파일을 먼저 include 하고 `namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {` 로 연다.
//
// 내보내기 (DYNAMORYTA_API): 정적 라이브러리 빌드에서는 비어 있다. 공유 라이브러리 빌드에서 Windows 는
// dllexport/dllimport, 그 밖은 visibility("default") — 나머지 기호는 숨겨진다 (CMAKE_CXX_VISIBILITY_PRESET hidden).

#include <dynamoryta/core/Version.hpp>

#include <axiontela/base/Types.hpp>

#if DYNAMORYTA_SHARED_BUILD
#if defined(_WIN32)
#if defined(DYNAMORYTA_BUILDING)
#define DYNAMORYTA_API __declspec(dllexport)
#else
#define DYNAMORYTA_API __declspec(dllimport)
#endif
#else
#define DYNAMORYTA_API __attribute__((visibility("default")))
#endif
#else
#define DYNAMORYTA_API
#endif

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

using axiontela::f32;
using axiontela::f64;
using axiontela::i32;
using axiontela::i64;
using axiontela::u16;
using axiontela::u32;
using axiontela::u64;
using axiontela::u8;
using axiontela::usize;

struct SdkVersion {
    int major;
    int minor;
    int patch;
};

inline constexpr SdkVersion kSdkVersion{DYNAMORYTA_VERSION_MAJOR, DYNAMORYTA_VERSION_MINOR, DYNAMORYTA_VERSION_PATCH};
inline constexpr const char* kSdkVersionString = DYNAMORYTA_VERSION_STRING;
inline constexpr const char* kSdkGitCommit = DYNAMORYTA_GIT_COMMIT;
inline constexpr const char* kAxiontelaVersionString = DYNAMORYTA_AXIONTELA_VERSION;

// 라이브러리 바이너리가 빌드된 버전 (헤더와 바이너리가 같은지 실행 중에 확인할 때)
[[nodiscard]] DYNAMORYTA_API SdkVersion linkedVersion() noexcept;

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
