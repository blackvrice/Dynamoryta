cmake_minimum_required(VERSION 3.28)
project(Dynamoryta VERSION 0.4.0 DESCRIPTION "Cross-platform C++23 2D/3D rigid body physics SDK" LANGUAGES CXX)

# Dynamoryta — 독립 C++23 물리 SDK (Axiontela 기반). docs/ARCHITECTURE.md
# 공개 타깃은 하나: Dynamoryta::Physics. 내부 모듈 (core · collision · spatial · solver · ...) 은 디렉터리로 나누고
# tools/check_module_deps.cmake 가 모듈 사이 include 방향을 검사한다 (순환 금지).

set(DYNAMORYTA_IS_TOP_LEVEL ${PROJECT_IS_TOP_LEVEL})

option(DYNAMORYTA_BUILD_TESTS "Build Dynamoryta tests" ${DYNAMORYTA_IS_TOP_LEVEL})
option(DYNAMORYTA_BUILD_EXAMPLES "Build Dynamoryta examples" ${DYNAMORYTA_IS_TOP_LEVEL})
option(DYNAMORYTA_BUILD_BENCHMARKS "Build Dynamoryta benchmarks" OFF)
option(DYNAMORYTA_INSTALL "Generate Dynamoryta install rules" ON)
option(DYNAMORYTA_WARNINGS_AS_ERRORS "Treat warnings as errors" OFF)
option(DYNAMORYTA_ENABLE_SANITIZERS "Build with ASan + UBSan (GCC/Clang) or ASan (MSVC)" OFF)
option(DYNAMORYTA_ENABLE_TSAN "Build with ThreadSanitizer (GCC/Clang)" OFF)

# 정적 라이브러리가 기본. BUILD_SHARED_LIBS=ON 이면 공유 라이브러리 — 내보내는 기호는 DYNAMORYTA_API 로 표시한 것만
# (core/Config.hpp). Axiontela 는 정적 패키지라 공유 라이브러리 안에 PRIVATE 로 들어간다.
if(BUILD_SHARED_LIBS)
    set(CMAKE_POSITION_INDEPENDENT_CODE ON)
    set(CMAKE_CXX_VISIBILITY_PRESET hidden)
    set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
    if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY)
        set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin")
    endif()
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(cmake/DynamorytaCompilerSettings.cmake)

# --- Axiontela ---------------------------------------------------------------
# PACKAGE (기본): axiontela.lock.json 의 정확한 버전 · SHA-256 으로 바이너리 패키지를 받는다.
# SYSTEM: 설치된 패키지 (CMAKE_PREFIX_PATH). SOURCE: 로컬 체크아웃 add_subdirectory (SDK 개발 전용).
set(DYNAMORYTA_AXIONTELA_MODE "PACKAGE" CACHE STRING "How to obtain Axiontela (PACKAGE | SYSTEM | SOURCE)")
set_property(CACHE DYNAMORYTA_AXIONTELA_MODE PROPERTY STRINGS PACKAGE SYSTEM SOURCE)
set(DYNAMORYTA_AXIONTELA_SOURCE_DIR "${PROJECT_SOURCE_DIR}/../Axiontela" CACHE PATH "Axiontela checkout (SOURCE mode)")
# 실제로 쓰는 Axiontela 모듈 — 설치된 DynamorytaConfig 도 같은 목록을 찾는다
set(DYNAMORYTA_AXIONTELA_COMPONENTS Base Math Diagnostics Utility Time Collections Memory Threading Profiling Task)
include(cmake/AxiontelaDependency.cmake)
axiontela_dependency(
    MODE ${DYNAMORYTA_AXIONTELA_MODE}
    LOCKFILE "${PROJECT_SOURCE_DIR}/axiontela.lock.json"
    SOURCE_DIR "${DYNAMORYTA_AXIONTELA_SOURCE_DIR}"
    COMPONENTS ${DYNAMORYTA_AXIONTELA_COMPONENTS})
file(READ "${PROJECT_SOURCE_DIR}/axiontela.lock.json" _dyn_lock)
string(JSON DYNAMORYTA_AXIONTELA_VERSION GET "${_dyn_lock}" sdks Axiontela version)
if(DYNAMORYTA_AXIONTELA_MODE STREQUAL "SOURCE")
    file(STRINGS "${DYNAMORYTA_AXIONTELA_SOURCE_DIR}/CMakeLists.txt" _ax_project REGEX "^project\\(Axiontela VERSION")
    string(REGEX MATCH "VERSION ([0-9.]+)" _ax_match "${_ax_project}")
    set(Axiontela_VERSION "${CMAKE_MATCH_1}")
else()
    set(PACKAGE_FIND_VERSION "${DYNAMORYTA_AXIONTELA_VERSION}")
    include("${Axiontela_DIR}/AxiontelaConfigVersion.cmake")
    set(Axiontela_VERSION "${PACKAGE_VERSION}")
endif()
string(REGEX MATCH "^[0-9]+\\.[0-9]+" _ax_found_mm "${Axiontela_VERSION}")
string(REGEX MATCH "^[0-9]+\\.[0-9]+" _ax_lock_mm "${DYNAMORYTA_AXIONTELA_VERSION}")
if(NOT _ax_found_mm STREQUAL _ax_lock_mm)
    message(FATAL_ERROR "Dynamoryta: Axiontela ${Axiontela_VERSION} found, lock file requires ${_ax_lock_mm}.x ABI")
endif()

# --- 버전 헤더 (설치된다) -------------------------------------------------
set(DYNAMORYTA_GENERATED_INCLUDE_DIR "${PROJECT_BINARY_DIR}/generated/include")
if(NOT DEFINED DYNAMORYTA_GIT_COMMIT)
    find_package(Git QUIET)
    set(DYNAMORYTA_GIT_COMMIT "unknown")
    if(GIT_FOUND AND EXISTS "${PROJECT_SOURCE_DIR}/.git")
        execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse HEAD
            WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
            OUTPUT_VARIABLE DYNAMORYTA_GIT_COMMIT OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
        if(NOT DYNAMORYTA_GIT_COMMIT)
            set(DYNAMORYTA_GIT_COMMIT "unknown")
        endif()
    endif()
endif()
if(BUILD_SHARED_LIBS)
    set(DYNAMORYTA_SHARED 1)
else()
    set(DYNAMORYTA_SHARED 0)
endif()
configure_file(cmake/Version.hpp.in "${DYNAMORYTA_GENERATED_INCLUDE_DIR}/dynamoryta/core/Version.hpp" @ONLY)

# --- 라이브러리 ------------------------------------------------------------
add_subdirectory(src)

message(STATUS "Dynamoryta ${PROJECT_VERSION}: Axiontela ${Axiontela_VERSION} (${DYNAMORYTA_AXIONTELA_MODE}), shared=${DYNAMORYTA_SHARED}")

# --- 테스트 · 예제 · 벤치마크 --------------------------------------------
if(DYNAMORYTA_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
if(DYNAMORYTA_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()
if(DYNAMORYTA_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

# --- 설치 · 패키지 --------------------------------------------------------
if(DYNAMORYTA_INSTALL)
    include(cmake/DynamorytaInstall.cmake)
endif()
