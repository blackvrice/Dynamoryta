# 컴파일러 공통 설정 (Axiontela 와 같은 규칙 — 같은 CRT · 같은 postfix 여야 한 프로세스에 같이 링크된다).
# 경고 플래그는 빌드 트리 전용 (소비자에게 전파하지 않는다).
#
# 부동소수점: 결정론 (docs/DETERMINISM.md) 때문에 -ffast-math · /fp:fast 를 쓰지 않는다. FMA 축약도 끈다
# (같은 소스가 컴파일러 · 최적화 수준에 따라 다른 결과를 내지 않게).

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 23)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

set(CMAKE_DEBUG_POSTFIX d)

option(DYNAMORYTA_MSVC_STATIC_RUNTIME "Use the static MSVC runtime (/MT)" OFF)
if(DYNAMORYTA_MSVC_STATIC_RUNTIME)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
else()
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")
endif()

add_library(dynamoryta_warnings INTERFACE)
if(MSVC)
    target_compile_options(dynamoryta_warnings INTERFACE /W4 /permissive- /Zc:__cplusplus /Zc:preprocessor /utf-8)
    if(DYNAMORYTA_WARNINGS_AS_ERRORS)
        target_compile_options(dynamoryta_warnings INTERFACE /WX)
    endif()
else()
    target_compile_options(dynamoryta_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor
        -Wold-style-cast -Woverloaded-virtual)
    if(DYNAMORYTA_WARNINGS_AS_ERRORS)
        target_compile_options(dynamoryta_warnings INTERFACE -Werror)
    endif()
endif()

# 결정론에 필요한 부동소수점 규칙 — 라이브러리 자신에게만 (PRIVATE)
add_library(dynamoryta_fp INTERFACE)
if(MSVC)
    target_compile_options(dynamoryta_fp INTERFACE /fp:precise /fp:contract-)
else()
    target_compile_options(dynamoryta_fp INTERFACE -ffp-contract=off -fno-fast-math)
endif()

add_library(dynamoryta_sanitizers INTERFACE)
if(DYNAMORYTA_ENABLE_SANITIZERS)
    if(MSVC)
        add_compile_options(/fsanitize=address)
    else()
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined)
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()
if(DYNAMORYTA_ENABLE_TSAN)
    if(MSVC)
        message(FATAL_ERROR "ThreadSanitizer is not available with MSVC")
    endif()
    add_compile_options(-fsanitize=thread -fno-omit-frame-pointer)
    add_link_options(-fsanitize=thread)
endif()
