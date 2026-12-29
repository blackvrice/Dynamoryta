# 테스트. 이름 규칙: "<주제>: <행동> <조건>"
add_library(dynamoryta_doctest_main STATIC main.cpp)
target_include_directories(dynamoryta_doctest_main SYSTEM PUBLIC third_party)
target_compile_definitions(dynamoryta_doctest_main PUBLIC DOCTEST_CONFIG_USE_STD_HEADERS)
target_compile_features(dynamoryta_doctest_main PUBLIC cxx_std_23)
target_compile_options(dynamoryta_doctest_main PUBLIC "$<$<CXX_COMPILER_ID:MSVC>:/utf-8>")

# 단위 시험 (내부 헤더 src/ 도 본다 — 정적 빌드에서만: 공유 빌드에서는 내부 기호가 숨겨진다)
set(_dyn_unit unit/test_shape3d.cpp unit/test_broadphase.cpp unit/test_v0_4.cpp)
if(NOT BUILD_SHARED_LIBS)
    list(APPEND _dyn_unit unit/test_collision3d.cpp unit/test_shape2d_contact2d.cpp)
endif()
add_executable(DynamorytaTestsUnit ${_dyn_unit})
target_link_libraries(DynamorytaTestsUnit PRIVATE Dynamoryta::Physics dynamoryta_doctest_main dynamoryta_warnings)
target_include_directories(DynamorytaTestsUnit PRIVATE "${PROJECT_SOURCE_DIR}/src")
add_test(NAME Unit COMMAND DynamorytaTestsUnit --no-intro=true)
set_tests_properties(Unit PROPERTIES LABELS "unit")

# 통합 · 물리 정확성 · 안정성 · 결정론 시험
add_executable(DynamorytaTestsIntegration
    integration/test_world2d.cpp
    integration/test_world3d.cpp)
target_link_libraries(DynamorytaTestsIntegration PRIVATE Dynamoryta::Physics dynamoryta_doctest_main dynamoryta_warnings)
add_test(NAME Integration COMMAND DynamorytaTestsIntegration --no-intro=true)
set_tests_properties(Integration PROPERTIES LABELS "integration")

# 병렬 물리 · Island · 워커 수별 결정론 시험
add_executable(DynamorytaTestsDeterminism
    determinism/test_parallel_determinism.cpp)
target_link_libraries(DynamorytaTestsDeterminism PRIVATE Dynamoryta::Physics dynamoryta_doctest_main dynamoryta_warnings)
add_test(NAME Determinism COMMAND DynamorytaTestsDeterminism --no-intro=true)
set_tests_properties(Determinism PROPERTIES LABELS "determinism")

# 모듈 의존성 순환 검사 테스트
add_test(NAME ModuleDeps COMMAND ${CMAKE_COMMAND} -P "${PROJECT_SOURCE_DIR}/tools/check_module_deps.cmake")
set_tests_properties(ModuleDeps PROPERTIES LABELS "module")

# Sandbox (Genesyra) 호환 — 추출 전 원본 식과 비트 비교
add_executable(DynamorytaTestsCompatibility compatibility/test_sandbox_circle.cpp)
# 원본 식 (oracle) 도 라이브러리와 같은 부동소수점 규칙으로 컴파일해야 비트가 같다 (arm64 는 기본으로 FMA 축약을 한다)
target_link_libraries(DynamorytaTestsCompatibility PRIVATE Dynamoryta::Physics dynamoryta_doctest_main dynamoryta_warnings dynamoryta_fp)
add_test(NAME Compatibility COMMAND DynamorytaTestsCompatibility --no-intro=true)
set_tests_properties(Compatibility PROPERTIES LABELS "compatibility")

if(BUILD_SHARED_LIBS AND WIN32)
    foreach(_t DynamorytaTestsUnit DynamorytaTestsIntegration DynamorytaTestsDeterminism DynamorytaTestsCompatibility)
        add_custom_command(TARGET ${_t} POST_BUILD COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_RUNTIME_DLLS:${_t}> $<TARGET_FILE_DIR:${_t}> COMMAND_EXPAND_LISTS)
    endforeach()
endif()
