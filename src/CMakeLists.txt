# Dynamoryta::Physics — 하나의 라이브러리. 모듈은 디렉터리 (core · collision · spatial · dynamics · world · ...) 로 나눈다.
add_library(DynamorytaPhysics
    core/Version.cpp
    collision/Circle2D.cpp
    collision/Shape2D.cpp
    collision/Contact2D.cpp
    collision/Shape3D.cpp
    collision/ConvexHullBuilder.cpp
    collision/Gjk3D.cpp
    collision/Contact3D.cpp
    spatial/DynamicTree.cpp
    dynamics/VelocityCommand2D.cpp
    world/PhysicsWorld2D.cpp
    world/PhysicsWorld3D.cpp)
add_library(Dynamoryta::Physics ALIAS DynamorytaPhysics)
set_target_properties(DynamorytaPhysics PROPERTIES
    EXPORT_NAME Physics
    OUTPUT_NAME DynamorytaPhysics
    COMPILE_PDB_NAME DynamorytaPhysics
    COMPILE_PDB_NAME_DEBUG DynamorytaPhysicsd
    COMPILE_PDB_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/pdb"
    FOLDER "Dynamoryta")
target_compile_features(DynamorytaPhysics PUBLIC cxx_std_23)
target_include_directories(DynamorytaPhysics
    PUBLIC
        "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
        "$<BUILD_INTERFACE:${DYNAMORYTA_GENERATED_INCLUDE_DIR}>"
        "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_definitions(DynamorytaPhysics PRIVATE DYNAMORYTA_BUILDING)
# 공개 헤더가 Axiontela Base · Math 헤더를 쓴다 (값 타입 · Result) → PUBLIC
# 내부 구현에서 Collections · Memory · Time · Threading · Profiling · Task · Utility · Diagnostics 사용 → PRIVATE
target_link_libraries(DynamorytaPhysics
    PUBLIC Axiontela::Base Axiontela::Math
    PRIVATE
        Axiontela::Diagnostics
        Axiontela::Utility
        Axiontela::Time
        Axiontela::Collections
        Axiontela::Memory
        Axiontela::Threading
        Axiontela::Profiling
        Axiontela::Task
        $<BUILD_INTERFACE:dynamoryta_warnings>
        $<BUILD_INTERFACE:dynamoryta_fp>)
if(MSVC)
    target_compile_options(DynamorytaPhysics PUBLIC /utf-8)
endif()
