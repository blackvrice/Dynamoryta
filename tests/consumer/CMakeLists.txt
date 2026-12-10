# 설치된 (또는 압축을 푼) Dynamoryta 바이너리 패키지만으로 빌드되는 외부 소비자 프로젝트. Dynamoryta 소스 트리를 참조하지 않는다.
#
#   FIND_PACKAGE 모드: cmake -S tests/consumer -B <build> "-DCMAKE_PREFIX_PATH=<Dynamoryta 패키지>;<Axiontela 패키지>"
#   LOCKFILE 모드:     cmake -S tests/consumer -B <build> -DDYNAMORYTA_CONSUMER_MODE=LOCKFILE
#                          -DDYNAMORYTA_DEPENDENCY_SCRIPT=<.../DynamorytaDependency.cmake> -DDYNAMORYTA_CONSUMER_LOCKFILE=<lock.json>
# tools/test_consumer.cmake 가 두 모드를 모두 돌린다.
cmake_minimum_required(VERSION 3.28)
project(DynamorytaConsumer LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(DYNAMORYTA_CONSUMER_MODE "FIND_PACKAGE" CACHE STRING "FIND_PACKAGE | LOCKFILE")
if(DYNAMORYTA_CONSUMER_MODE STREQUAL "LOCKFILE")
    include("${DYNAMORYTA_DEPENDENCY_SCRIPT}")
    dynamoryta_dependency(MODE PACKAGE LOCKFILE "${DYNAMORYTA_CONSUMER_LOCKFILE}" COMPONENTS Physics)
else()
    find_package(Dynamoryta 0.1 CONFIG REQUIRED COMPONENTS Physics)
endif()

add_executable(consumer_physics main.cpp)
target_link_libraries(consumer_physics PRIVATE Dynamoryta::Physics)

enable_testing()
add_test(NAME consumer_physics COMMAND consumer_physics)
