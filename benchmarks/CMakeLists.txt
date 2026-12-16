# Dynamoryta 벤치마크 (DYNAMORYTA_BUILD_BENCHMARKS=ON 일 때 빌드)
add_executable(DynamorytaBenchmarks bench_physics.cpp)
target_link_libraries(DynamorytaBenchmarks PRIVATE Dynamoryta::Physics Axiontela::Time dynamoryta_warnings)
