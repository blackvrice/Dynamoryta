// Dynamoryta 물리 엔진 성능 벤치마크 (v0.1.0 커널 기준선 + v0.2.0/v0.3.0 2D/3D 월드 시나리오).

#include <algorithm>
#include <cstdio>
#include <vector>

#include <axiontela/time/Stopwatch.hpp>
#include <dynamoryta/physics.hpp>

using namespace dynamoryta;

namespace {

struct Lcg {
    u32 state = 1337u;
    f32 nextFloat(f32 lo, f32 hi) noexcept {
        state = state * 1664525u + 1013904223u;
        const f32 u = static_cast<f32>((state >> 8) & 0x00FF'FFFFu) / static_cast<f32>(0x0100'0000u);
        return lo + (hi - lo) * u;
    }
};

struct StepStats {
    f64 avgMs = 0.0;
    f64 p50Ms = 0.0;
    f64 p95Ms = 0.0;
    f64 p99Ms = 0.0;
    f64 avgBpMs = 0.0;
    f64 avgNpMs = 0.0;
    f64 avgIslandMs = 0.0;
    f64 avgSolverMs = 0.0;
    usize memBytes = 0;
    u32 activeBodies = 0;
    u32 sleepingBodies = 0;
    u32 islands = 0;
};

StepStats summarize(std::vector<f64>& times, f64 sumBp, f64 sumNp, f64 sumIsl, f64 sumSolv,
                    const PhysicsStatistics& last) {
    StepStats st{};
    if (times.empty()) {
        return st;
    }
    f64 sum = 0.0;
    for (f64 t : times) {
        sum += t;
    }
    const f64 n = static_cast<f64>(times.size());
    std::sort(times.begin(), times.end());
    st.avgMs = sum / n;
    st.p50Ms = times[times.size() * 50 / 100];
    st.p95Ms = times[times.size() * 95 / 100];
    st.p99Ms = times[std::min(times.size() - 1, times.size() * 99 / 100)];
    st.avgBpMs = sumBp / n;
    st.avgNpMs = sumNp / n;
    st.avgIslandMs = sumIsl / n;
    st.avgSolverMs = sumSolv / n;
    st.memBytes = last.estimatedBodyStorageBytes + last.frameArenaBytesReserved;
    st.activeBodies = last.activeBodyCount;
    st.sleepingBodies = last.sleepingBodyCount;
    st.islands = last.islandCount;
    return st;
}

void benchV01Kernels() {
    std::puts("=== v0.1.0 Kernel Baseline ===");
    constexpr u32 kIters = 1'000'000;
    axiontela::Stopwatch sw;
    f32 acc = 0.f;
    for (u32 i = 0; i < kIters; ++i) {
        const f32 x = static_cast<f32>(i & 1023u) * 0.0005f;
        const CircleOverlap o = circleOverlapPush({0.f, 0.f}, 0.5f, 1, {x, 0.1f}, 0.5f, 2);
        acc += o.push.x;
    }
    const f64 msCircle = sw.elapsedMilliseconds();
    sw.restart();
    f64 accSweep = 0.0;
    for (u32 i = 0; i < kIters; ++i) {
        const f64 y = static_cast<f64>(i & 1023u) * 0.001;
        if (auto t = sweepCircle(0.0, y, 10.0, 0.0, 5.0, 0.5, 1.0)) {
            accSweep += *t;
        }
    }
    const f64 msSweep = sw.elapsedMilliseconds();
    std::printf("  circleOverlapPush (1M): %.3f ms (%.2f M ops/s) [sink=%.2f]\n", msCircle,
                (static_cast<f64>(kIters) / 1e6) / (msCircle / 1000.0), static_cast<double>(acc));
    std::printf("  sweepCircle       (1M): %.3f ms (%.2f M ops/s) [sink=%.2f]\n", msSweep,
                (static_cast<f64>(kIters) / 1e6) / (msSweep / 1000.0), accSweep);
}

void benchWorld2D(const char* label, u32 bodyCount, ExecutionMode mode, u32 workers, u32 steps = 60) {
    PhysicsSettings s{};
    s.executionMode = mode;
    s.workerCount = workers;
    s.allowSleeping = false; // 활성 Dynamic 부하 측정
    PhysicsWorld2D world(s);

    BodyDesc2D floor{};
    floor.type = BodyType::Static;
    floor.position = {0.f, -1.f};
    floor.shape = BoxShape2({500.f, 1.f});
    (void)world.createBody(floor);

    auto circle = CircleShape(0.4f);
    auto box = BoxShape2({0.4f, 0.4f});
    Lcg rng{12345u};

    // 다수의 독립 쌍 + 소규모 섬이 형성되도록 격자 배치
    const u32 cols = static_cast<u32>(std::sqrt(static_cast<f64>(bodyCount))) + 1;
    for (u32 i = 0; i < bodyCount; ++i) {
        const u32 cx = i % cols;
        const u32 cy = i / cols;
        BodyDesc2D d{};
        d.position = {static_cast<f32>(cx) * 1.15f + rng.nextFloat(-0.05f, 0.05f),
                      1.0f + static_cast<f32>(cy) * 1.15f};
        d.linearVelocity = {rng.nextFloat(-1.f, 1.f), rng.nextFloat(-1.f, 1.f)};
        d.shape = (i & 1u) == 0 ? circle : box;
        (void)world.createBody(d);
    }

    // 워밍업 5 스텝
    for (u32 i = 0; i < 5; ++i) {
        (void)world.stepFixed(1.f / 60.f);
    }

    std::vector<f64> times;
    times.reserve(steps);
    f64 sumBp = 0.0, sumNp = 0.0, sumIsl = 0.0, sumSolv = 0.0;
    for (u32 i = 0; i < steps; ++i) {
        (void)world.stepFixed(1.f / 60.f);
        const auto st = world.statistics();
        times.push_back(st.stepTimeMs);
        sumBp += st.broadPhaseTimeMs;
        sumNp += st.narrowPhaseTimeMs;
        sumIsl += st.islandBuildTimeMs;
        sumSolv += st.solverTimeMs;
    }
    const auto res = summarize(times, sumBp, sumNp, sumIsl, sumSolv, world.statistics());
    std::printf("  [2D %-18s] N=%5u W=%2u | avg=%6.3f ms (P50=%6.3f P95=%6.3f P99=%6.3f) | "
                "BP=%5.2f NP=%5.2f ISL=%5.2f SOLV=%5.2f | isl=%4u mem=%.1f KB\n",
                label, bodyCount, workers, res.avgMs, res.p50Ms, res.p95Ms, res.p99Ms, res.avgBpMs, res.avgNpMs,
                res.avgIslandMs, res.avgSolverMs, res.islands, static_cast<f64>(res.memBytes) / 1024.0);
}

void benchWorld3D(const char* label, u32 bodyCount, ExecutionMode mode, u32 workers, u32 steps = 40) {
    PhysicsSettings s{};
    s.executionMode = mode;
    s.workerCount = workers;
    s.allowSleeping = false;
    PhysicsWorld3D world(s);

    BodyDesc3D floor{};
    floor.type = BodyType::Static;
    floor.position = {0.f, 0.f, 0.f};
    floor.shape = PlaneShape({0.f, 1.f, 0.f}, 0.f);
    (void)world.createBody(floor);

    auto sphere = SphereShape(0.4f);
    auto box = BoxShape({0.4f, 0.4f, 0.4f});
    Lcg rng{54321u};

    const u32 side = static_cast<u32>(std::cbrt(static_cast<f64>(bodyCount))) + 1;
    for (u32 i = 0; i < bodyCount; ++i) {
        const u32 x = i % side;
        const u32 y = (i / side) % side;
        const u32 z = i / (side * side);
        BodyDesc3D d{};
        d.position = {static_cast<f32>(x) * 1.15f + rng.nextFloat(-0.05f, 0.05f),
                      1.0f + static_cast<f32>(y) * 1.15f,
                      static_cast<f32>(z) * 1.15f + rng.nextFloat(-0.05f, 0.05f)};
        d.linearVelocity = {rng.nextFloat(-1.f, 1.f), rng.nextFloat(-1.f, 1.f), rng.nextFloat(-1.f, 1.f)};
        d.shape = (i & 1u) == 0 ? sphere : box;
        (void)world.createBody(d);
    }

    for (u32 i = 0; i < 5; ++i) {
        (void)world.stepFixed(1.f / 60.f);
    }

    std::vector<f64> times;
    times.reserve(steps);
    f64 sumBp = 0.0, sumNp = 0.0, sumIsl = 0.0, sumSolv = 0.0;
    for (u32 i = 0; i < steps; ++i) {
        (void)world.stepFixed(1.f / 60.f);
        const auto st = world.statistics();
        times.push_back(st.stepTimeMs);
        sumBp += st.broadPhaseTimeMs;
        sumNp += st.narrowPhaseTimeMs;
        sumIsl += st.islandBuildTimeMs;
        sumSolv += st.solverTimeMs;
    }
    const auto res = summarize(times, sumBp, sumNp, sumIsl, sumSolv, world.statistics());
    std::printf("  [3D %-18s] N=%5u W=%2u | avg=%6.3f ms (P50=%6.3f P95=%6.3f P99=%6.3f) | "
                "BP=%5.2f NP=%5.2f ISL=%5.2f SOLV=%5.2f | isl=%4u mem=%.1f KB\n",
                label, bodyCount, workers, res.avgMs, res.p50Ms, res.p95Ms, res.p99Ms, res.avgBpMs, res.avgNpMs,
                res.avgIslandMs, res.avgSolverMs, res.islands, static_cast<f64>(res.memBytes) / 1024.0);
}

void benchRaycast3D(u32 bodyCount, u32 rayCount, ExecutionMode mode, u32 workers) {
    PhysicsSettings s{};
    s.executionMode = mode;
    s.workerCount = workers;
    PhysicsWorld3D world(s);
    auto sphere = SphereShape(0.5f);
    Lcg rng{777u};
    for (u32 i = 0; i < bodyCount; ++i) {
        BodyDesc3D d{};
        d.type = BodyType::Static;
        d.position = {rng.nextFloat(-30.f, 30.f), rng.nextFloat(-30.f, 30.f), rng.nextFloat(-30.f, 30.f)};
        d.shape = sphere;
        (void)world.createBody(d);
    }
    std::vector<Ray3D> rays(rayCount);
    for (u32 i = 0; i < rayCount; ++i) {
        rays[i].origin = {rng.nextFloat(-40.f, 40.f), rng.nextFloat(-40.f, 40.f), -45.f};
        rays[i].direction = normalize(Vec3{rng.nextFloat(-0.3f, 0.3f), rng.nextFloat(-0.3f, 0.3f), 1.f});
        rays[i].maxDistance = 100.f;
    }
    std::vector<std::optional<RaycastHit3D>> hits(rayCount);
    axiontela::Stopwatch sw;
    world.batchRaycastClosest(rays, hits);
    const f64 ms = sw.elapsedMilliseconds();
    u32 hitCount = 0;
    for (const auto& h : hits) {
        if (h.has_value()) {
            ++hitCount;
        }
    }
    std::printf("  [3D BatchRaycast     ] Bodies=%u Rays=%u W=%2u | %.3f ms (%.1f K rays/s, hits=%u)\n", bodyCount,
                rayCount, workers, ms, (static_cast<f64>(rayCount) / 1000.0) / (ms / 1000.0), hitCount);
}

} // namespace

int main() {
    std::printf("Dynamoryta Benchmark (SDK v%s, Axiontela v%s)\n", kSdkVersionString, kAxiontelaVersionString);
    benchV01Kernels();

    std::puts("=== 2D PhysicsWorld ===");
    benchWorld2D("Sequential", 100, ExecutionMode::Sequential, 0);
    benchWorld2D("Sequential", 1000, ExecutionMode::Sequential, 0);
    benchWorld2D("Sequential", 5000, ExecutionMode::Sequential, 0, 20);
    benchWorld2D("Parallel", 1000, ExecutionMode::Parallel, 4);
    benchWorld2D("Parallel", 5000, ExecutionMode::Parallel, 4, 20);
    benchWorld2D("Parallel", 5000, ExecutionMode::Parallel, 8, 20);
    benchWorld2D("Deterministic", 1000, ExecutionMode::Deterministic, 4);

    std::puts("=== 3D PhysicsWorld ===");
    benchWorld3D("Sequential", 100, ExecutionMode::Sequential, 0);
    benchWorld3D("Sequential", 1000, ExecutionMode::Sequential, 0);
    benchWorld3D("Sequential", 5000, ExecutionMode::Sequential, 0, 15);
    benchWorld3D("Parallel", 1000, ExecutionMode::Parallel, 4);
    benchWorld3D("Parallel", 5000, ExecutionMode::Parallel, 4, 15);
    benchWorld3D("Parallel", 5000, ExecutionMode::Parallel, 8, 15);
    benchWorld3D("Deterministic", 1000, ExecutionMode::Deterministic, 4);

    std::puts("=== 3D Batch Raycast ===");
    benchRaycast3D(2000, 10000, ExecutionMode::Sequential, 0);
    benchRaycast3D(2000, 10000, ExecutionMode::Parallel, 4);
    benchRaycast3D(2000, 10000, ExecutionMode::Parallel, 8);
    return 0;
}
