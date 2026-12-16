#pragma once
// 물리 설정 · 제한 · 허용 오차 · 통계 (core 모듈).
// NaN · Infinity · 비정상 파라미터 정책: 모든 공개 API 는 입력을 검증해 잘못된 값은 InvalidArgument 로 거부한다.

#include <cmath>

#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Types.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

struct Material;
struct CombinedMaterial;
using MaterialCombineFn = CombinedMaterial (*)(const Material& a, const Material& b, void* user);

// 물리 월드 용량 및 수치 상한
struct PhysicsLimits {
    u32 maxBodies = 1'000'000;
    u32 maxColliders = 2'000'000;
    u32 maxContacts = 2'000'000;
    u32 maxConstraints = 1'000'000;
    u32 maxIslands = 262'144;
    f32 maxLinearSpeed = 500.f;    // m/s
    f32 maxAngularSpeed = 100.f;   // rad/s
    f32 minMass = 1.0e-5f;         // kg
    f32 maxMass = 1.0e9f;          // kg

    friend constexpr bool operator==(const PhysicsLimits&, const PhysicsLimits&) noexcept = default;
};

// 수치 안정성 및 수면/솔버 허용 오차
struct PhysicsTolerance {
    f32 linearSlop = 0.005f;                // 허용 관통 오차 (m)
    f32 angularSlop = 0.034906585f;         // 약 2도 (rad)
    f32 baumgarteFactor = 0.2f;             // 위치 보정 비율 [0, 1]
    f32 maxLinearCorrection = 0.2f;         // 스텝당 최대 위치 보정 (m)
    f32 speculativeDistance = 0.02f;        // 투기적 접촉 여유 거리 (m)
    f32 restitutionThreshold = 1.0f;        // 이 속도(m/s) 아래에서는 반발을 적용하지 않음 (안정적 안착)
    f32 staticFrictionSpeed = 0.05f;        // 정지 마찰 적용 상대 속도 기준 (m/s)
    f32 sleepLinearThreshold = 0.05f;       // 수면 진입 선속도 기준 (m/s)
    f32 sleepAngularThreshold = 0.05f;      // 수면 진입 각속도 기준 (rad/s)
    f32 sleepTimeThreshold = 0.5f;          // 수면 진입까지 유지 시간 (s)
    f32 fatAabbMargin = 0.1f;               // Broad Phase Fat AABB 확장 여유 (m)
    f32 fatAabbVelocityMultiplier = 2.0f;   // 변위 예측 확장 배율
    f32 contactBreakThreshold = 0.02f;      // 지속 접촉점 유지 거리 기준 (m)

    friend constexpr bool operator==(const PhysicsTolerance&, const PhysicsTolerance&) noexcept = default;
};

// 병렬 실행 모드 (v0.2.0 에서는 Sequential 로 동작, v0.3.0 에서 Parallel/Deterministic/Auto 활성)
enum class ExecutionMode : u8 {
    Sequential = 0,     // 단일 스레드 순차 실행
    Parallel = 1,       // 멀티코어 병렬 실행
    Deterministic = 2,  // 워커 수와 무관하게 동일 플랫폼에서 결정론적 결과 보장
    Auto = 3,           // 객체 수에 따라 순차/병렬 자동 선택
};

// 월드 공통 설정
struct PhysicsSettings {
    Vec2 gravity2D{0.f, -9.81f};
    Vec3 gravity3D{0.f, -9.81f, 0.f};
    f32 fixedTimeStep = 1.f / 60.f;  // 고정 시간 간격 (s)
    u32 maxSubSteps = 4;             // step(dt) 누적기 최대 서브스텝 수
    u32 velocityIterations = 8;      // 속도 솔버 반복 횟수
    u32 positionIterations = 3;      // 위치 보정 반복 횟수
    bool allowSleeping = true;       // 수면 허용 여부
    bool warmStarting = true;        // 접촉 충격량 Warm Starting
    bool splitImpulse = true;        // Split Impulse 위치 안정화 (관통 해소 시 에너지 주입 방지)
    ExecutionMode executionMode = ExecutionMode::Sequential;
    u32 workerCount = 0;             // 0 = 순차 또는 자동
    PhysicsLimits limits{};
    PhysicsTolerance tolerance{};
    MaterialCombineFn materialCombineFn = nullptr;
    void* materialCombineUser = nullptr;
};

// 물리 스텝 및 프로파일링 통계
struct PhysicsStatistics {
    u64 stepCount = 0;
    u32 bodyCount = 0;
    u32 staticBodyCount = 0;
    u32 kinematicBodyCount = 0;
    u32 dynamicBodyCount = 0;
    u32 activeBodyCount = 0;
    u32 sleepingBodyCount = 0;
    u32 colliderCount = 0;
    u32 broadPhaseProxyCount = 0;
    u32 broadPhaseCandidateCount = 0;
    u32 narrowPhasePairCount = 0;
    u32 manifoldCount = 0;
    u32 contactPointCount = 0;
    u32 constraintCount = 0;
    u32 islandCount = 0;
    u32 solverIterations = 0;
    u32 workerCount = 0;
    u32 taskCount = 0;

    // 단계별 소요 시간 (밀리초)
    f64 stepTimeMs = 0.0;
    f64 broadPhaseTimeMs = 0.0;
    f64 narrowPhaseTimeMs = 0.0;
    f64 islandBuildTimeMs = 0.0;
    f64 solverTimeMs = 0.0;
    f64 integrateTimeMs = 0.0;

    // 메모리 통계 (바이트)
    usize frameArenaBytesUsed = 0;
    usize frameArenaBytesReserved = 0;
    usize estimatedBodyStorageBytes = 0;
};

// ---------------------------------------------------------------- 입력 검증 도우미
[[nodiscard]] inline bool isValidPositive(f32 v) noexcept {
    return isFinite(v) && v > 0.f;
}
[[nodiscard]] inline bool isValidNonNegative(f32 v) noexcept {
    return isFinite(v) && v >= 0.f;
}
[[nodiscard]] inline bool isValidTransform2(const Transform2& t) noexcept {
    if (!isFinite(t.position) || !isFinite(t.rotation.c) || !isFinite(t.rotation.s)) {
        return false;
    }
    const f32 lenSq = t.rotation.c * t.rotation.c + t.rotation.s * t.rotation.s;
    return lenSq > 1.0e-8f;
}
[[nodiscard]] inline bool isValidTransform3(const Transform3& t) noexcept {
    if (!isFinite(t.position) || !isFinite(t.rotation)) {
        return false;
    }
    const f32 lenSq = t.rotation.x * t.rotation.x + t.rotation.y * t.rotation.y + t.rotation.z * t.rotation.z +
                      t.rotation.w * t.rotation.w;
    return lenSq > 1.0e-8f;
}
[[nodiscard]] inline Quat normalizeSafeQuat(Quat q) noexcept {
    const f32 lenSq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!std::isfinite(lenSq) || lenSq <= 1.0e-12f) {
        return Quat{0.f, 0.f, 0.f, 1.f};
    }
    return normalize(q);
}
[[nodiscard]] inline Rot2 normalizeSafeRot2(Rot2 r) noexcept {
    const f32 lenSq = r.c * r.c + r.s * r.s;
    if (!std::isfinite(lenSq) || lenSq <= 1.0e-12f) {
        return Rot2{1.f, 0.f};
    }
    const f32 inv = 1.f / std::sqrt(lenSq);
    return Rot2{r.c * inv, r.s * inv};
}
[[nodiscard]] inline bool isValidSettings(const PhysicsSettings& s) noexcept {
    return isFinite(s.gravity2D) && isFinite(s.gravity3D) && isValidPositive(s.fixedTimeStep) && s.maxSubSteps >= 1 &&
           s.velocityIterations >= 1 && isValidNonNegative(s.tolerance.linearSlop) &&
           isValidNonNegative(s.tolerance.baumgarteFactor) && s.tolerance.baumgarteFactor <= 1.f &&
           isValidNonNegative(s.tolerance.maxLinearCorrection) && isValidNonNegative(s.tolerance.speculativeDistance) &&
           isValidNonNegative(s.tolerance.fatAabbMargin);
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
