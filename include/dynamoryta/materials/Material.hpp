#pragma once
// 물리 재질 (materials 모듈). 콜라이더 (몸체의 모양, 또는 복합 모양의 자식) 마다 둔다.
//
// 혼합: 두 재질의 마찰 · 반발 계수를 정하는 규칙. 두 쪽 규칙이 다르면 우선순위가 높은 쪽
// (Average < Minimum < Multiply < Maximum) 을 쓴다 (PhysX 와 같은 관례). 월드에 사용자 혼합 함수
// (MaterialCombineFn) 를 두면 그것이 모든 규칙보다 먼저다.

#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Math.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

enum class CombineMode : u8 {
    Average = 0,
    Minimum = 1,
    Multiply = 2,
    Maximum = 3,
};

struct Material {
    f32 staticFriction = 0.6f;   // 상대 미끄럼 속도가 작을 때 (kStaticFrictionSpeed 아래) 쓰는 마찰 계수 [0, ∞)
    f32 dynamicFriction = 0.5f;  // 미끄러질 때의 마찰 계수 [0, ∞)
    f32 rollingFriction = 0.f;   // 구름 마찰 계수 [0, ∞)
    f32 restitution = 0.f;       // 반발 계수 [0, 1]
    f32 density = 1000.f;        // kg/m³ (2D 는 kg/m²) — 질량 자동 계산에 쓴다 (> 0)
    Vec3 surfaceVelocity{};      // 접촉면 위의 표면 속도 (컨베이어 벨트). 모양의 로컬 좌표. 2D 는 x, y 만
    CombineMode frictionCombine = CombineMode::Average;
    CombineMode restitutionCombine = CombineMode::Maximum;

    friend constexpr bool operator==(const Material&, const Material&) noexcept = default;
};

// 재질 파라미터 유효성 검증 (NaN · Infinity · 음수 마찰/밀도 · 반발 범위 밖 거부)
[[nodiscard]] inline bool isValidMaterial(const Material& m) noexcept {
    return isFinite(m.staticFriction) && m.staticFriction >= 0.f && isFinite(m.dynamicFriction) &&
           m.dynamicFriction >= 0.f && isFinite(m.rollingFriction) && m.rollingFriction >= 0.f &&
           isFinite(m.restitution) && m.restitution >= 0.f && m.restitution <= 1.f && isFinite(m.density) &&
           m.density > 0.f && isFinite(m.surfaceVelocity);
}

// 혼합 결과 (접촉 하나에 쓰는 값)
struct CombinedMaterial {
    f32 staticFriction = 0.f;
    f32 dynamicFriction = 0.f;
    f32 restitution = 0.f;
};

// 사용자 혼합 함수 — 월드 설정. 스텝 중 (여러 Worker 에서 동시에) 불린다: 순수 함수여야 한다.
using MaterialCombineFn = CombinedMaterial (*)(const Material& a, const Material& b, void* user);

[[nodiscard]] constexpr f32 combineValues(f32 a, f32 b, CombineMode mode) noexcept {
    switch (mode) {
    case CombineMode::Average:
        return (a + b) * 0.5f;
    case CombineMode::Minimum:
        return a < b ? a : b;
    case CombineMode::Multiply:
        return a * b;
    case CombineMode::Maximum:
        return a > b ? a : b;
    }
    return (a + b) * 0.5f;
}

[[nodiscard]] constexpr CombinedMaterial combineMaterials(const Material& a, const Material& b) noexcept {
    const CombineMode fm = a.frictionCombine > b.frictionCombine ? a.frictionCombine : b.frictionCombine;
    const CombineMode rm = a.restitutionCombine > b.restitutionCombine ? a.restitutionCombine : b.restitutionCombine;
    return {combineValues(a.staticFriction, b.staticFriction, fm), combineValues(a.dynamicFriction, b.dynamicFriction, fm),
            combineValues(a.restitution, b.restitution, rm)};
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
