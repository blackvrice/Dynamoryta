#pragma once
// 공통 타입 (core 모듈): 핸들 · 오류 · 몸체 종류 · 필터.
//
// 오류 규칙 (Axiontela 와 같다):
//   - 외부 입력 (설명자 · 핸들 · 값) 의 잘못은 Result<T> / Status 로 돌려준다. 예외를 밖으로 던지지 않는다.
//   - ErrorCode 대응: 잘못된 값 → InvalidArgument, 없는 · 지워진 핸들 → NotFound,
//     이벤트 콜백 중 월드 구조 변경 → PermissionDenied ("world is locked"), 지원하지 않는 조합 → Unsupported,
//     용량 초과 → OutOfRange.
//   - 지원하지 않는 기능을 성공처럼 처리하지 않는다.

#include <axiontela/base/Error.hpp>
#include <axiontela/base/Handle.hpp>

#include <dynamoryta/core/Config.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

using axiontela::Error;
using axiontela::ErrorCode;
using axiontela::makeError;
using axiontela::Result;
using PhysicsError = Error;
template <class T>
using PhysicsResult = Result<T>;
using Status = Result<void>;

// 세대 핸들 — 슬롯이 재사용되면 generation 이 바뀌어 옛 핸들은 NotFound 가 된다
using BodyId = axiontela::Handle<struct BodyTag>;
using ColliderId = axiontela::Handle<struct ColliderTag>;
using JointId = axiontela::Handle<struct JointTag>;
using ConstraintId = axiontela::Handle<struct ConstraintTag>;
using ContactId = axiontela::Handle<struct ContactTag>;
using WorldId = axiontela::Handle<struct WorldTag>;
using IslandId = axiontela::Handle<struct IslandTag>;
using BodyId2D = axiontela::Handle<struct Body2DTag>;
using ColliderId2D = axiontela::Handle<struct Collider2DTag>;
using JointId2D = axiontela::Handle<struct Joint2DTag>;

enum class BodyType : u8 {
    Static,    // 움직이지 않는다 (질량 무한)
    Kinematic, // 사용자가 속도 · 위치를 정한다 (질량 무한, 다른 몸체를 민다)
    Dynamic,   // 힘 · 충돌로 움직인다
};

// 충돌 감지 방식 (몸체마다)
enum class MotionQuality : u8 {
    Discrete,   // 이산 감지 + 작은 투기적 (speculative) 접촉 여유
    Continuous, // 속도에 비례한 투기적 접촉 + 정적 · 키네마틱 몸체에 대한 선형 쓸기 (TOI) — 빠른 물체의 터널링 방지
};

// 축별 잠금 (비트). 잠긴 축으로는 움직이거나 돌지 않는다 (월드 축 기준)
enum class AxisLock : u8 {
    None = 0,
    X = 1,
    Y = 2,
    Z = 4,
    All = 7,
};
[[nodiscard]] constexpr AxisLock operator|(AxisLock a, AxisLock b) noexcept {
    return static_cast<AxisLock>(static_cast<u8>(a) | static_cast<u8>(b));
}
[[nodiscard]] constexpr bool hasAxis(AxisLock set, AxisLock axis) noexcept {
    return (static_cast<u8>(set) & static_cast<u8>(axis)) != 0;
}

// 충돌 필터: 두 몸체는 (a.layer & b.mask) != 0 && (b.layer & a.mask) != 0 일 때만 충돌한다 (Sandbox core.collider 와 같은
// 규칙). group 이 0 이 아니고 같으면: 양수 → 항상 충돌, 음수 → 절대 충돌하지 않음 (layer · mask 보다 먼저).
struct CollisionFilter {
    u32 layer = 1;
    u32 mask = 0xFFFF'FFFFu;
    i32 group = 0;

    friend constexpr bool operator==(const CollisionFilter&, const CollisionFilter&) noexcept = default;
};
[[nodiscard]] constexpr bool shouldCollide(const CollisionFilter& a, const CollisionFilter& b) noexcept {
    if (a.group != 0 && a.group == b.group) {
        return a.group > 0;
    }
    return (a.layer & b.mask) != 0 && (b.layer & a.mask) != 0;
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
