#pragma once
// 충돌 · 트리거 · 수면 이벤트 (world 모듈).
//
// 안전성 계약:
//   - 모든 이벤트는 물리 스텝 내부 계산이 끝난 뒤 안전한 시점에 전달된다.
//   - 콜백 실행 중 World 는 잠금 상태(isLocked() == true)이며, Body/Collider 생성·삭제 시도 시
//     ErrorCode::PermissionDenied 를 반환한다. (지연 명령 버퍼 사용 권장)

#include <functional>

#include <dynamoryta/collision/Contact.hpp>
#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Types.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

enum class CollisionEventKind : u8 {
    Begin = 0,
    Stay = 1,
    End = 2,
};

enum class TriggerEventKind : u8 {
    Enter = 0,
    Stay = 1,
    Exit = 2,
};

enum class BodySleepEventKind : u8 {
    Sleep = 0,
    Wake = 1,
};

// ---------------------------------------------------------------- 2D 이벤트
struct CollisionEvent2D {
    CollisionEventKind kind = CollisionEventKind::Begin;
    BodyId2D bodyA{};
    BodyId2D bodyB{};
    ColliderId2D colliderA{};
    ColliderId2D colliderB{};
    Vec2 normal{};
    f32 maxPenetration = 0.f;
    f32 totalNormalImpulse = 0.f;
    u32 pointCount = 0;
};

struct TriggerEvent2D {
    TriggerEventKind kind = TriggerEventKind::Enter;
    BodyId2D triggerBody{};
    ColliderId2D triggerCollider{};
    BodyId2D otherBody{};
    ColliderId2D otherCollider{};
};

struct BodySleepEvent2D {
    BodySleepEventKind kind = BodySleepEventKind::Sleep;
    BodyId2D body{};
};

struct WorldEventCallbacks2D {
    std::function<void(const CollisionEvent2D&)> onCollision;
    std::function<void(const TriggerEvent2D&)> onTrigger;
    std::function<void(const BodySleepEvent2D&)> onBodySleep;
};

// ---------------------------------------------------------------- 3D 이벤트
struct CollisionEvent3D {
    CollisionEventKind kind = CollisionEventKind::Begin;
    BodyId bodyA{};
    BodyId bodyB{};
    ColliderId colliderA{};
    ColliderId colliderB{};
    Vec3 normal{};
    f32 maxPenetration = 0.f;
    f32 totalNormalImpulse = 0.f;
    u32 pointCount = 0;
};

struct TriggerEvent3D {
    TriggerEventKind kind = TriggerEventKind::Enter;
    BodyId triggerBody{};
    ColliderId triggerCollider{};
    BodyId otherBody{};
    ColliderId otherCollider{};
};

struct BodySleepEvent3D {
    BodySleepEventKind kind = BodySleepEventKind::Sleep;
    BodyId body{};
};

struct WorldEventCallbacks3D {
    std::function<void(const CollisionEvent3D&)> onCollision;
    std::function<void(const TriggerEvent3D&)> onTrigger;
    std::function<void(const BodySleepEvent3D&)> onBodySleep;
};

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
