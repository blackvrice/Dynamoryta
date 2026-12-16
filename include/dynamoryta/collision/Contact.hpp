#pragma once
// 접촉점 · 접촉 다양체 공개 타입 (collision 모듈).
// 2D (최대 2점) 와 3D (최대 4점) 의 지속 접촉(Persistent Manifold)과 Warm Starting 충격량을 보관한다.

#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Types.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

inline constexpr u32 kMaxContactPoints2D = 2;
inline constexpr u32 kMaxContactPoints3D = 4;

// 정규화된 충돌 쌍 키 (항상 low <= high 순서로 저장)
struct ContactPairKey {
    u64 low = 0;
    u64 high = 0;

    friend constexpr bool operator==(const ContactPairKey&, const ContactPairKey&) noexcept = default;
    friend constexpr auto operator<=>(const ContactPairKey&, const ContactPairKey&) noexcept = default;
};

[[nodiscard]] constexpr ContactPairKey makeContactPairKey(u64 a, u64 b) noexcept {
    return a <= b ? ContactPairKey{a, b} : ContactPairKey{b, a};
}

// ---------------------------------------------------------------- 2D 접촉
struct ContactPoint2D {
    Vec2 worldPointA{};
    Vec2 worldPointB{};
    Vec2 localPointA{};
    Vec2 localPointB{};
    f32 separation = 0.f;      // 음수 = 침투
    u32 featureId = 0;         // Warm Starting 매칭용 특징 ID
    f32 normalImpulse = 0.f;   // 누적 법선 충격량
    f32 tangentImpulse = 0.f;  // 누적 마찰(접선) 충격량
};

struct ContactManifold2D {
    BodyId2D bodyA{};
    BodyId2D bodyB{};
    ColliderId2D colliderA{};
    ColliderId2D colliderB{};
    Vec2 normal{}; // A → B 단위 법선
    ContactPoint2D points[kMaxContactPoints2D]{};
    u32 pointCount = 0;
    f32 friction = 0.f;
    f32 staticFriction = 0.f;
    f32 restitution = 0.f;
    f32 surfaceSpeed = 0.f;
    bool isTrigger = false;
    u32 lifetime = 0; // 지속 프레임 수
};

// ---------------------------------------------------------------- 3D 접촉
struct ContactPoint3D {
    Vec3 worldPointA{};
    Vec3 worldPointB{};
    Vec3 localPointA{};
    Vec3 localPointB{};
    f32 separation = 0.f;       // 음수 = 침투
    u32 featureId = 0;          // Warm Starting 매칭용 특징 ID
    f32 normalImpulse = 0.f;    // 누적 법선 충격량
    f32 tangentImpulse1 = 0.f;  // 접선 1 누적 마찰 충격량
    f32 tangentImpulse2 = 0.f;  // 접선 2 누적 마찰 충격량
};

struct ContactManifold3D {
    BodyId bodyA{};
    BodyId bodyB{};
    ColliderId colliderA{};
    ColliderId colliderB{};
    Vec3 normal{}; // A → B 단위 법선
    ContactPoint3D points[kMaxContactPoints3D]{};
    u32 pointCount = 0;
    f32 friction = 0.f;
    f32 staticFriction = 0.f;
    f32 restitution = 0.f;
    Vec3 surfaceVelocity{};
    bool isTrigger = false;
    u32 lifetime = 0; // 지속 프레임 수
};

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
