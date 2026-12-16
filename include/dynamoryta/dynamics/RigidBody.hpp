#pragma once
// 2D / 3D 강체(Rigid Body) 및 콜라이더(Collider) 설명자 (dynamics 모듈).
// 하나의 Body 에 여러 Collider 를 연결할 수 있으며, BodyDesc 에 shape 를 지정하면 생성 시 기본 콜라이더가 자동 부착된다.

#include <dynamoryta/collision/Shape2D.hpp>
#include <dynamoryta/collision/Shape3D.hpp>
#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Types.hpp>
#include <dynamoryta/materials/Material.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

// ---------------------------------------------------------------- 2D 콜라이더 · 강체 설명자
struct ColliderDesc2D {
    ShapeRef2D shape;
    Transform2 localTransform{};
    Material material{};
    CollisionFilter filter{};
    bool isTrigger = false; // true = 센서/트리거 (충돌 반응 없이 겹침 이벤트만 발생)
    u64 userData = 0;
};

struct BodyDesc2D {
    BodyType type = BodyType::Dynamic;
    Vec2 position{};
    f32 rotation = 0.f; // 라디안
    Vec2 linearVelocity{};
    f32 angularVelocity = 0.f; // rad/s
    f32 linearDamping = 0.01f;
    f32 angularDamping = 0.01f;
    f32 gravityScale = 1.f;
    bool allowSleep = true;
    bool awake = true;
    bool fixedRotation = false;
    MotionQuality motionQuality = MotionQuality::Discrete;

    // 질량 직접 지정 (overrideMass == true 일 때만 사용, Dynamic 전용)
    bool overrideMass = false;
    f32 mass = 1.f;
    f32 inertia = 1.f;

    // 선택적 기본 콜라이더 (shape != nullptr 이면 Body 생성 시 자동 부착)
    ShapeRef2D shape;
    Transform2 shapeLocalTransform{};
    Material material{};
    CollisionFilter filter{};
    bool isTrigger = false;
    u64 userData = 0;
};

// ---------------------------------------------------------------- 3D 콜라이더 · 강체 설명자
struct ColliderDesc3D {
    ShapeRef3D shape;
    Transform3 localTransform{};
    Material material{};
    CollisionFilter filter{};
    bool isTrigger = false; // true = 센서/트리거
    u64 userData = 0;
};

struct BodyDesc3D {
    BodyType type = BodyType::Dynamic;
    Vec3 position{};
    Quat rotation{}; // 단위 쿼터니언 (기본 항등)
    Vec3 linearVelocity{};
    Vec3 angularVelocity{};
    f32 linearDamping = 0.01f;
    f32 angularDamping = 0.01f;
    f32 gravityScale = 1.f;
    bool allowSleep = true;
    bool awake = true;
    AxisLock linearLock = AxisLock::None;
    AxisLock angularLock = AxisLock::None;
    MotionQuality motionQuality = MotionQuality::Discrete;

    // 질량 직접 지정 (overrideMass == true 일 때만 사용, Dynamic 전용)
    bool overrideMass = false;
    f32 mass = 1.f;
    Vec3 inertiaDiagonal{1.f, 1.f, 1.f}; // 로컬 주축 관성 모멘트

    // 선택적 기본 콜라이더 (shape != nullptr 이면 Body 생성 시 자동 부착)
    ShapeRef3D shape;
    Transform3 shapeLocalTransform{};
    Material material{};
    CollisionFilter filter{};
    bool isTrigger = false;
    u64 userData = 0;
};

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
