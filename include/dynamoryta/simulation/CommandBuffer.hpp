#pragma once
// 지연 물리 명령 버퍼 (simulation 모듈).
// 물리 스텝 도중 또는 외부 병렬 작업에서 World 구조를 직접 수정하지 않고 명령을 기록한 뒤,
// 안전한 시점에 논리적 순서로 일괄 적용한다.

#include <algorithm>
#include <vector>

#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Types.hpp>
#include <dynamoryta/dynamics/RigidBody.hpp>
#include <dynamoryta/materials/Material.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

enum class PhysicsCommandKind : u8 {
    CreateBody,
    DestroyBody,
    AddCollider,
    RemoveCollider,
    ApplyForce,
    ApplyForceAtPoint,
    ApplyTorque,
    ApplyLinearImpulse,
    ApplyImpulseAtPoint,
    ApplyAngularImpulse,
    Teleport,
    SetLinearVelocity,
    SetAngularVelocity,
    WakeUp,
    Sleep,
    SetActive,
    SetColliderMaterial,
    SetColliderFilter,
};

// ---------------------------------------------------------------- 2D 지연 명령
struct PhysicsCommand2D {
    PhysicsCommandKind kind = PhysicsCommandKind::ApplyForce;
    u64 sequenceKey = 0; // 결정론적 정렬용 선택적 논리 키
    BodyId2D body{};
    ColliderId2D collider{};
    BodyDesc2D bodyDesc{};
    ColliderDesc2D colliderDesc{};
    Vec2 vecA{};
    Vec2 vecB{};
    f32 scalar = 0.f;
    bool flag = false;
    Material material{};
    CollisionFilter filter{};
};

class PhysicsCommandBuffer2D {
public:
    void clear() noexcept { m_commands.clear(); }
    void reserve(usize count) { m_commands.reserve(count); }
    [[nodiscard]] usize size() const noexcept { return m_commands.size(); }
    [[nodiscard]] bool empty() const noexcept { return m_commands.empty(); }
    [[nodiscard]] const std::vector<PhysicsCommand2D>& commands() const noexcept { return m_commands; }

    // 결정론적 논리 순서(sequenceKey 오름차순, 동일 키는 기록 순서 유지)로 정렬
    void sortBySequenceKey() {
        std::stable_sort(m_commands.begin(), m_commands.end(),
                         [](const PhysicsCommand2D& a, const PhysicsCommand2D& b) { return a.sequenceKey < b.sequenceKey; });
    }

    void createBody(const BodyDesc2D& desc, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::CreateBody;
        c.sequenceKey = seq;
        c.bodyDesc = desc;
        m_commands.push_back(std::move(c));
    }
    void destroyBody(BodyId2D body, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::DestroyBody;
        c.sequenceKey = seq;
        c.body = body;
        m_commands.push_back(c);
    }
    void addCollider(BodyId2D body, const ColliderDesc2D& desc, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::AddCollider;
        c.sequenceKey = seq;
        c.body = body;
        c.colliderDesc = desc;
        m_commands.push_back(std::move(c));
    }
    void removeCollider(ColliderId2D collider, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::RemoveCollider;
        c.sequenceKey = seq;
        c.collider = collider;
        m_commands.push_back(c);
    }
    void applyForce(BodyId2D body, Vec2 force, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::ApplyForce;
        c.sequenceKey = seq;
        c.body = body;
        c.vecA = force;
        m_commands.push_back(c);
    }
    void applyLinearImpulse(BodyId2D body, Vec2 impulse, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::ApplyLinearImpulse;
        c.sequenceKey = seq;
        c.body = body;
        c.vecA = impulse;
        m_commands.push_back(c);
    }
    void applyTorque(BodyId2D body, f32 torque, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::ApplyTorque;
        c.sequenceKey = seq;
        c.body = body;
        c.scalar = torque;
        m_commands.push_back(c);
    }
    void teleport(BodyId2D body, Vec2 position, f32 rotation, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::Teleport;
        c.sequenceKey = seq;
        c.body = body;
        c.vecA = position;
        c.scalar = rotation;
        m_commands.push_back(c);
    }
    void setLinearVelocity(BodyId2D body, Vec2 velocity, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::SetLinearVelocity;
        c.sequenceKey = seq;
        c.body = body;
        c.vecA = velocity;
        m_commands.push_back(c);
    }
    void setAngularVelocity(BodyId2D body, f32 omega, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::SetAngularVelocity;
        c.sequenceKey = seq;
        c.body = body;
        c.scalar = omega;
        m_commands.push_back(c);
    }
    void wakeUp(BodyId2D body, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::WakeUp;
        c.sequenceKey = seq;
        c.body = body;
        m_commands.push_back(c);
    }
    void sleep(BodyId2D body, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::Sleep;
        c.sequenceKey = seq;
        c.body = body;
        m_commands.push_back(c);
    }
    void setActive(BodyId2D body, bool active, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::SetActive;
        c.sequenceKey = seq;
        c.body = body;
        c.flag = active;
        m_commands.push_back(c);
    }
    void setColliderMaterial(ColliderId2D collider, const Material& mat, u64 seq = 0) {
        PhysicsCommand2D c{};
        c.kind = PhysicsCommandKind::SetColliderMaterial;
        c.sequenceKey = seq;
        c.collider = collider;
        c.material = mat;
        m_commands.push_back(c);
    }

private:
    std::vector<PhysicsCommand2D> m_commands;
};

// ---------------------------------------------------------------- 3D 지연 명령
struct PhysicsCommand3D {
    PhysicsCommandKind kind = PhysicsCommandKind::ApplyForce;
    u64 sequenceKey = 0;
    BodyId body{};
    ColliderId collider{};
    BodyDesc3D bodyDesc{};
    ColliderDesc3D colliderDesc{};
    Vec3 vecA{};
    Vec3 vecB{};
    Quat quat{};
    bool flag = false;
    Material material{};
    CollisionFilter filter{};
};

class PhysicsCommandBuffer3D {
public:
    void clear() noexcept { m_commands.clear(); }
    void reserve(usize count) { m_commands.reserve(count); }
    [[nodiscard]] usize size() const noexcept { return m_commands.size(); }
    [[nodiscard]] bool empty() const noexcept { return m_commands.empty(); }
    [[nodiscard]] const std::vector<PhysicsCommand3D>& commands() const noexcept { return m_commands; }

    void sortBySequenceKey() {
        std::stable_sort(m_commands.begin(), m_commands.end(),
                         [](const PhysicsCommand3D& a, const PhysicsCommand3D& b) { return a.sequenceKey < b.sequenceKey; });
    }

    void createBody(const BodyDesc3D& desc, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::CreateBody;
        c.sequenceKey = seq;
        c.bodyDesc = desc;
        m_commands.push_back(std::move(c));
    }
    void destroyBody(BodyId body, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::DestroyBody;
        c.sequenceKey = seq;
        c.body = body;
        m_commands.push_back(c);
    }
    void addCollider(BodyId body, const ColliderDesc3D& desc, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::AddCollider;
        c.sequenceKey = seq;
        c.body = body;
        c.colliderDesc = desc;
        m_commands.push_back(std::move(c));
    }
    void removeCollider(ColliderId collider, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::RemoveCollider;
        c.sequenceKey = seq;
        c.collider = collider;
        m_commands.push_back(c);
    }
    void applyForce(BodyId body, Vec3 force, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::ApplyForce;
        c.sequenceKey = seq;
        c.body = body;
        c.vecA = force;
        m_commands.push_back(c);
    }
    void applyLinearImpulse(BodyId body, Vec3 impulse, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::ApplyLinearImpulse;
        c.sequenceKey = seq;
        c.body = body;
        c.vecA = impulse;
        m_commands.push_back(c);
    }
    void applyTorque(BodyId body, Vec3 torque, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::ApplyTorque;
        c.sequenceKey = seq;
        c.body = body;
        c.vecA = torque;
        m_commands.push_back(c);
    }
    void teleport(BodyId body, Vec3 position, Quat rotation, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::Teleport;
        c.sequenceKey = seq;
        c.body = body;
        c.vecA = position;
        c.quat = rotation;
        m_commands.push_back(c);
    }
    void setLinearVelocity(BodyId body, Vec3 velocity, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::SetLinearVelocity;
        c.sequenceKey = seq;
        c.body = body;
        c.vecA = velocity;
        m_commands.push_back(c);
    }
    void setAngularVelocity(BodyId body, Vec3 omega, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::SetAngularVelocity;
        c.sequenceKey = seq;
        c.body = body;
        c.vecA = omega;
        m_commands.push_back(c);
    }
    void wakeUp(BodyId body, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::WakeUp;
        c.sequenceKey = seq;
        c.body = body;
        m_commands.push_back(c);
    }
    void sleep(BodyId body, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::Sleep;
        c.sequenceKey = seq;
        c.body = body;
        m_commands.push_back(c);
    }
    void setActive(BodyId body, bool active, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::SetActive;
        c.sequenceKey = seq;
        c.body = body;
        c.flag = active;
        m_commands.push_back(c);
    }
    void setColliderMaterial(ColliderId collider, const Material& mat, u64 seq = 0) {
        PhysicsCommand3D c{};
        c.kind = PhysicsCommandKind::SetColliderMaterial;
        c.sequenceKey = seq;
        c.collider = collider;
        c.material = mat;
        m_commands.push_back(c);
    }

private:
    std::vector<PhysicsCommand3D> m_commands;
};

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
