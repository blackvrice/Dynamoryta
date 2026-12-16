#pragma once
// 독립 실행 가능한 3D 강체 물리 월드 (world 모듈).
// ECS · 렌더링 · 네트워크 없이 독립적으로 시뮬레이션하며, 여러 월드를 동시에 생성해 각각 실행할 수 있다.

#include <memory>
#include <optional>
#include <span>
#include <vector>

#include <dynamoryta/collision/Contact.hpp>
#include <dynamoryta/collision/Shape3D.hpp>
#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Settings.hpp>
#include <dynamoryta/core/Types.hpp>
#include <dynamoryta/dynamics/RigidBody.hpp>
#include <dynamoryta/query/Query.hpp>
#include <dynamoryta/simulation/CommandBuffer.hpp>
#include <dynamoryta/world/Events.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

class DYNAMORYTA_API PhysicsWorld3D {
public:
    explicit PhysicsWorld3D(const PhysicsSettings& settings = {});
    ~PhysicsWorld3D();
    PhysicsWorld3D(const PhysicsWorld3D&) = delete;
    PhysicsWorld3D& operator=(const PhysicsWorld3D&) = delete;
    PhysicsWorld3D(PhysicsWorld3D&&) noexcept;
    PhysicsWorld3D& operator=(PhysicsWorld3D&&) noexcept;

    // --- 설정 · 상태 ---------------------------------------------------------
    [[nodiscard]] const PhysicsSettings& settings() const noexcept;
    [[nodiscard]] Status setSettings(const PhysicsSettings& settings) noexcept;
    void setGravity(Vec3 gravity) noexcept;
    [[nodiscard]] Vec3 gravity() const noexcept;
    void setEventCallbacks(WorldEventCallbacks3D callbacks);
    [[nodiscard]] bool isLocked() const noexcept;
    [[nodiscard]] PhysicsStatistics statistics() const noexcept;

    // --- 시뮬레이션 ----------------------------------------------------------
    [[nodiscard]] Status applyCommands(const PhysicsCommandBuffer3D& buffer);
    [[nodiscard]] Result<u32> step(f32 dt);
    [[nodiscard]] Status stepFixed(f32 fixedDt);
    void clear();

    // --- 강체(Body) 관리 -----------------------------------------------------
    [[nodiscard]] Result<BodyId> createBody(const BodyDesc3D& desc);
    [[nodiscard]] Status destroyBody(BodyId body);
    [[nodiscard]] bool isValid(BodyId body) const noexcept;
    [[nodiscard]] u32 bodyCount() const noexcept;

    // --- 콜라이더(Collider) 관리 ---------------------------------------------
    [[nodiscard]] Result<ColliderId> addCollider(BodyId body, const ColliderDesc3D& desc);
    [[nodiscard]] Status removeCollider(ColliderId collider);
    [[nodiscard]] bool isValid(ColliderId collider) const noexcept;
    [[nodiscard]] u32 colliderCount() const noexcept;
    [[nodiscard]] Result<BodyId> colliderBody(ColliderId collider) const noexcept;
    [[nodiscard]] Status setColliderMaterial(ColliderId collider, const Material& material) noexcept;
    [[nodiscard]] Status setColliderFilter(ColliderId collider, const CollisionFilter& filter) noexcept;
    [[nodiscard]] Result<Aabb3> colliderBounds(ColliderId collider) const noexcept;

    // --- 강체 속성 조회 · 변경 -----------------------------------------------
    [[nodiscard]] Result<BodyType> bodyType(BodyId body) const noexcept;
    [[nodiscard]] Result<Transform3> transform(BodyId body) const noexcept;
    [[nodiscard]] Result<Vec3> position(BodyId body) const noexcept;
    [[nodiscard]] Result<Quat> rotation(BodyId body) const noexcept;
    [[nodiscard]] Result<Vec3> linearVelocity(BodyId body) const noexcept;
    [[nodiscard]] Result<Vec3> angularVelocity(BodyId body) const noexcept;
    [[nodiscard]] Result<f32> mass(BodyId body) const noexcept;
    [[nodiscard]] Result<Mat3> worldInverseInertia(BodyId body) const noexcept;
    [[nodiscard]] Result<bool> isAwake(BodyId body) const noexcept;
    [[nodiscard]] Result<bool> isActive(BodyId body) const noexcept;
    [[nodiscard]] Result<u64> userData(BodyId body) const noexcept;

    [[nodiscard]] Status teleport(BodyId body, Vec3 position, Quat rotation);
    [[nodiscard]] Status setLinearVelocity(BodyId body, Vec3 velocity) noexcept;
    [[nodiscard]] Status setAngularVelocity(BodyId body, Vec3 omega) noexcept;
    [[nodiscard]] Status applyForce(BodyId body, Vec3 force) noexcept;
    [[nodiscard]] Status applyForceAtPoint(BodyId body, Vec3 force, Vec3 worldPoint) noexcept;
    [[nodiscard]] Status applyTorque(BodyId body, Vec3 torque) noexcept;
    [[nodiscard]] Status applyLinearImpulse(BodyId body, Vec3 impulse) noexcept;
    [[nodiscard]] Status applyImpulseAtPoint(BodyId body, Vec3 impulse, Vec3 worldPoint) noexcept;
    [[nodiscard]] Status applyAngularImpulse(BodyId body, Vec3 impulse) noexcept;
    [[nodiscard]] Status wakeUp(BodyId body) noexcept;
    [[nodiscard]] Status sleep(BodyId body) noexcept;
    [[nodiscard]] Status setActive(BodyId body, bool active);

    // --- 접촉 다양체 조회 ----------------------------------------------------
    [[nodiscard]] std::span<const ContactManifold3D> contactManifolds() const noexcept;

    // --- 공간 질의 (Query) ---------------------------------------------------
    [[nodiscard]] std::optional<RaycastHit3D> raycastClosest(Vec3 origin, Vec3 direction, f32 maxDistance,
                                                             const QueryFilter3D& filter = {}) const;
    [[nodiscard]] bool raycastAny(Vec3 origin, Vec3 direction, f32 maxDistance,
                                  const QueryFilter3D& filter = {}) const;
    [[nodiscard]] usize raycastAll(Vec3 origin, Vec3 direction, f32 maxDistance, std::span<RaycastHit3D> outHits,
                                   const QueryFilter3D& filter = {}) const;
    [[nodiscard]] std::vector<RaycastHit3D> raycastAll(Vec3 origin, Vec3 direction, f32 maxDistance,
                                                       const QueryFilter3D& filter = {}) const;

    [[nodiscard]] usize overlapAabb(const Aabb3& aabb, std::span<OverlapHit3D> outHits,
                                    const QueryFilter3D& filter = {}) const;
    [[nodiscard]] usize overlapSphere(Vec3 center, f32 radius, std::span<OverlapHit3D> outHits,
                                      const QueryFilter3D& filter = {}) const;
    [[nodiscard]] usize overlapBox(const Transform3& xf, Vec3 halfExtents, std::span<OverlapHit3D> outHits,
                                   const QueryFilter3D& filter = {}) const;
    [[nodiscard]] std::optional<ShapeCastHit3D> shapeCast(const Shape3D& shape, const Transform3& startXf,
                                                          Vec3 displacement, const QueryFilter3D& filter = {}) const;
    [[nodiscard]] std::optional<ClosestPointHit3D> closestPoint(Vec3 point, f32 maxDistance,
                                                                const QueryFilter3D& filter = {}) const;

    // 배치 공간 질의 (v0.3.0 병렬 처리 지원)
    void batchRaycastClosest(std::span<const Ray3D> rays, std::span<std::optional<RaycastHit3D>> outHits,
                             const QueryFilter3D& filter = {}) const;
    void batchClosestPoint(std::span<const Vec3> points, f32 maxDistance,
                           std::span<std::optional<ClosestPointHit3D>> outHits,
                           const QueryFilter3D& filter = {}) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
