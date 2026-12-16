#pragma once
// 독립 실행 가능한 2D 강체 물리 월드 (world 모듈).
// ECS · 렌더링 · 네트워크 없이 독립적으로 시뮬레이션하며, 여러 월드를 동시에 생성해 각각 실행할 수 있다.

#include <memory>
#include <optional>
#include <span>
#include <vector>

#include <dynamoryta/collision/Contact.hpp>
#include <dynamoryta/collision/Shape2D.hpp>
#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Settings.hpp>
#include <dynamoryta/core/Types.hpp>
#include <dynamoryta/dynamics/RigidBody.hpp>
#include <dynamoryta/query/Query.hpp>
#include <dynamoryta/simulation/CommandBuffer.hpp>
#include <dynamoryta/world/Events.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

class DYNAMORYTA_API PhysicsWorld2D {
public:
    explicit PhysicsWorld2D(const PhysicsSettings& settings = {});
    ~PhysicsWorld2D();
    PhysicsWorld2D(const PhysicsWorld2D&) = delete;
    PhysicsWorld2D& operator=(const PhysicsWorld2D&) = delete;
    PhysicsWorld2D(PhysicsWorld2D&&) noexcept;
    PhysicsWorld2D& operator=(PhysicsWorld2D&&) noexcept;

    // --- 설정 · 상태 ---------------------------------------------------------
    [[nodiscard]] const PhysicsSettings& settings() const noexcept;
    [[nodiscard]] Status setSettings(const PhysicsSettings& settings) noexcept;
    void setGravity(Vec2 gravity) noexcept;
    [[nodiscard]] Vec2 gravity() const noexcept;
    void setEventCallbacks(WorldEventCallbacks2D callbacks);
    [[nodiscard]] bool isLocked() const noexcept;
    [[nodiscard]] PhysicsStatistics statistics() const noexcept;

    // --- 시뮬레이션 ----------------------------------------------------------
    // 지연 명령 버퍼를 안전한 시점에 논리적 순서로 일괄 적용한다.
    [[nodiscard]] Status applyCommands(const PhysicsCommandBuffer2D& buffer);
    // 가변 dt 를 내부 고정 시간 간격 누적기(fixedTimeStep, maxSubSteps)로 스텝한다.
    // 반환: 실제 실행된 서브스텝 수.
    [[nodiscard]] Result<u32> step(f32 dt);
    // 정확히 1회 고정 시간 간격으로 스텝한다.
    [[nodiscard]] Status stepFixed(f32 fixedDt);
    void clear();

    // --- 강체(Body) 관리 -----------------------------------------------------
    [[nodiscard]] Result<BodyId2D> createBody(const BodyDesc2D& desc);
    [[nodiscard]] Status destroyBody(BodyId2D body);
    [[nodiscard]] bool isValid(BodyId2D body) const noexcept;
    [[nodiscard]] u32 bodyCount() const noexcept;

    // --- 콜라이더(Collider) 관리 ---------------------------------------------
    [[nodiscard]] Result<ColliderId2D> addCollider(BodyId2D body, const ColliderDesc2D& desc);
    [[nodiscard]] Status removeCollider(ColliderId2D collider);
    [[nodiscard]] bool isValid(ColliderId2D collider) const noexcept;
    [[nodiscard]] u32 colliderCount() const noexcept;
    [[nodiscard]] Result<BodyId2D> colliderBody(ColliderId2D collider) const noexcept;
    [[nodiscard]] Status setColliderMaterial(ColliderId2D collider, const Material& material) noexcept;
    [[nodiscard]] Status setColliderFilter(ColliderId2D collider, const CollisionFilter& filter) noexcept;
    [[nodiscard]] Result<Aabb2> colliderBounds(ColliderId2D collider) const noexcept;

    // --- 강체 속성 조회 · 변경 -----------------------------------------------
    [[nodiscard]] Result<BodyType> bodyType(BodyId2D body) const noexcept;
    [[nodiscard]] Result<Transform2> transform(BodyId2D body) const noexcept;
    [[nodiscard]] Result<Vec2> position(BodyId2D body) const noexcept;
    [[nodiscard]] Result<f32> rotation(BodyId2D body) const noexcept;
    [[nodiscard]] Result<Vec2> linearVelocity(BodyId2D body) const noexcept;
    [[nodiscard]] Result<f32> angularVelocity(BodyId2D body) const noexcept;
    [[nodiscard]] Result<f32> mass(BodyId2D body) const noexcept;
    [[nodiscard]] Result<f32> inertia(BodyId2D body) const noexcept;
    [[nodiscard]] Result<bool> isAwake(BodyId2D body) const noexcept;
    [[nodiscard]] Result<bool> isActive(BodyId2D body) const noexcept;
    [[nodiscard]] Result<u64> userData(BodyId2D body) const noexcept;

    [[nodiscard]] Status teleport(BodyId2D body, Vec2 position, f32 rotation);
    [[nodiscard]] Status setLinearVelocity(BodyId2D body, Vec2 velocity) noexcept;
    [[nodiscard]] Status setAngularVelocity(BodyId2D body, f32 omega) noexcept;
    [[nodiscard]] Status applyForce(BodyId2D body, Vec2 force) noexcept;
    [[nodiscard]] Status applyForceAtPoint(BodyId2D body, Vec2 force, Vec2 worldPoint) noexcept;
    [[nodiscard]] Status applyTorque(BodyId2D body, f32 torque) noexcept;
    [[nodiscard]] Status applyLinearImpulse(BodyId2D body, Vec2 impulse) noexcept;
    [[nodiscard]] Status applyImpulseAtPoint(BodyId2D body, Vec2 impulse, Vec2 worldPoint) noexcept;
    [[nodiscard]] Status applyAngularImpulse(BodyId2D body, f32 impulse) noexcept;
    [[nodiscard]] Status wakeUp(BodyId2D body) noexcept;
    [[nodiscard]] Status sleep(BodyId2D body) noexcept;
    [[nodiscard]] Status setActive(BodyId2D body, bool active);

    // --- 접촉 다양체 조회 ----------------------------------------------------
    [[nodiscard]] std::span<const ContactManifold2D> contactManifolds() const noexcept;

    // --- 공간 질의 (Query) ---------------------------------------------------
    [[nodiscard]] std::optional<RaycastHit2D> raycastClosest(Vec2 origin, Vec2 direction, f32 maxDistance,
                                                             const QueryFilter2D& filter = {}) const;
    [[nodiscard]] bool raycastAny(Vec2 origin, Vec2 direction, f32 maxDistance,
                                  const QueryFilter2D& filter = {}) const;
    // 거리 오름차순 정렬 보장. 호출자 버퍼에 쓰고 기록한 개수를 반환한다.
    [[nodiscard]] usize raycastAll(Vec2 origin, Vec2 direction, f32 maxDistance, std::span<RaycastHit2D> outHits,
                                   const QueryFilter2D& filter = {}) const;
    [[nodiscard]] std::vector<RaycastHit2D> raycastAll(Vec2 origin, Vec2 direction, f32 maxDistance,
                                                       const QueryFilter2D& filter = {}) const;

    [[nodiscard]] usize overlapAabb(const Aabb2& aabb, std::span<OverlapHit2D> outHits,
                                    const QueryFilter2D& filter = {}) const;
    [[nodiscard]] usize overlapCircle(Vec2 center, f32 radius, std::span<OverlapHit2D> outHits,
                                      const QueryFilter2D& filter = {}) const;
    [[nodiscard]] usize overlapBox(const Transform2& xf, Vec2 halfExtents, std::span<OverlapHit2D> outHits,
                                   const QueryFilter2D& filter = {}) const;
    [[nodiscard]] std::optional<ShapeCastHit2D> shapeCast(const Shape2D& shape, const Transform2& startXf,
                                                          Vec2 displacement, const QueryFilter2D& filter = {}) const;
    [[nodiscard]] std::optional<ClosestPointHit2D> closestPoint(Vec2 point, f32 maxDistance,
                                                                const QueryFilter2D& filter = {}) const;

    // 배치 공간 질의 (v0.3.0 병렬 처리 지원)
    void batchRaycastClosest(std::span<const Ray2D> rays, std::span<std::optional<RaycastHit2D>> outHits,
                             const QueryFilter2D& filter = {}) const;
    void batchClosestPoint(std::span<const Vec2> points, f32 maxDistance,
                           std::span<std::optional<ClosestPointHit2D>> outHits,
                           const QueryFilter2D& filter = {}) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
