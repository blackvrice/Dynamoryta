// 3D 강체 물리 월드 구현 (world 모듈).
// 기존 src/collision/Gjk3D · Contact3D 와 Axiontela SlotMap · SmallVector · Arena · Stopwatch 를 통합한다.

#include <dynamoryta/world/PhysicsWorld3D.hpp>
#include <dynamoryta/spatial/BroadPhase.hpp>

#include <algorithm>
#include <cmath>
#include <unordered_map>

#include <axiontela/collections/SmallVector.hpp>
#include <axiontela/collections/SlotMap.hpp>
#include <axiontela/memory/Arena.hpp>
#include <axiontela/time/Stopwatch.hpp>

#include "collision/Contact3D.hpp"
#include "collision/Gjk3D.hpp"

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

namespace {

struct PairKeyHash3D {
    usize operator()(const ContactPairKey& k) const noexcept {
        return std::hash<u64>{}(k.low) ^ (std::hash<u64>{}(k.high) * 0x9E37'79B9'7F4A'7C15ull);
    }
};

struct BodyRecord3D {
    BodyId id{};
    BodyType type = BodyType::Dynamic;
    Transform3 xf{};
    Vec3 prevPosition{};
    Vec3 preStepLinearVelocity{};
    Vec3 preStepAngularVelocity{};
    Vec3 localCom{};
    Vec3 linearVelocity{};
    Vec3 angularVelocity{};
    Vec3 pseudoLinearVelocity{};
    Vec3 pseudoAngularVelocity{};
    Vec3 force{};
    Vec3 torque{};

    f32 mass = 0.f;
    f32 invMass = 0.f;
    Mat3 localInvInertia = Mat3::zero();
    Mat3 worldInvInertia = Mat3::zero();

    f32 linearDamping = 0.01f;
    f32 angularDamping = 0.01f;
    f32 gravityScale = 1.f;
    f32 sleepTimer = 0.f;

    bool allowSleep = true;
    bool awake = true;
    bool active = true;
    AxisLock linearLock = AxisLock::None;
    AxisLock angularLock = AxisLock::None;
    bool overrideMass = false;
    f32 customMass = 1.f;
    Vec3 customInertiaDiag{1.f, 1.f, 1.f};
    MotionQuality motionQuality = MotionQuality::Discrete;
    u64 userData = 0;

    axiontela::SmallVector<ColliderId, 4> colliders;

    [[nodiscard]] Vec3 worldCom() const noexcept { return xf.apply(localCom); }

    void updateWorldInertia() noexcept {
        if (type != BodyType::Dynamic || invMass == 0.f) {
            worldInvInertia = Mat3::zero();
            return;
        }
        const Mat3 R = Mat3::fromQuat(xf.rotation);
        worldInvInertia = R * localInvInertia * transpose(R);
        // 월드 축별 회전 잠금 적용
        if (hasAxis(angularLock, AxisLock::X)) {
            worldInvInertia.c0 = {};
            worldInvInertia.c1.x = 0.f;
            worldInvInertia.c2.x = 0.f;
        }
        if (hasAxis(angularLock, AxisLock::Y)) {
            worldInvInertia.c1 = {};
            worldInvInertia.c0.y = 0.f;
            worldInvInertia.c2.y = 0.f;
        }
        if (hasAxis(angularLock, AxisLock::Z)) {
            worldInvInertia.c2 = {};
            worldInvInertia.c0.z = 0.f;
            worldInvInertia.c1.z = 0.f;
        }
    }

    void applyAxisLocksToVelocity() noexcept {
        if (hasAxis(linearLock, AxisLock::X)) {
            linearVelocity.x = 0.f;
            pseudoLinearVelocity.x = 0.f;
        }
        if (hasAxis(linearLock, AxisLock::Y)) {
            linearVelocity.y = 0.f;
            pseudoLinearVelocity.y = 0.f;
        }
        if (hasAxis(linearLock, AxisLock::Z)) {
            linearVelocity.z = 0.f;
            pseudoLinearVelocity.z = 0.f;
        }
        if (hasAxis(angularLock, AxisLock::X)) {
            angularVelocity.x = 0.f;
            pseudoAngularVelocity.x = 0.f;
        }
        if (hasAxis(angularLock, AxisLock::Y)) {
            angularVelocity.y = 0.f;
            pseudoAngularVelocity.y = 0.f;
        }
        if (hasAxis(angularLock, AxisLock::Z)) {
            angularVelocity.z = 0.f;
            pseudoAngularVelocity.z = 0.f;
        }
    }
};

struct ColliderRecord3D {
    ColliderId id{};
    BodyId body{};
    ShapeRef3D shape;
    Transform3 localTransform{};
    Material material{};
    CollisionFilter filter{};
    bool isTrigger = false;
    u64 userData = 0;
    i32 proxyId = kNullProxy;
    Aabb3 worldBounds{};
};

struct CachedContact3D {
    ContactManifold3D manifold{};
    bool activeThisStep = false;
};

struct SolverConstraint3D {
    u32 manifoldIndex = 0;
    BodyId bodyA{};
    BodyId bodyB{};
    Vec3 normal{};
    Vec3 tangent1{};
    Vec3 tangent2{};
    f32 friction = 0.f;
    f32 staticFriction = 0.f;
    f32 restitution = 0.f;
    Vec3 surfaceVelocity{};
    u32 pointCount = 0;
    struct Point {
        Vec3 rA{};
        Vec3 rB{};
        f32 separation = 0.f;
        f32 normalMass = 0.f;
        f32 tangentMass1 = 0.f;
        f32 tangentMass2 = 0.f;
        f32 velocityBias = 0.f;
        f32 positionBias = 0.f;
        f32 normalImpulse = 0.f;
        f32 tangentImpulse1 = 0.f;
        f32 tangentImpulse2 = 0.f;
    } points[kMaxContactPoints3D]{};
};

[[nodiscard]] CombinedMaterial resolveMaterial3D(const PhysicsSettings& settings, const Material& a,
                                                 const Material& b) noexcept {
    if (settings.materialCombineFn != nullptr) {
        return settings.materialCombineFn(a, b, settings.materialCombineUser);
    }
    return combineMaterials(a, b);
}

// 3D 두 모양 충돌 (Convex · Plane · TriangleMesh · HeightField · Compound 전체 지원)
void collideShapes3D(const Shape3D& a, const Transform3& xfA, const Shape3D& b, const Transform3& xfB, f32 speculative,
                     detail::Manifold3& out) {
    out.count = 0;
    const ShapeType3D ta = a.type();
    const ShapeType3D tb = b.type();

    // 1) Compound 분해
    if (ta == ShapeType3D::Compound) {
        const auto& comp = static_cast<const CompoundShape3D&>(a);
        for (const auto& child : comp.children()) {
            detail::Manifold3 sub{};
            collideShapes3D(*child.shape, xfA * child.localTransform, b, xfB, speculative, sub);
            if (sub.count > 0 && (out.count == 0 || sub.points[0].separation < out.points[0].separation)) {
                out = sub;
            }
        }
        return;
    }
    if (tb == ShapeType3D::Compound) {
        const auto& comp = static_cast<const CompoundShape3D&>(b);
        for (const auto& child : comp.children()) {
            detail::Manifold3 sub{};
            collideShapes3D(a, xfA, *child.shape, xfB * child.localTransform, speculative, sub);
            if (sub.count > 0 && (out.count == 0 || sub.points[0].separation < out.points[0].separation)) {
                out = sub;
            }
        }
        return;
    }

    // 2) Convex vs Convex
    if (a.isConvex() && b.isConvex()) {
        detail::collideConvex(detail::makeConvex(a, xfA), detail::makeConvex(b, xfB), speculative, out);
        return;
    }

    // 3) Plane vs Convex
    if (ta == ShapeType3D::Plane && b.isConvex()) {
        const auto& pl = static_cast<const PlaneShape3D&>(a);
        const Vec3 wn = xfA.rotateVec(pl.normal());
        const f32 wd = pl.offset() + dot(wn, xfA.position);
        detail::collidePlane(wn, wd, detail::makeConvex(b, xfB), speculative, out);
        return;
    }
    if (a.isConvex() && tb == ShapeType3D::Plane) {
        const auto& pl = static_cast<const PlaneShape3D&>(b);
        const Vec3 wn = xfB.rotateVec(pl.normal());
        const f32 wd = pl.offset() + dot(wn, xfB.position);
        if (detail::collidePlane(wn, wd, detail::makeConvex(a, xfA), speculative, out)) {
            detail::flipManifold(out);
        }
        return;
    }

    // 4) TriangleMesh vs Convex
    if (ta == ShapeType3D::TriangleMesh && b.isConvex()) {
        const auto& mesh = static_cast<const TriangleMeshShape3D&>(a);
        const auto nodes = mesh.nodes();
        if (nodes.empty()) {
            return;
        }
        const Transform3 bInMesh = inverse(xfA) * xfB;
        const Aabb3 bLocal = transformAabb(b.localBounds(), bInMesh).expanded(speculative);
        const detail::Convex3 convB = detail::makeConvex(b, xfB);
        axiontela::SmallVector<u32, 64> stack;
        stack.push_back(0u);
        while (!stack.empty()) {
            const u32 ni = stack.back();
            stack.pop_back();
            const auto& node = nodes[ni];
            if (!node.bounds.overlaps(bLocal)) {
                continue;
            }
            if (node.triCount > 0) {
                for (u32 i = 0; i < node.triCount; ++i) {
                    const u32 triIdx = mesh.triangleOrder()[node.firstTri + i];
                    Vec3 v0{}, v1{}, v2{};
                    mesh.triangle(triIdx, v0, v1, v2);
                    detail::Manifold3 sub{};
                    if (detail::collideConvex(detail::makeTriangle(v0, v1, v2, xfA), convB, speculative, sub) &&
                        sub.count > 0) {
                        if (out.count == 0 || sub.points[0].separation < out.points[0].separation) {
                            out = sub;
                        }
                    }
                }
            } else {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
        return;
    }
    if (a.isConvex() && tb == ShapeType3D::TriangleMesh) {
        collideShapes3D(b, xfB, a, xfA, speculative, out);
        if (out.count > 0) {
            detail::flipManifold(out);
        }
        return;
    }

    // 5) HeightField vs Convex
    if (ta == ShapeType3D::HeightField && b.isConvex()) {
        const auto& hf = static_cast<const HeightFieldShape3D&>(a);
        const Transform3 bInHf = inverse(xfA) * xfB;
        const Aabb3 bLocal = transformAabb(b.localBounds(), bInHf).expanded(speculative);
        const Vec3 sc = hf.scale();
        const i32 minX = std::max(0, static_cast<i32>(std::floor(bLocal.min.x / sc.x)));
        const i32 maxX = std::min(static_cast<i32>(hf.columns()) - 2, static_cast<i32>(std::floor(bLocal.max.x / sc.x)));
        const i32 minZ = std::max(0, static_cast<i32>(std::floor(bLocal.min.z / sc.z)));
        const i32 maxZ = std::min(static_cast<i32>(hf.rows()) - 2, static_cast<i32>(std::floor(bLocal.max.z / sc.z)));
        const detail::Convex3 convB = detail::makeConvex(b, xfB);
        for (i32 z = minZ; z <= maxZ; ++z) {
            for (i32 x = minX; x <= maxX; ++x) {
                if (hf.cellMaxHeight(static_cast<u32>(x), static_cast<u32>(z)) * sc.y < bLocal.min.y ||
                    hf.cellMinHeight(static_cast<u32>(x), static_cast<u32>(z)) * sc.y > bLocal.max.y) {
                    continue;
                }
                for (u32 k = 0; k < 2; ++k) {
                    Vec3 v0{}, v1{}, v2{};
                    hf.cellTriangle(static_cast<u32>(x), static_cast<u32>(z), k, v0, v1, v2);
                    detail::Manifold3 sub{};
                    if (detail::collideConvex(detail::makeTriangle(v0, v1, v2, xfA), convB, speculative, sub) &&
                        sub.count > 0) {
                        if (out.count == 0 || sub.points[0].separation < out.points[0].separation) {
                            out = sub;
                        }
                    }
                }
            }
        }
        return;
    }
    if (a.isConvex() && tb == ShapeType3D::HeightField) {
        collideShapes3D(b, xfB, a, xfA, speculative, out);
        if (out.count > 0) {
            detail::flipManifold(out);
        }
        return;
    }
}

struct RayHit3Local {
    bool hit = false;
    f32 t = 0.f;
    Vec3 point{};
    Vec3 normal{};
};

bool rayTriangle(Vec3 o, Vec3 d, f32 maxT, Vec3 a, Vec3 b, Vec3 c, f32& tOut, Vec3& nOut) noexcept {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 p = cross(d, ac);
    const f32 det = dot(ab, p);
    if (std::fabs(det) <= 1.0e-10f) {
        return false;
    }
    const f32 invDet = 1.f / det;
    const Vec3 tvec = o - a;
    const f32 u = dot(tvec, p) * invDet;
    if (u < 0.f || u > 1.f) {
        return false;
    }
    const Vec3 q = cross(tvec, ab);
    const f32 v = dot(d, q) * invDet;
    if (v < 0.f || u + v > 1.f) {
        return false;
    }
    const f32 t = dot(ac, q) * invDet;
    if (t < 0.f || t > maxT) {
        return false;
    }
    tOut = t;
    Vec3 n = normalize(cross(ab, ac));
    if (dot(n, d) > 0.f) {
        n = -n;
    }
    nOut = n;
    return true;
}

RayHit3Local raycastShape3D(const Shape3D& shape, const Transform3& xf, Vec3 origin, Vec3 dir, f32 maxT) noexcept {
    RayHit3Local res{};
    if (shape.isConvex()) {
        // 기존 GJK 선형 쓸기(castConvex) 를 점 광선으로 활용 (Sphere 는 해석식으로 더 빠르고 정확)
        if (shape.type() == ShapeType3D::Sphere) {
            const f32 r = static_cast<const SphereShape3D&>(shape).radius();
            const Vec3 o = origin - xf.position;
            const f32 b = dot(o, dir);
            const f32 c = dot(o, o) - r * r;
            if (c <= 0.f) {
                res.hit = true;
                res.t = 0.f;
                res.point = origin;
                res.normal = lengthSquared(o) > 1.0e-12f ? normalize(o) : -dir;
                return res;
            }
            const f32 disc = b * b - c;
            if (disc < 0.f) {
                return res;
            }
            const f32 t = -b - std::sqrt(disc);
            if (t >= 0.f && t <= maxT) {
                res.hit = true;
                res.t = t;
                res.point = origin + dir * t;
                res.normal = normalize(res.point - xf.position);
            }
            return res;
        }
        const detail::CastResult cr =
            detail::castConvex(detail::makePoint(origin), dir * maxT, detail::makeConvex(shape, xf), 1.0e-4f);
        if (cr.hit) {
            res.hit = true;
            res.t = cr.t * maxT;
            res.point = origin + dir * res.t;
            res.normal = lengthSquared(cr.normal) > 1.0e-10f ? -cr.normal : -dir;
        }
        return res;
    }
    if (shape.type() == ShapeType3D::Plane) {
        const auto& pl = static_cast<const PlaneShape3D&>(shape);
        const Vec3 wn = xf.rotateVec(pl.normal());
        const f32 wd = pl.offset() + dot(wn, xf.position);
        const f32 denom = dot(wn, dir);
        if (std::fabs(denom) <= 1.0e-10f) {
            return res;
        }
        const f32 t = (wd - dot(wn, origin)) / denom;
        if (t >= 0.f && t <= maxT) {
            res.hit = true;
            res.t = t;
            res.point = origin + dir * t;
            res.normal = denom < 0.f ? wn : -wn;
        }
        return res;
    }
    if (shape.type() == ShapeType3D::TriangleMesh) {
        const auto& mesh = static_cast<const TriangleMeshShape3D&>(shape);
        const auto nodes = mesh.nodes();
        if (nodes.empty()) {
            return res;
        }
        const Vec3 lo = xf.applyInverse(origin);
        const Vec3 ld = xf.rotateVecInverse(dir);
        const Vec3 invLd = safeInverse(ld);
        f32 bestT = maxT;
        axiontela::SmallVector<u32, 64> stack;
        stack.push_back(0u);
        while (!stack.empty()) {
            const u32 ni = stack.back();
            stack.pop_back();
            f32 tBox = 0.f;
            if (!rayAabb(lo, invLd, bestT, nodes[ni].bounds, tBox)) {
                continue;
            }
            if (nodes[ni].triCount > 0) {
                for (u32 i = 0; i < nodes[ni].triCount; ++i) {
                    Vec3 v0{}, v1{}, v2{};
                    mesh.triangle(mesh.triangleOrder()[nodes[ni].firstTri + i], v0, v1, v2);
                    f32 th = 0.f;
                    Vec3 nh{};
                    if (rayTriangle(lo, ld, bestT, v0, v1, v2, th, nh)) {
                        bestT = th;
                        res.hit = true;
                        res.t = th;
                        res.point = xf.apply(lo + ld * th);
                        res.normal = xf.rotateVec(nh);
                    }
                }
            } else {
                stack.push_back(nodes[ni].left);
                stack.push_back(nodes[ni].right);
            }
        }
        return res;
    }
    if (shape.type() == ShapeType3D::Compound) {
        const auto& comp = static_cast<const CompoundShape3D&>(shape);
        f32 bestT = maxT;
        for (const auto& child : comp.children()) {
            const RayHit3Local h = raycastShape3D(*child.shape, xf * child.localTransform, origin, dir, bestT);
            if (h.hit && (!res.hit || h.t < res.t)) {
                res = h;
                bestT = h.t;
            }
        }
        return res;
    }
    return res;
}

} // namespace

struct PhysicsWorld3D::Impl {
    PhysicsSettings settings{};
    WorldEventCallbacks3D callbacks{};
    bool locked = false;
    f32 accumulator = 0.f;

    axiontela::SlotMap<BodyRecord3D, BodyTag> bodies;
    axiontela::SlotMap<ColliderRecord3D, ColliderTag> colliders;
    std::vector<ColliderId> proxyToCollider;
    DynamicTree3D broadPhase{128};

    std::vector<BroadPhasePair> pairs;
    std::vector<ContactManifold3D> manifolds;
    std::unordered_map<ContactPairKey, CachedContact3D, PairKeyHash3D> contactCache;
    std::vector<CollisionEvent3D> pendingCollisionEvents;
    std::vector<TriggerEvent3D> pendingTriggerEvents;
    std::vector<BodySleepEvent3D> pendingSleepEvents;

    axiontela::Arena frameArena{64 * 1024};
    PhysicsStatistics stats{};

    explicit Impl(const PhysicsSettings& s) : settings(s) {}

    void recomputeBodyMass(BodyRecord3D& body) {
        if (body.type != BodyType::Dynamic) {
            body.mass = 0.f;
            body.invMass = 0.f;
            body.localInvInertia = Mat3::zero();
            body.worldInvInertia = Mat3::zero();
            body.localCom = {};
            return;
        }
        if (body.overrideMass) {
            body.mass = std::clamp(body.customMass, settings.limits.minMass, settings.limits.maxMass);
            body.invMass = 1.f / body.mass;
            body.localCom = {};
            const Vec3 d = body.customInertiaDiag;
            body.localInvInertia = Mat3::diagonal(
                {d.x > 1.0e-8f ? 1.f / d.x : 0.f, d.y > 1.0e-8f ? 1.f / d.y : 0.f, d.z > 1.0e-8f ? 1.f / d.z : 0.f});
            body.updateWorldInertia();
            return;
        }

        f32 totalMass = 0.f;
        Vec3 weightedCom{};
        struct Part {
            f32 m;
            Vec3 c;
            Mat3 inertia;
        };
        axiontela::SmallVector<Part, 8> parts;
        for (const ColliderId cid : body.colliders) {
            const ColliderRecord3D* col = colliders.find(cid);
            if (!col || !col->shape || col->isTrigger) {
                continue;
            }
            const MassProperties3D mp = col->shape->massProperties(col->material.density);
            if (mp.mass <= 0.f) {
                continue;
            }
            const Vec3 c = col->localTransform.apply(mp.centerOfMass);
            const Mat3 R = Mat3::fromQuat(col->localTransform.rotation);
            const Mat3 rotI = R * mp.inertia * transpose(R);
            totalMass += mp.mass;
            weightedCom = weightedCom + c * mp.mass;
            parts.push_back({mp.mass, c, rotI});
        }

        if (totalMass <= 0.f) {
            body.mass = 1.f;
            body.invMass = 1.f;
            body.localCom = {};
            body.localInvInertia = Mat3::identity();
            body.updateWorldInertia();
            return;
        }

        const Vec3 com = weightedCom / totalMass;
        Mat3 totalI = Mat3::zero();
        for (const auto& p : parts) {
            const Vec3 r = p.c - com;
            const f32 r2 = dot(r, r);
            // 평행축 정리: I_total += I_p + m * (|r|^2 * E - r * r^T)
            const Mat3 shift = (Mat3::identity() * r2 - Mat3::outer(r, r)) * p.m;
            totalI = totalI + p.inertia + shift;
        }
        body.mass = std::clamp(totalMass, settings.limits.minMass, settings.limits.maxMass);
        body.invMass = 1.f / body.mass;
        body.localCom = com;
        body.localInvInertia = inverse(totalI);
        body.updateWorldInertia();
    }

    void syncColliderProxy(ColliderRecord3D& col, const BodyRecord3D& body, Vec3 displacement, bool forceReinsert) {
        const Transform3 worldXf = body.xf * col.localTransform;
        col.worldBounds = transformAabb(col.shape->localBounds(), worldXf);
        if (!body.active) {
            if (col.proxyId != kNullProxy) {
                broadPhase.removeProxy(col.proxyId);
                if (static_cast<usize>(col.proxyId) < proxyToCollider.size()) {
                    proxyToCollider[col.proxyId] = {};
                }
                col.proxyId = kNullProxy;
            }
            return;
        }
        if (col.proxyId == kNullProxy || forceReinsert) {
            if (col.proxyId != kNullProxy) {
                broadPhase.removeProxy(col.proxyId);
                if (static_cast<usize>(col.proxyId) < proxyToCollider.size()) {
                    proxyToCollider[col.proxyId] = {};
                }
            }
            col.proxyId = broadPhase.insertProxy(col.worldBounds, col.id.index, settings.tolerance.fatAabbMargin);
            if (static_cast<usize>(col.proxyId) >= proxyToCollider.size()) {
                proxyToCollider.resize(static_cast<usize>(col.proxyId) + 1);
            }
            proxyToCollider[col.proxyId] = col.id;
        } else {
            broadPhase.updateProxy(col.proxyId, col.worldBounds, displacement, settings.tolerance.fatAabbMargin,
                                   settings.tolerance.fatAabbVelocityMultiplier);
        }
    }

    void wakeBodyInternal(BodyRecord3D& b) {
        if (b.type == BodyType::Dynamic && b.active && !b.awake) {
            b.awake = true;
            b.sleepTimer = 0.f;
            pendingSleepEvents.push_back({BodySleepEventKind::Wake, b.id});
        } else if (b.type == BodyType::Dynamic) {
            b.sleepTimer = 0.f;
        }
    }

    void stepSingle(f32 dt) {
        axiontela::Stopwatch stepSw;
        frameArena.reset();
        pendingCollisionEvents.clear();
        pendingTriggerEvents.clear();
        pendingSleepEvents.clear();

        locked = true;

        // 1) 외력 · 중력 적분 (Semi-implicit Euler)
        axiontela::Stopwatch integSw;
        for (BodyRecord3D& b : bodies) {
            b.prevPosition = b.xf.position;
            b.preStepLinearVelocity = b.linearVelocity;
            b.preStepAngularVelocity = b.angularVelocity;
            b.pseudoLinearVelocity = {};
            b.pseudoAngularVelocity = {};
            if (!b.active || !b.awake || b.type != BodyType::Dynamic) {
                b.force = {};
                b.torque = {};
                continue;
            }
            b.updateWorldInertia();
            const Vec3 acc = settings.gravity3D * b.gravityScale + b.force * b.invMass;
            b.linearVelocity = b.linearVelocity + acc * dt;
            b.angularVelocity = b.angularVelocity + (b.worldInvInertia * b.torque) * dt;

            b.linearVelocity = b.linearVelocity * (1.f / (1.f + b.linearDamping * dt));
            b.angularVelocity = b.angularVelocity * (1.f / (1.f + b.angularDamping * dt));

            const f32 linSq = lengthSquared(b.linearVelocity);
            const f32 maxLin = settings.limits.maxLinearSpeed;
            if (linSq > maxLin * maxLin) {
                b.linearVelocity = b.linearVelocity * (maxLin / std::sqrt(linSq));
            }
            const f32 angSq = lengthSquared(b.angularVelocity);
            const f32 maxAng = settings.limits.maxAngularSpeed;
            if (angSq > maxAng * maxAng) {
                b.angularVelocity = b.angularVelocity * (maxAng / std::sqrt(angSq));
            }
            b.applyAxisLocksToVelocity();
            b.force = {};
            b.torque = {};
        }
        const f64 integrateForceMs = integSw.elapsedMilliseconds();

        // 2) Broad Phase
        axiontela::Stopwatch bpSw;
        for (ColliderRecord3D& col : colliders) {
            const BodyRecord3D* body = bodies.find(col.body);
            if (!body || !body->active) {
                continue;
            }
            if (body->type != BodyType::Static && body->awake) {
                syncColliderProxy(col, *body, body->linearVelocity * dt, false);
            }
        }
        broadPhase.computeAllPairs(pairs);
        std::sort(pairs.begin(), pairs.end(), [](const BroadPhasePair& a, const BroadPhasePair& b) {
            return a.proxyA < b.proxyA || (a.proxyA == b.proxyA && a.proxyB < b.proxyB);
        });
        stats.broadPhaseTimeMs = bpSw.elapsedMilliseconds();
        stats.broadPhaseProxyCount = broadPhase.proxyCount();
        stats.broadPhaseCandidateCount = static_cast<u32>(pairs.size());

        // 3) Narrow Phase + Persistent Manifold
        axiontela::Stopwatch npSw;
        for (auto& [k, entry] : contactCache) {
            entry.activeThisStep = false;
        }
        manifolds.clear();
        u32 narrowTested = 0;

        for (const BroadPhasePair& pair : pairs) {
            if (pair.proxyA >= proxyToCollider.size() || pair.proxyB >= proxyToCollider.size()) {
                continue;
            }
            const ColliderRecord3D* colA = colliders.find(proxyToCollider[pair.proxyA]);
            const ColliderRecord3D* colB = colliders.find(proxyToCollider[pair.proxyB]);
            if (!colA || !colB || colA->body == colB->body) {
                continue;
            }
            if (!shouldCollide(colA->filter, colB->filter)) {
                continue;
            }
            BodyRecord3D* bodyA = bodies.find(colA->body);
            BodyRecord3D* bodyB = bodies.find(colB->body);
            if (!bodyA || !bodyB || !bodyA->active || !bodyB->active) {
                continue;
            }
            const bool isTrigger = colA->isTrigger || colB->isTrigger;
            if (!isTrigger && bodyA->type != BodyType::Dynamic && bodyB->type != BodyType::Dynamic) {
                continue;
            }
            if (!bodyA->awake && !bodyB->awake) {
                continue;
            }

            ++narrowTested;
            const Transform3 xfA = bodyA->xf * colA->localTransform;
            const Transform3 xfB = bodyB->xf * colB->localTransform;
            detail::Manifold3 raw{};
            collideShapes3D(*colA->shape, xfA, *colB->shape, xfB,
                            isTrigger ? 0.f : settings.tolerance.speculativeDistance, raw);
            if (raw.count <= 0) {
                continue;
            }

            if (!isTrigger && raw.points[0].separation <= 0.f) {
                const f32 wakeLin = settings.tolerance.sleepLinearThreshold * 2.f;
                const f32 wakeLinSq = wakeLin * wakeLin;
                const f32 wakeAng = settings.tolerance.sleepAngularThreshold * 2.f;
                const f32 wakeAngSq = wakeAng * wakeAng;
                const bool aMoving = bodyA->awake && (bodyA->type == BodyType::Kinematic ||
                                                      lengthSquared(bodyA->preStepLinearVelocity) > wakeLinSq ||
                                                      lengthSquared(bodyA->preStepAngularVelocity) > wakeAngSq);
                const bool bMoving = bodyB->awake && (bodyB->type == BodyType::Kinematic ||
                                                      lengthSquared(bodyB->preStepLinearVelocity) > wakeLinSq ||
                                                      lengthSquared(bodyB->preStepAngularVelocity) > wakeAngSq);
                if (bodyA->type == BodyType::Dynamic && !bodyA->awake && bMoving) {
                    wakeBodyInternal(*bodyA);
                }
                if (bodyB->type == BodyType::Dynamic && !bodyB->awake && aMoving) {
                    wakeBodyInternal(*bodyB);
                }
            }

            ContactManifold3D m{};
            m.bodyA = bodyA->id;
            m.bodyB = bodyB->id;
            m.colliderA = colA->id;
            m.colliderB = colB->id;
            m.normal = raw.normal;
            m.pointCount = static_cast<u32>(raw.count);
            m.isTrigger = isTrigger;

            const CombinedMaterial cm = resolveMaterial3D(settings, colA->material, colB->material);
            m.friction = cm.dynamicFriction;
            m.staticFriction = cm.staticFriction;
            m.restitution = cm.restitution;
            m.surfaceVelocity = xfB.rotateVec(colB->material.surfaceVelocity) - xfA.rotateVec(colA->material.surfaceVelocity);

            const ContactPairKey key = makeContactPairKey(colA->id.toU64(), colB->id.toU64());
            auto cacheIt = contactCache.find(key);
            const bool existed = (cacheIt != contactCache.end());
            m.lifetime = existed ? (cacheIt->second.manifold.lifetime + 1) : 1;

            for (u32 i = 0; i < m.pointCount; ++i) {
                ContactPoint3D& dst = m.points[i];
                dst.worldPointA = raw.points[i].pointA;
                dst.worldPointB = raw.points[i].pointB;
                dst.localPointA = bodyA->xf.applyInverse(dst.worldPointA);
                dst.localPointB = bodyB->xf.applyInverse(dst.worldPointB);
                dst.separation = raw.points[i].separation;
                dst.featureId = raw.points[i].feature;

                if (existed && settings.warmStarting) {
                    const ContactManifold3D& prev = cacheIt->second.manifold;
                    const f32 breakSq = settings.tolerance.contactBreakThreshold * settings.tolerance.contactBreakThreshold;
                    for (u32 j = 0; j < prev.pointCount; ++j) {
                        const bool sameFeat = (prev.points[j].featureId != 0 && prev.points[j].featureId == dst.featureId);
                        const bool closePos = lengthSquared(prev.points[j].localPointA - dst.localPointA) <= breakSq;
                        if (sameFeat || closePos) {
                            dst.normalImpulse = prev.points[j].normalImpulse;
                            dst.tangentImpulse1 = prev.points[j].tangentImpulse1;
                            dst.tangentImpulse2 = prev.points[j].tangentImpulse2;
                            break;
                        }
                    }
                }
            }

            if (existed) {
                cacheIt->second.manifold = m;
                cacheIt->second.activeThisStep = true;
            } else {
                contactCache.emplace(key, CachedContact3D{m, true});
            }
            manifolds.push_back(m);
        }
        stats.narrowPhaseTimeMs = npSw.elapsedMilliseconds();
        stats.narrowPhasePairCount = narrowTested;

        // 4) Sequential Impulse Solver 3D
        axiontela::Stopwatch solverSw;
        const f32 invDt = dt > 0.f ? (1.f / dt) : 0.f;
        const usize constraintCount = manifolds.size();
        SolverConstraint3D* constraints =
            constraintCount > 0 ? frameArena.allocateArray<SolverConstraint3D>(constraintCount) : nullptr;
        u32 activeConstraints = 0;

        for (usize mi = 0; mi < manifolds.size(); ++mi) {
            const ContactManifold3D& m = manifolds[mi];
            if (m.isTrigger || m.pointCount == 0 || constraints == nullptr) {
                continue;
            }
            BodyRecord3D* bodyA = bodies.find(m.bodyA);
            BodyRecord3D* bodyB = bodies.find(m.bodyB);
            if (!bodyA || !bodyB) {
                continue;
            }
            SolverConstraint3D& c = constraints[activeConstraints++];
            c = SolverConstraint3D{};
            c.manifoldIndex = static_cast<u32>(mi);
            c.bodyA = m.bodyA;
            c.bodyB = m.bodyB;
            c.normal = m.normal;
            orthonormalBasis(m.normal, c.tangent1, c.tangent2);
            c.friction = m.friction;
            c.staticFriction = m.staticFriction;
            c.restitution = m.restitution;
            c.surfaceVelocity = m.surfaceVelocity;
            c.pointCount = m.pointCount;

            const Vec3 comA = bodyA->worldCom();
            const Vec3 comB = bodyB->worldCom();

            auto effMassAlong = [&](Vec3 rA, Vec3 rB, Vec3 axis) noexcept -> f32 {
                const Vec3 rnA = cross(rA, axis);
                const Vec3 rnB = cross(rB, axis);
                const f32 k = bodyA->invMass + bodyB->invMass + dot(bodyA->worldInvInertia * rnA, rnA) +
                              dot(bodyB->worldInvInertia * rnB, rnB);
                return k > 1.0e-10f ? (1.f / k) : 0.f;
            };

            for (u32 pi = 0; pi < m.pointCount; ++pi) {
                const ContactPoint3D& cp = m.points[pi];
                auto& sp = c.points[pi];
                const Vec3 mid = (cp.worldPointA + cp.worldPointB) * 0.5f;
                sp.rA = mid - comA;
                sp.rB = mid - comB;
                sp.separation = cp.separation;
                sp.normalImpulse = settings.warmStarting ? cp.normalImpulse : 0.f;
                sp.tangentImpulse1 = settings.warmStarting ? cp.tangentImpulse1 : 0.f;
                sp.tangentImpulse2 = settings.warmStarting ? cp.tangentImpulse2 : 0.f;

                sp.normalMass = effMassAlong(sp.rA, sp.rB, c.normal);
                sp.tangentMass1 = effMassAlong(sp.rA, sp.rB, c.tangent1);
                sp.tangentMass2 = effMassAlong(sp.rA, sp.rB, c.tangent2);

                const Vec3 vA = bodyA->linearVelocity + cross(bodyA->angularVelocity, sp.rA);
                const Vec3 vB = bodyB->linearVelocity + cross(bodyB->angularVelocity, sp.rB);
                const f32 vn = dot(vB - vA, c.normal);
                sp.velocityBias = 0.f;
                if (vn < -settings.tolerance.restitutionThreshold) {
                    sp.velocityBias = -c.restitution * vn;
                }
                if (sp.separation > settings.tolerance.linearSlop) {
                    sp.velocityBias = -(sp.separation - settings.tolerance.linearSlop) * invDt;
                    sp.positionBias = 0.f;
                } else {
                    const f32 pen = std::max(0.f, -sp.separation - settings.tolerance.linearSlop);
                    const f32 corr = std::min(settings.tolerance.baumgarteFactor * pen,
                                              settings.tolerance.maxLinearCorrection) *
                                     invDt;
                    if (settings.splitImpulse) {
                        sp.positionBias = corr;
                    } else {
                        sp.velocityBias = std::max(sp.velocityBias, corr);
                        sp.positionBias = 0.f;
                    }
                }

                if (settings.warmStarting &&
                    (sp.normalImpulse != 0.f || sp.tangentImpulse1 != 0.f || sp.tangentImpulse2 != 0.f)) {
                    const Vec3 P = c.normal * sp.normalImpulse + c.tangent1 * sp.tangentImpulse1 +
                                   c.tangent2 * sp.tangentImpulse2;
                    bodyA->linearVelocity = bodyA->linearVelocity - P * bodyA->invMass;
                    bodyA->angularVelocity = bodyA->angularVelocity - (bodyA->worldInvInertia * cross(sp.rA, P));
                    bodyB->linearVelocity = bodyB->linearVelocity + P * bodyB->invMass;
                    bodyB->angularVelocity = bodyB->angularVelocity + (bodyB->worldInvInertia * cross(sp.rB, P));
                }
            }
        }

        // 속도 솔버 반복
        for (u32 iter = 0; iter < settings.velocityIterations; ++iter) {
            for (u32 ci = 0; ci < activeConstraints; ++ci) {
                SolverConstraint3D& c = constraints[ci];
                BodyRecord3D* bodyA = bodies.find(c.bodyA);
                BodyRecord3D* bodyB = bodies.find(c.bodyB);
                if (!bodyA || !bodyB) {
                    continue;
                }
                for (u32 pi = 0; pi < c.pointCount; ++pi) {
                    auto& sp = c.points[pi];
                    // 1) 2축 마찰 (Coulomb 원뿔 클램핑)
                    {
                        const Vec3 vA = bodyA->linearVelocity + cross(bodyA->angularVelocity, sp.rA);
                        const Vec3 vB = bodyB->linearVelocity + cross(bodyB->angularVelocity, sp.rB);
                        const Vec3 rv = (vB - vA) - c.surfaceVelocity;
                        const f32 vt1 = dot(rv, c.tangent1);
                        const f32 vt2 = dot(rv, c.tangent2);
                        const f32 slipSpeed = std::sqrt(vt1 * vt1 + vt2 * vt2);
                        const f32 mu = (slipSpeed < settings.tolerance.staticFrictionSpeed) ? c.staticFriction
                                                                                            : c.friction;

                        f32 oldT1 = sp.tangentImpulse1;
                        f32 oldT2 = sp.tangentImpulse2;
                        f32 newT1 = oldT1 - vt1 * sp.tangentMass1;
                        f32 newT2 = oldT2 - vt2 * sp.tangentMass2;
                        const f32 maxF = mu * sp.normalImpulse;
                        const f32 magSq = newT1 * newT1 + newT2 * newT2;
                        if (magSq > maxF * maxF && magSq > 1.0e-12f) {
                            const f32 scale = maxF / std::sqrt(magSq);
                            newT1 *= scale;
                            newT2 *= scale;
                        }
                        const f32 dT1 = newT1 - oldT1;
                        const f32 dT2 = newT2 - oldT2;
                        sp.tangentImpulse1 = newT1;
                        sp.tangentImpulse2 = newT2;

                        const Vec3 P = c.tangent1 * dT1 + c.tangent2 * dT2;
                        bodyA->linearVelocity = bodyA->linearVelocity - P * bodyA->invMass;
                        bodyA->angularVelocity = bodyA->angularVelocity - (bodyA->worldInvInertia * cross(sp.rA, P));
                        bodyB->linearVelocity = bodyB->linearVelocity + P * bodyB->invMass;
                        bodyB->angularVelocity = bodyB->angularVelocity + (bodyB->worldInvInertia * cross(sp.rB, P));
                    }
                    // 2) 법선 충격량
                    {
                        const Vec3 vA = bodyA->linearVelocity + cross(bodyA->angularVelocity, sp.rA);
                        const Vec3 vB = bodyB->linearVelocity + cross(bodyB->angularVelocity, sp.rB);
                        const f32 vn = dot(vB - vA, c.normal);
                        f32 lambda = -(vn - sp.velocityBias) * sp.normalMass;
                        const f32 newN = std::max(sp.normalImpulse + lambda, 0.f);
                        lambda = newN - sp.normalImpulse;
                        sp.normalImpulse = newN;

                        const Vec3 P = c.normal * lambda;
                        bodyA->linearVelocity = bodyA->linearVelocity - P * bodyA->invMass;
                        bodyA->angularVelocity = bodyA->angularVelocity - (bodyA->worldInvInertia * cross(sp.rA, P));
                        bodyB->linearVelocity = bodyB->linearVelocity + P * bodyB->invMass;
                        bodyB->angularVelocity = bodyB->angularVelocity + (bodyB->worldInvInertia * cross(sp.rB, P));
                    }
                }
            }
        }

        // Split Impulse 위치 보정
        if (settings.splitImpulse && settings.positionIterations > 0) {
            for (u32 iter = 0; iter < settings.positionIterations; ++iter) {
                for (u32 ci = 0; ci < activeConstraints; ++ci) {
                    SolverConstraint3D& c = constraints[ci];
                    BodyRecord3D* bodyA = bodies.find(c.bodyA);
                    BodyRecord3D* bodyB = bodies.find(c.bodyB);
                    if (!bodyA || !bodyB) {
                        continue;
                    }
                    for (u32 pi = 0; pi < c.pointCount; ++pi) {
                        const auto& sp = c.points[pi];
                        if (sp.positionBias <= 0.f) {
                            continue;
                        }
                        const Vec3 pvA = bodyA->pseudoLinearVelocity + cross(bodyA->pseudoAngularVelocity, sp.rA);
                        const Vec3 pvB = bodyB->pseudoLinearVelocity + cross(bodyB->pseudoAngularVelocity, sp.rB);
                        const f32 pvn = dot(pvB - pvA, c.normal);
                        const f32 lambda = std::max(0.f, (sp.positionBias - pvn) * sp.normalMass);
                        const Vec3 P = c.normal * lambda;
                        bodyA->pseudoLinearVelocity = bodyA->pseudoLinearVelocity - P * bodyA->invMass;
                        bodyA->pseudoAngularVelocity =
                            bodyA->pseudoAngularVelocity - (bodyA->worldInvInertia * cross(sp.rA, P));
                        bodyB->pseudoLinearVelocity = bodyB->pseudoLinearVelocity + P * bodyB->invMass;
                        bodyB->pseudoAngularVelocity =
                            bodyB->pseudoAngularVelocity + (bodyB->worldInvInertia * cross(sp.rB, P));
                    }
                }
            }
        }

        for (u32 ci = 0; ci < activeConstraints; ++ci) {
            const SolverConstraint3D& c = constraints[ci];
            ContactManifold3D& m = manifolds[c.manifoldIndex];
            for (u32 pi = 0; pi < c.pointCount; ++pi) {
                m.points[pi].normalImpulse = c.points[pi].normalImpulse;
                m.points[pi].tangentImpulse1 = c.points[pi].tangentImpulse1;
                m.points[pi].tangentImpulse2 = c.points[pi].tangentImpulse2;
            }
            const ContactPairKey key = makeContactPairKey(m.colliderA.toU64(), m.colliderB.toU64());
            if (auto it = contactCache.find(key); it != contactCache.end()) {
                it->second.manifold = m;
            }
        }
        stats.solverTimeMs = solverSw.elapsedMilliseconds();
        stats.constraintCount = activeConstraints;
        stats.solverIterations = settings.velocityIterations;

        // 5) 위치 · 회전 적분 + 수면 판정
        integSw.restart();
        u32 staticCnt = 0, kinCnt = 0, dynCnt = 0, activeCnt = 0, sleepCnt = 0;
        for (BodyRecord3D& b : bodies) {
            if (b.type == BodyType::Static) {
                ++staticCnt;
            } else if (b.type == BodyType::Kinematic) {
                ++kinCnt;
            } else {
                ++dynCnt;
            }
            if (!b.active) {
                continue;
            }
            if (b.type == BodyType::Kinematic) {
                b.xf.position = b.xf.position + b.linearVelocity * dt;
                b.xf.rotation = integrateRotation(b.xf.rotation, b.angularVelocity, dt);
                ++activeCnt;
            } else if (b.type == BodyType::Dynamic) {
                if (b.awake) {
                    b.applyAxisLocksToVelocity();
                    const Vec3 totalLin = b.linearVelocity + b.pseudoLinearVelocity;
                    const Vec3 totalAng = b.angularVelocity + b.pseudoAngularVelocity;
                    const Vec3 oldWorldCom = b.worldCom();
                    b.xf.rotation = integrateRotation(b.xf.rotation, totalAng, dt);
                    const Vec3 newWorldCom = oldWorldCom + totalLin * dt;
                    b.xf.position = newWorldCom - b.xf.rotateVec(b.localCom);
                    b.updateWorldInertia();

                    if (settings.allowSleeping && b.allowSleep) {
                        const f32 linSq = lengthSquared(b.linearVelocity);
                        const f32 angSq = lengthSquared(b.angularVelocity);
                        if (linSq <= settings.tolerance.sleepLinearThreshold * settings.tolerance.sleepLinearThreshold &&
                            angSq <= settings.tolerance.sleepAngularThreshold * settings.tolerance.sleepAngularThreshold) {
                            b.sleepTimer += dt;
                        } else {
                            b.sleepTimer = 0.f;
                        }
                    } else {
                        b.sleepTimer = 0.f;
                    }
                }
            }
        }

        // Island 단위 수면 판정: 접촉으로 연결된 Dynamic Body 집합 전체가 수면 조건을 만족할 때만 함께 수면
        if (settings.allowSleeping && !bodies.empty()) {
            auto bodyVals = bodies.values();
            std::unordered_map<u64, u32> bodyToDense;
            bodyToDense.reserve(bodyVals.size());
            for (u32 i = 0; i < bodyVals.size(); ++i) {
                bodyToDense.emplace(bodyVals[i].id.toU64(), i);
            }
            std::vector<u32> parent(bodyVals.size());
            for (u32 i = 0; i < bodyVals.size(); ++i) {
                parent[i] = i;
            }
            auto findRoot = [&](u32 x) {
                while (parent[x] != x) {
                    parent[x] = parent[parent[x]];
                    x = parent[x];
                }
                return x;
            };
            for (const ContactManifold3D& m : manifolds) {
                if (m.isTrigger) {
                    continue;
                }
                const auto itA = bodyToDense.find(m.bodyA.toU64());
                const auto itB = bodyToDense.find(m.bodyB.toU64());
                if (itA == bodyToDense.end() || itB == bodyToDense.end()) {
                    continue;
                }
                const u32 ia = itA->second;
                const u32 ib = itB->second;
                if (bodyVals[ia].type == BodyType::Dynamic && bodyVals[ib].type == BodyType::Dynamic) {
                    const u32 ra = findRoot(ia);
                    const u32 rb = findRoot(ib);
                    if (ra != rb) {
                        parent[rb] = ra;
                    }
                }
            }
            std::vector<f32> minSleepTime(bodyVals.size(), kMaxFloat);
            std::vector<bool> canSleep(bodyVals.size(), true);
            for (u32 i = 0; i < bodyVals.size(); ++i) {
                const BodyRecord3D& b = bodyVals[i];
                if (!b.active || b.type != BodyType::Dynamic) {
                    continue;
                }
                const u32 r = findRoot(i);
                if (!b.allowSleep) {
                    canSleep[r] = false;
                }
                if (b.awake) {
                    minSleepTime[r] = std::min(minSleepTime[r], b.sleepTimer);
                }
            }
            for (u32 i = 0; i < bodyVals.size(); ++i) {
                BodyRecord3D& b = bodyVals[i];
                if (!b.active || b.type != BodyType::Dynamic || !b.awake) {
                    continue;
                }
                const u32 r = findRoot(i);
                if (canSleep[r] && minSleepTime[r] >= settings.tolerance.sleepTimeThreshold) {
                    b.awake = false;
                    b.linearVelocity = {};
                    b.angularVelocity = {};
                    pendingSleepEvents.push_back({BodySleepEventKind::Sleep, b.id});
                }
            }
        }

        for (const BodyRecord3D& b : bodies) {
            if (!b.active || b.type != BodyType::Dynamic) {
                continue;
            }
            if (b.awake) {
                ++activeCnt;
            } else {
                ++sleepCnt;
            }
        }
        for (ColliderRecord3D& col : colliders) {
            const BodyRecord3D* body = bodies.find(col.body);
            if (!body || !body->active || body->type == BodyType::Static) {
                continue;
            }
            syncColliderProxy(col, *body, body->xf.position - body->prevPosition, false);
        }
        stats.integrateTimeMs = integrateForceMs + integSw.elapsedMilliseconds();

        // 6) 이벤트 수집 및 캐시 정리
        for (const ContactManifold3D& m : manifolds) {
            if (m.isTrigger) {
                const TriggerEventKind kind = m.lifetime == 1 ? TriggerEventKind::Enter : TriggerEventKind::Stay;
                pendingTriggerEvents.push_back({kind, m.bodyA, m.colliderA, m.bodyB, m.colliderB});
            } else {
                f32 maxPen = 0.f;
                f32 totalImp = 0.f;
                for (u32 i = 0; i < m.pointCount; ++i) {
                    maxPen = std::max(maxPen, -m.points[i].separation);
                    totalImp += m.points[i].normalImpulse;
                }
                const CollisionEventKind kind =
                    m.lifetime == 1 ? CollisionEventKind::Begin : CollisionEventKind::Stay;
                pendingCollisionEvents.push_back(
                    {kind, m.bodyA, m.bodyB, m.colliderA, m.colliderB, m.normal, maxPen, totalImp, m.pointCount});
            }
        }

        for (auto it = contactCache.begin(); it != contactCache.end();) {
            if (!it->second.activeThisStep) {
                const ContactManifold3D& m = it->second.manifold;
                if (m.isTrigger) {
                    pendingTriggerEvents.push_back(
                        {TriggerEventKind::Exit, m.bodyA, m.colliderA, m.bodyB, m.colliderB});
                } else {
                    pendingCollisionEvents.push_back(
                        {CollisionEventKind::End, m.bodyA, m.bodyB, m.colliderA, m.colliderB, m.normal, 0.f, 0.f, 0});
                }
                it = contactCache.erase(it);
            } else {
                ++it;
            }
        }

        ++stats.stepCount;
        stats.bodyCount = static_cast<u32>(bodies.size());
        stats.staticBodyCount = staticCnt;
        stats.kinematicBodyCount = kinCnt;
        stats.dynamicBodyCount = dynCnt;
        stats.activeBodyCount = activeCnt;
        stats.sleepingBodyCount = sleepCnt;
        stats.colliderCount = static_cast<u32>(colliders.size());
        stats.manifoldCount = static_cast<u32>(manifolds.size());
        u32 totalPts = 0;
        for (const auto& m : manifolds) {
            totalPts += m.pointCount;
        }
        stats.contactPointCount = totalPts;
        stats.frameArenaBytesUsed = frameArena.bytesUsed();
        stats.frameArenaBytesReserved = frameArena.bytesReserved();
        stats.estimatedBodyStorageBytes =
            bodies.size() * sizeof(BodyRecord3D) + colliders.size() * sizeof(ColliderRecord3D);
        stats.stepTimeMs = stepSw.elapsedMilliseconds();

        if (callbacks.onCollision) {
            for (const auto& ev : pendingCollisionEvents) {
                callbacks.onCollision(ev);
            }
        }
        if (callbacks.onTrigger) {
            for (const auto& ev : pendingTriggerEvents) {
                callbacks.onTrigger(ev);
            }
        }
        if (callbacks.onBodySleep) {
            for (const auto& ev : pendingSleepEvents) {
                callbacks.onBodySleep(ev);
            }
        }

        locked = false;
    }
};

// ================================================================ 공개 API 구현
PhysicsWorld3D::PhysicsWorld3D(const PhysicsSettings& settings)
    : m_impl(std::make_unique<Impl>(isValidSettings(settings) ? settings : PhysicsSettings{})) {}
PhysicsWorld3D::~PhysicsWorld3D() = default;
PhysicsWorld3D::PhysicsWorld3D(PhysicsWorld3D&&) noexcept = default;
PhysicsWorld3D& PhysicsWorld3D::operator=(PhysicsWorld3D&&) noexcept = default;

const PhysicsSettings& PhysicsWorld3D::settings() const noexcept {
    return m_impl->settings;
}

Status PhysicsWorld3D::setSettings(const PhysicsSettings& settings) noexcept {
    if (!isValidSettings(settings)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid PhysicsSettings");
    }
    m_impl->settings = settings;
    return {};
}

void PhysicsWorld3D::setGravity(Vec3 gravity) noexcept {
    if (isFinite(gravity)) {
        m_impl->settings.gravity3D = gravity;
    }
}

Vec3 PhysicsWorld3D::gravity() const noexcept {
    return m_impl->settings.gravity3D;
}

void PhysicsWorld3D::setEventCallbacks(WorldEventCallbacks3D callbacks) {
    m_impl->callbacks = std::move(callbacks);
}

bool PhysicsWorld3D::isLocked() const noexcept {
    return m_impl->locked;
}

PhysicsStatistics PhysicsWorld3D::statistics() const noexcept {
    return m_impl->stats;
}

Result<u32> PhysicsWorld3D::step(f32 dt) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld3D is locked");
    }
    if (!isFinite(dt) || dt < 0.f) {
        return makeError(ErrorCode::InvalidArgument, "dt must be finite and non-negative");
    }
    if (dt == 0.f) {
        return 0u;
    }
    m_impl->accumulator += dt;
    const f32 fixedDt = m_impl->settings.fixedTimeStep;
    u32 steps = 0;
    while (m_impl->accumulator >= fixedDt && steps < m_impl->settings.maxSubSteps) {
        m_impl->stepSingle(fixedDt);
        m_impl->accumulator -= fixedDt;
        ++steps;
    }
    if (m_impl->accumulator > fixedDt * static_cast<f32>(m_impl->settings.maxSubSteps)) {
        m_impl->accumulator = 0.f;
    }
    return steps;
}

Status PhysicsWorld3D::stepFixed(f32 fixedDt) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld3D is locked");
    }
    if (!isValidPositive(fixedDt)) {
        return makeError(ErrorCode::InvalidArgument, "fixedDt must be positive and finite");
    }
    m_impl->stepSingle(fixedDt);
    return {};
}

void PhysicsWorld3D::clear() {
    if (m_impl->locked) {
        return;
    }
    m_impl->bodies.clear();
    m_impl->colliders.clear();
    m_impl->proxyToCollider.clear();
    m_impl->broadPhase.clear();
    m_impl->pairs.clear();
    m_impl->manifolds.clear();
    m_impl->contactCache.clear();
    m_impl->accumulator = 0.f;
    m_impl->stats = {};
}

Result<BodyId> PhysicsWorld3D::createBody(const BodyDesc3D& desc) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld3D is locked");
    }
    if (m_impl->bodies.size() >= m_impl->settings.limits.maxBodies) {
        return makeError(ErrorCode::OutOfRange, "maxBodies limit exceeded");
    }
    if (!isFinite(desc.position) || !isFinite(desc.rotation) || !isFinite(desc.linearVelocity) ||
        !isFinite(desc.angularVelocity) || !isValidNonNegative(desc.linearDamping) ||
        !isValidNonNegative(desc.angularDamping) || !isFinite(desc.gravityScale)) {
        return makeError(ErrorCode::InvalidArgument, "BodyDesc3D contains invalid numeric parameters");
    }
    const f32 qLenSq = desc.rotation.x * desc.rotation.x + desc.rotation.y * desc.rotation.y +
                       desc.rotation.z * desc.rotation.z + desc.rotation.w * desc.rotation.w;
    if (qLenSq <= 1.0e-8f) {
        return makeError(ErrorCode::InvalidArgument, "BodyDesc3D rotation quaternion is degenerate");
    }
    if (desc.overrideMass && desc.type == BodyType::Dynamic &&
        (!isValidPositive(desc.mass) || !isValidNonNegative(desc.inertiaDiagonal.x) ||
         !isValidNonNegative(desc.inertiaDiagonal.y) || !isValidNonNegative(desc.inertiaDiagonal.z))) {
        return makeError(ErrorCode::InvalidArgument, "Invalid custom mass or inertia");
    }
    if (desc.shape) {
        if (!isValidMaterial(desc.material)) {
            return makeError(ErrorCode::InvalidArgument, "Invalid collider material");
        }
        if (desc.type == BodyType::Dynamic && !desc.isTrigger && !desc.shape->supportsDynamic()) {
            return makeError(ErrorCode::Unsupported, "Shape3D does not support Dynamic body");
        }
    }

    BodyRecord3D rec{};
    rec.type = desc.type;
    rec.xf = {desc.position, normalize(desc.rotation)};
    rec.prevPosition = desc.position;
    rec.linearVelocity = desc.type == BodyType::Static ? Vec3{} : desc.linearVelocity;
    rec.angularVelocity = desc.type == BodyType::Static ? Vec3{} : desc.angularVelocity;
    rec.linearDamping = desc.linearDamping;
    rec.angularDamping = desc.angularDamping;
    rec.gravityScale = desc.gravityScale;
    rec.allowSleep = desc.allowSleep;
    rec.awake = desc.type == BodyType::Static ? false : desc.awake;
    rec.linearLock = desc.linearLock;
    rec.angularLock = desc.angularLock;
    rec.overrideMass = desc.overrideMass;
    rec.customMass = desc.mass;
    rec.customInertiaDiag = desc.inertiaDiagonal;
    rec.motionQuality = desc.motionQuality;
    rec.userData = desc.userData;

    const BodyId id = m_impl->bodies.insert(std::move(rec));
    BodyRecord3D* stored = m_impl->bodies.find(id);
    stored->id = id;
    m_impl->recomputeBodyMass(*stored);

    if (desc.shape) {
        ColliderDesc3D cdesc{};
        cdesc.shape = desc.shape;
        cdesc.localTransform = desc.shapeLocalTransform;
        cdesc.material = desc.material;
        cdesc.filter = desc.filter;
        cdesc.isTrigger = desc.isTrigger;
        cdesc.userData = desc.userData;
        if (auto cr = addCollider(id, cdesc); !cr) {
            (void)destroyBody(id);
            return std::unexpected(cr.error());
        }
    }
    return id;
}

Status PhysicsWorld3D::destroyBody(BodyId body) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld3D is locked");
    }
    BodyRecord3D* rec = m_impl->bodies.find(body);
    if (!rec) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    axiontela::SmallVector<ColliderId, 8> toRemove;
    for (const ColliderId cid : rec->colliders) {
        toRemove.push_back(cid);
    }
    for (const ColliderId cid : toRemove) {
        if (ColliderRecord3D* col = m_impl->colliders.find(cid)) {
            if (col->proxyId != kNullProxy) {
                m_impl->broadPhase.removeProxy(col->proxyId);
                if (static_cast<usize>(col->proxyId) < m_impl->proxyToCollider.size()) {
                    m_impl->proxyToCollider[col->proxyId] = {};
                }
            }
            m_impl->colliders.erase(cid);
        }
    }
    m_impl->bodies.erase(body);
    return {};
}

bool PhysicsWorld3D::isValid(BodyId body) const noexcept {
    return m_impl->bodies.contains(body);
}

u32 PhysicsWorld3D::bodyCount() const noexcept {
    return static_cast<u32>(m_impl->bodies.size());
}

Result<ColliderId> PhysicsWorld3D::addCollider(BodyId body, const ColliderDesc3D& desc) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld3D is locked");
    }
    BodyRecord3D* brec = m_impl->bodies.find(body);
    if (!brec) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (m_impl->colliders.size() >= m_impl->settings.limits.maxColliders) {
        return makeError(ErrorCode::OutOfRange, "maxColliders limit exceeded");
    }
    if (!desc.shape || !isValidTransform3(desc.localTransform) || !isValidMaterial(desc.material)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid ColliderDesc3D");
    }
    if (brec->type == BodyType::Dynamic && !desc.isTrigger && !desc.shape->supportsDynamic()) {
        return makeError(ErrorCode::Unsupported, "Shape3D does not support Dynamic body");
    }

    ColliderRecord3D crec{};
    crec.body = body;
    crec.shape = desc.shape;
    crec.localTransform = {desc.localTransform.position, normalizeSafeQuat(desc.localTransform.rotation)};
    crec.material = desc.material;
    crec.filter = desc.filter;
    crec.isTrigger = desc.isTrigger;
    crec.userData = desc.userData;

    const ColliderId cid = m_impl->colliders.insert(std::move(crec));
    ColliderRecord3D* stored = m_impl->colliders.find(cid);
    stored->id = cid;
    brec->colliders.push_back(cid);
    m_impl->recomputeBodyMass(*brec);
    m_impl->syncColliderProxy(*stored, *brec, {}, false);
    return cid;
}

Status PhysicsWorld3D::removeCollider(ColliderId collider) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld3D is locked");
    }
    ColliderRecord3D* col = m_impl->colliders.find(collider);
    if (!col) {
        return makeError(ErrorCode::NotFound, "ColliderId not found");
    }
    const BodyId bid = col->body;
    if (col->proxyId != kNullProxy) {
        m_impl->broadPhase.removeProxy(col->proxyId);
        if (static_cast<usize>(col->proxyId) < m_impl->proxyToCollider.size()) {
            m_impl->proxyToCollider[col->proxyId] = {};
        }
    }
    m_impl->colliders.erase(collider);
    if (BodyRecord3D* brec = m_impl->bodies.find(bid)) {
        for (usize i = 0; i < brec->colliders.size(); ++i) {
            if (brec->colliders[i] == collider) {
                brec->colliders.eraseUnordered(i);
                break;
            }
        }
        m_impl->recomputeBodyMass(*brec);
    }
    return {};
}

bool PhysicsWorld3D::isValid(ColliderId collider) const noexcept {
    return m_impl->colliders.contains(collider);
}

u32 PhysicsWorld3D::colliderCount() const noexcept {
    return static_cast<u32>(m_impl->colliders.size());
}

Result<BodyId> PhysicsWorld3D::colliderBody(ColliderId collider) const noexcept {
    const ColliderRecord3D* col = m_impl->colliders.find(collider);
    return col ? Result<BodyId>(col->body) : makeError(ErrorCode::NotFound, "ColliderId not found");
}

Status PhysicsWorld3D::setColliderMaterial(ColliderId collider, const Material& material) noexcept {
    if (!isValidMaterial(material)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid Material");
    }
    ColliderRecord3D* col = m_impl->colliders.find(collider);
    if (!col) {
        return makeError(ErrorCode::NotFound, "ColliderId not found");
    }
    col->material = material;
    if (BodyRecord3D* b = m_impl->bodies.find(col->body)) {
        m_impl->recomputeBodyMass(*b);
    }
    return {};
}

Status PhysicsWorld3D::setColliderFilter(ColliderId collider, const CollisionFilter& filter) noexcept {
    ColliderRecord3D* col = m_impl->colliders.find(collider);
    if (!col) {
        return makeError(ErrorCode::NotFound, "ColliderId not found");
    }
    col->filter = filter;
    return {};
}

Result<Aabb3> PhysicsWorld3D::colliderBounds(ColliderId collider) const noexcept {
    const ColliderRecord3D* col = m_impl->colliders.find(collider);
    return col ? Result<Aabb3>(col->worldBounds) : makeError(ErrorCode::NotFound, "ColliderId not found");
}

Result<BodyType> PhysicsWorld3D::bodyType(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<BodyType>(b->type) : makeError(ErrorCode::NotFound, "BodyId not found");
}
Result<Transform3> PhysicsWorld3D::transform(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<Transform3>(b->xf) : makeError(ErrorCode::NotFound, "BodyId not found");
}
Result<Vec3> PhysicsWorld3D::position(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<Vec3>(b->xf.position) : makeError(ErrorCode::NotFound, "BodyId not found");
}
Result<Quat> PhysicsWorld3D::rotation(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<Quat>(b->xf.rotation) : makeError(ErrorCode::NotFound, "BodyId not found");
}
Result<Vec3> PhysicsWorld3D::linearVelocity(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<Vec3>(b->linearVelocity) : makeError(ErrorCode::NotFound, "BodyId not found");
}
Result<Vec3> PhysicsWorld3D::angularVelocity(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<Vec3>(b->angularVelocity) : makeError(ErrorCode::NotFound, "BodyId not found");
}
Result<f32> PhysicsWorld3D::mass(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<f32>(b->mass) : makeError(ErrorCode::NotFound, "BodyId not found");
}
Result<Mat3> PhysicsWorld3D::worldInverseInertia(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<Mat3>(b->worldInvInertia) : makeError(ErrorCode::NotFound, "BodyId not found");
}
Result<bool> PhysicsWorld3D::isAwake(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<bool>(b->awake) : makeError(ErrorCode::NotFound, "BodyId not found");
}
Result<bool> PhysicsWorld3D::isActive(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<bool>(b->active) : makeError(ErrorCode::NotFound, "BodyId not found");
}
Result<u64> PhysicsWorld3D::userData(BodyId body) const noexcept {
    const BodyRecord3D* b = m_impl->bodies.find(body);
    return b ? Result<u64>(b->userData) : makeError(ErrorCode::NotFound, "BodyId not found");
}

Status PhysicsWorld3D::teleport(BodyId body, Vec3 position, Quat rotation) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld3D is locked");
    }
    if (!isValidTransform3({position, rotation})) {
        return makeError(ErrorCode::InvalidArgument, "Invalid teleport transform");
    }
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    b->xf = {position, normalize(rotation)};
    b->prevPosition = position;
    b->updateWorldInertia();
    if (b->type == BodyType::Dynamic) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    for (const ColliderId cid : b->colliders) {
        if (ColliderRecord3D* col = m_impl->colliders.find(cid)) {
            m_impl->syncColliderProxy(*col, *b, {}, true);
        }
    }
    return {};
}

Status PhysicsWorld3D::setLinearVelocity(BodyId body, Vec3 velocity) noexcept {
    if (!isFinite(velocity)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid velocity");
    }
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->type == BodyType::Static) {
        return {};
    }
    b->linearVelocity = velocity;
    b->applyAxisLocksToVelocity();
    if (lengthSquared(velocity) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld3D::setAngularVelocity(BodyId body, Vec3 omega) noexcept {
    if (!isFinite(omega)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid angular velocity");
    }
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->type == BodyType::Static) {
        return {};
    }
    b->angularVelocity = omega;
    b->applyAxisLocksToVelocity();
    if (lengthSquared(omega) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld3D::applyForce(BodyId body, Vec3 force) noexcept {
    if (!isFinite(force)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid force");
    }
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->force = b->force + force;
    if (lengthSquared(force) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld3D::applyForceAtPoint(BodyId body, Vec3 force, Vec3 worldPoint) noexcept {
    if (!isFinite(force) || !isFinite(worldPoint)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid force or point");
    }
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->force = b->force + force;
    b->torque = b->torque + cross(worldPoint - b->worldCom(), force);
    if (lengthSquared(force) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld3D::applyTorque(BodyId body, Vec3 torque) noexcept {
    if (!isFinite(torque)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid torque");
    }
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->torque = b->torque + torque;
    if (lengthSquared(torque) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld3D::applyLinearImpulse(BodyId body, Vec3 impulse) noexcept {
    if (!isFinite(impulse)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid impulse");
    }
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->linearVelocity = b->linearVelocity + impulse * b->invMass;
    b->applyAxisLocksToVelocity();
    if (lengthSquared(impulse) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld3D::applyImpulseAtPoint(BodyId body, Vec3 impulse, Vec3 worldPoint) noexcept {
    if (!isFinite(impulse) || !isFinite(worldPoint)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid impulse or point");
    }
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->linearVelocity = b->linearVelocity + impulse * b->invMass;
    b->angularVelocity = b->angularVelocity + (b->worldInvInertia * cross(worldPoint - b->worldCom(), impulse));
    b->applyAxisLocksToVelocity();
    if (lengthSquared(impulse) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld3D::applyAngularImpulse(BodyId body, Vec3 impulse) noexcept {
    if (!isFinite(impulse)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid angular impulse");
    }
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->angularVelocity = b->angularVelocity + (b->worldInvInertia * impulse);
    b->applyAxisLocksToVelocity();
    if (lengthSquared(impulse) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld3D::wakeUp(BodyId body) noexcept {
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->type == BodyType::Dynamic) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld3D::sleep(BodyId body) noexcept {
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->type == BodyType::Dynamic) {
        b->awake = false;
        b->linearVelocity = {};
        b->angularVelocity = {};
    }
    return {};
}

Status PhysicsWorld3D::setActive(BodyId body, bool active) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld3D is locked");
    }
    BodyRecord3D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId not found");
    }
    if (b->active == active) {
        return {};
    }
    b->active = active;
    for (const ColliderId cid : b->colliders) {
        if (ColliderRecord3D* col = m_impl->colliders.find(cid)) {
            m_impl->syncColliderProxy(*col, *b, {}, false);
        }
    }
    return {};
}

std::span<const ContactManifold3D> PhysicsWorld3D::contactManifolds() const noexcept {
    return m_impl->manifolds;
}

// --- 공간 질의 ---------------------------------------------------------------
std::optional<RaycastHit3D> PhysicsWorld3D::raycastClosest(Vec3 origin, Vec3 direction, f32 maxDistance,
                                                           const QueryFilter3D& filter) const {
    const f32 dLen = length(direction);
    if (!isFinite(origin) || !isFinite(direction) || !isValidNonNegative(maxDistance) || dLen <= 1.0e-8f) {
        return std::nullopt;
    }
    const Vec3 dir = direction / dLen;
    std::optional<RaycastHit3D> best;
    m_impl->broadPhase.raycast(origin, dir, maxDistance, [&](i32 proxyId, u32, f32& maxT) {
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord3D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord3D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        const RayHit3Local h = raycastShape3D(*col->shape, body->xf * col->localTransform, origin, dir, maxT);
        if (h.hit && (!best || h.t < best->distance)) {
            best = RaycastHit3D{body->id, col->id, h.point, h.normal, maxDistance > 0.f ? (h.t / maxDistance) : 0.f,
                                h.t};
            maxT = h.t;
        }
        return true;
    });
    return best;
}

bool PhysicsWorld3D::raycastAny(Vec3 origin, Vec3 direction, f32 maxDistance, const QueryFilter3D& filter) const {
    const f32 dLen = length(direction);
    if (!isFinite(origin) || !isFinite(direction) || !isValidNonNegative(maxDistance) || dLen <= 1.0e-8f) {
        return false;
    }
    const Vec3 dir = direction / dLen;
    bool found = false;
    m_impl->broadPhase.raycast(origin, dir, maxDistance, [&](i32 proxyId, u32, f32& maxT) {
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord3D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord3D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        if (raycastShape3D(*col->shape, body->xf * col->localTransform, origin, dir, maxT).hit) {
            found = true;
            return false;
        }
        return true;
    });
    return found;
}

usize PhysicsWorld3D::raycastAll(Vec3 origin, Vec3 direction, f32 maxDistance, std::span<RaycastHit3D> outHits,
                                 const QueryFilter3D& filter) const {
    auto all = raycastAll(origin, direction, maxDistance, filter);
    const usize n = std::min(all.size(), outHits.size());
    for (usize i = 0; i < n; ++i) {
        outHits[i] = all[i];
    }
    return n;
}

std::vector<RaycastHit3D> PhysicsWorld3D::raycastAll(Vec3 origin, Vec3 direction, f32 maxDistance,
                                                     const QueryFilter3D& filter) const {
    std::vector<RaycastHit3D> hits;
    const f32 dLen = length(direction);
    if (!isFinite(origin) || !isFinite(direction) || !isValidNonNegative(maxDistance) || dLen <= 1.0e-8f) {
        return hits;
    }
    const Vec3 dir = direction / dLen;
    m_impl->broadPhase.raycast(origin, dir, maxDistance, [&](i32 proxyId, u32, f32& maxT) {
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord3D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord3D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        const RayHit3Local h = raycastShape3D(*col->shape, body->xf * col->localTransform, origin, dir, maxT);
        if (h.hit) {
            hits.push_back(
                {body->id, col->id, h.point, h.normal, maxDistance > 0.f ? (h.t / maxDistance) : 0.f, h.t});
        }
        return true;
    });
    std::sort(hits.begin(), hits.end(), [](const RaycastHit3D& a, const RaycastHit3D& b) {
        return a.distance < b.distance || (a.distance == b.distance && a.collider < b.collider);
    });
    return hits;
}

usize PhysicsWorld3D::overlapAabb(const Aabb3& aabb, std::span<OverlapHit3D> outHits,
                                  const QueryFilter3D& filter) const {
    if (!aabb.valid() || outHits.empty()) {
        return 0;
    }
    usize count = 0;
    m_impl->broadPhase.query(aabb, [&](i32 proxyId, u32) {
        if (count >= outHits.size()) {
            return false;
        }
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord3D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col || !col->worldBounds.overlaps(aabb)) {
            return true;
        }
        const BodyRecord3D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        outHits[count++] = {body->id, col->id};
        return count < outHits.size();
    });
    return count;
}

usize PhysicsWorld3D::overlapSphere(Vec3 center, f32 radius, std::span<OverlapHit3D> outHits,
                                    const QueryFilter3D& filter) const {
    if (!isFinite(center) || !isValidPositive(radius) || outHits.empty()) {
        return 0;
    }
    const SphereShape3D sphere(radius);
    const Transform3 xf{center, {}};
    const Aabb3 aabb = transformAabb(sphere.localBounds(), xf);
    usize count = 0;
    m_impl->broadPhase.query(aabb, [&](i32 proxyId, u32) {
        if (count >= outHits.size()) {
            return false;
        }
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord3D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord3D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        detail::Manifold3 m{};
        collideShapes3D(sphere, xf, *col->shape, body->xf * col->localTransform, 0.f, m);
        if (m.count > 0) {
            outHits[count++] = {body->id, col->id};
        }
        return count < outHits.size();
    });
    return count;
}

usize PhysicsWorld3D::overlapBox(const Transform3& xf, Vec3 halfExtents, std::span<OverlapHit3D> outHits,
                                 const QueryFilter3D& filter) const {
    if (!isValidTransform3(xf) || !isFinite(halfExtents) || halfExtents.x <= 0.f || halfExtents.y <= 0.f ||
        halfExtents.z <= 0.f || outHits.empty()) {
        return 0;
    }
    const BoxShape3D box(halfExtents);
    const Aabb3 aabb = transformAabb(box.localBounds(), xf);
    usize count = 0;
    m_impl->broadPhase.query(aabb, [&](i32 proxyId, u32) {
        if (count >= outHits.size()) {
            return false;
        }
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord3D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord3D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        detail::Manifold3 m{};
        collideShapes3D(box, xf, *col->shape, body->xf * col->localTransform, 0.f, m);
        if (m.count > 0) {
            outHits[count++] = {body->id, col->id};
        }
        return count < outHits.size();
    });
    return count;
}

std::optional<ShapeCastHit3D> PhysicsWorld3D::shapeCast(const Shape3D& shape, const Transform3& startXf,
                                                        Vec3 displacement, const QueryFilter3D& filter) const {
    if (!shape.isConvex() || !isValidTransform3(startXf) || !isFinite(displacement)) {
        return std::nullopt;
    }
    const Aabb3 startB = transformAabb(shape.localBounds(), startXf);
    const Transform3 endXf{startXf.position + displacement, startXf.rotation};
    const Aabb3 swept = unionOf(startB, transformAabb(shape.localBounds(), endXf));
    const detail::Convex3 convA = detail::makeConvex(shape, startXf);

    std::optional<ShapeCastHit3D> best;
    m_impl->broadPhase.query(swept, [&](i32 proxyId, u32) {
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord3D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col || !col->shape->isConvex()) {
            return true;
        }
        const BodyRecord3D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        const detail::CastResult cr =
            detail::castConvex(convA, displacement, detail::makeConvex(*col->shape, body->xf * col->localTransform));
        if (cr.hit && (!best || cr.t < best->fraction)) {
            best = ShapeCastHit3D{body->id, col->id, cr.point, -cr.normal, cr.t, cr.initialOverlap};
        }
        return true;
    });
    return best;
}

std::optional<ClosestPointHit3D> PhysicsWorld3D::closestPoint(Vec3 point, f32 maxDistance,
                                                              const QueryFilter3D& filter) const {
    if (!isFinite(point) || !isValidNonNegative(maxDistance)) {
        return std::nullopt;
    }
    const Aabb3 queryBox{point - Vec3{maxDistance, maxDistance, maxDistance},
                         point + Vec3{maxDistance, maxDistance, maxDistance}};
    const detail::Convex3 pt = detail::makePoint(point);
    std::optional<ClosestPointHit3D> best;
    m_impl->broadPhase.query(queryBox, [&](i32 proxyId, u32) {
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord3D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col || !col->shape->isConvex()) {
            return true;
        }
        const BodyRecord3D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        const detail::ConvexDistance cd =
            detail::convexDistance(pt, detail::makeConvex(*col->shape, body->xf * col->localTransform));
        if (cd.valid) {
            const f32 dist = std::max(0.f, cd.separation);
            if (dist <= maxDistance && (!best || dist < best->distance)) {
                best = ClosestPointHit3D{body->id, col->id, cd.pointB, dist};
            }
        }
        return true;
    });
    return best;
}

void PhysicsWorld3D::batchRaycastClosest(std::span<const Ray3D> rays, std::span<std::optional<RaycastHit3D>> outHits,
                                         const QueryFilter3D& filter) const {
    const usize count = std::min(rays.size(), outHits.size());
    for (usize i = 0; i < count; ++i) {
        outHits[i] = raycastClosest(rays[i].origin, rays[i].direction, rays[i].maxDistance, filter);
    }
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
