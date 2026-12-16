// 2D 강체 물리 월드 구현 (world 모듈 — v0.3.0 Parallel Physics & Multi-core Optimization).
// Axiontela JobSystem · TaskGraph · parallelFor · SlotMap · SmallVector · Arena · Stopwatch 를 통합한다.

#include <dynamoryta/world/PhysicsWorld2D.hpp>
#include <dynamoryta/spatial/BroadPhase.hpp>

#include <algorithm>
#include <cmath>
#include <thread>
#include <unordered_map>

#include <axiontela/collections/SlotMap.hpp>
#include <axiontela/collections/SmallVector.hpp>
#include <axiontela/memory/Arena.hpp>
#include <axiontela/task/JobSystem.hpp>
#include <axiontela/task/TaskScheduler.hpp>
#include <axiontela/time/Stopwatch.hpp>

#include "collision/Contact2D.hpp"
#include "island/IslandBuilder.hpp"

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

namespace {

struct PairKeyHash {
    usize operator()(const ContactPairKey& k) const noexcept {
        return std::hash<u64>{}(k.low) ^ (std::hash<u64>{}(k.high) * 0x9E37'79B9'7F4A'7C15ull);
    }
};

struct BodyRecord2D {
    BodyId2D id{};
    BodyType type = BodyType::Dynamic;
    Transform2 xf{};
    Vec2 prevPosition{};
    Vec2 preStepLinearVelocity{};
    f32 preStepAngularVelocity = 0.f;
    Vec2 localCom{};
    Vec2 linearVelocity{};
    f32 angularVelocity = 0.f;
    Vec2 pseudoLinearVelocity{};
    f32 pseudoAngularVelocity = 0.f;
    Vec2 force{};
    f32 torque = 0.f;

    f32 mass = 0.f;
    f32 invMass = 0.f;
    f32 inertia = 0.f;
    f32 invInertia = 0.f;

    f32 linearDamping = 0.01f;
    f32 angularDamping = 0.01f;
    f32 gravityScale = 1.f;
    f32 sleepTimer = 0.f;

    bool allowSleep = true;
    bool awake = true;
    bool active = true;
    bool fixedRotation = false;
    bool overrideMass = false;
    f32 customMass = 1.f;
    f32 customInertia = 1.f;
    MotionQuality motionQuality = MotionQuality::Discrete;
    u64 userData = 0;

    axiontela::SmallVector<ColliderId2D, 4> colliders;

    [[nodiscard]] Vec2 worldCom() const noexcept { return xf.apply(localCom); }
};

struct ColliderRecord2D {
    ColliderId2D id{};
    BodyId2D body{};
    ShapeRef2D shape;
    Transform2 localTransform{};
    Material material{};
    CollisionFilter filter{};
    bool isTrigger = false;
    u64 userData = 0;
    i32 proxyId = kNullProxy;
    Aabb2 worldBounds{};
};

struct CachedContact2D {
    ContactManifold2D manifold{};
    bool activeThisStep = false;
};

struct NarrowResult2D {
    bool valid = false;
    bool isTrigger = false;
    u32 bodyDenseA = 0;
    u32 bodyDenseB = 0;
    ColliderId2D colliderA{};
    ColliderId2D colliderB{};
    Material matA{};
    Material matB{};
    Transform2 xfA{};
    Transform2 xfB{};
    detail::Manifold2 raw{};
};

struct SolverConstraint2D {
    u32 manifoldIndex = 0;
    u32 bodyDenseA = 0;
    u32 bodyDenseB = 0;
    bool isDynA = false;
    bool isDynB = false;
    Vec2 normal{};
    Vec2 tangent{};
    f32 friction = 0.f;
    f32 staticFriction = 0.f;
    f32 restitution = 0.f;
    f32 surfaceSpeed = 0.f;
    u32 pointCount = 0;
    struct Point {
        Vec2 rA{};
        Vec2 rB{};
        f32 separation = 0.f;
        f32 normalMass = 0.f;
        f32 tangentMass = 0.f;
        f32 velocityBias = 0.f;
        f32 positionBias = 0.f;
        f32 normalImpulse = 0.f;
        f32 tangentImpulse = 0.f;
    } points[kMaxContactPoints2D]{};
};

[[nodiscard]] CombinedMaterial resolveMaterial2D(const PhysicsSettings& settings, const Material& a,
                                                 const Material& b) noexcept {
    if (settings.materialCombineFn != nullptr) {
        return settings.materialCombineFn(a, b, settings.materialCombineUser);
    }
    return combineMaterials(a, b);
}

void collideShapeWithCompound2D(const Shape2D& a, const Transform2& xfA, const Shape2D& b, const Transform2& xfB,
                                f32 speculative, detail::Manifold2& best) noexcept {
    if (a.type() == ShapeType2D::Compound) {
        const auto& comp = static_cast<const CompoundShape2D&>(a);
        for (const auto& child : comp.children()) {
            detail::Manifold2 sub{};
            collideShapeWithCompound2D(*child.shape, xfA * child.localTransform, b, xfB, speculative, sub);
            if (sub.count > 0 && (best.count == 0 || sub.points[0].separation < best.points[0].separation)) {
                best = sub;
            }
        }
        return;
    }
    if (b.type() == ShapeType2D::Compound) {
        const auto& comp = static_cast<const CompoundShape2D&>(b);
        for (const auto& child : comp.children()) {
            detail::Manifold2 sub{};
            collideShapeWithCompound2D(a, xfA, *child.shape, xfB * child.localTransform, speculative, sub);
            if (sub.count > 0 && (best.count == 0 || sub.points[0].separation < best.points[0].separation)) {
                best = sub;
            }
        }
        return;
    }
    detail::collideShapes2D(a, xfA, b, xfB, speculative, best);
}

[[nodiscard]] u32 resolveEffectiveWorkers(const PhysicsSettings& s) noexcept {
    if (s.executionMode == ExecutionMode::Sequential) {
        return 0u;
    }
    if (s.workerCount > 0u) {
        return std::min(s.workerCount, axiontela::JobSystem::kMaxWorkers);
    }
    if (s.executionMode == ExecutionMode::Auto) {
        const u32 hw = std::thread::hardware_concurrency();
        return hw > 2u ? std::min(8u, hw / 2u) : (hw > 1u ? 1u : 0u);
    }
    return 0u;
}

} // namespace

struct PhysicsWorld2D::Impl {
    PhysicsSettings settings{};
    WorldEventCallbacks2D callbacks{};
    bool locked = false;
    f32 accumulator = 0.f;

    std::unique_ptr<axiontela::JobSystem> jobSystem;

    axiontela::SlotMap<BodyRecord2D, Body2DTag> bodies;
    axiontela::SlotMap<ColliderRecord2D, Collider2DTag> colliders;
    std::vector<ColliderId2D> proxyToCollider;
    DynamicTree2D broadPhase{128};

    // 재사용 버퍼 (매 스텝 힙 할당 최소화)
    std::vector<i32> bpLeaves;
    std::vector<std::vector<BroadPhasePair>> chunkPairs;
    std::vector<BroadPhasePair> pairs;
    std::vector<NarrowResult2D> narrowResults;
    std::vector<ContactManifold2D> manifolds;
    std::unordered_map<ContactPairKey, CachedContact2D, PairKeyHash> contactCache;
    std::unordered_map<u64, u32> bodyToDense;
    detail::IslandBuildResult islandBuilder;

    std::vector<CollisionEvent2D> pendingCollisionEvents;
    std::vector<TriggerEvent2D> pendingTriggerEvents;
    std::vector<BodySleepEvent2D> pendingSleepEvents;

    axiontela::Arena frameArena{64 * 1024};
    PhysicsStatistics stats{};

    explicit Impl(const PhysicsSettings& s) : settings(s) { rebuildJobSystem(); }

    void rebuildJobSystem() {
        const u32 w = resolveEffectiveWorkers(settings);
        if (w == 0u) {
            jobSystem.reset();
        } else if (!jobSystem || jobSystem->workerCount() != w) {
            jobSystem = std::make_unique<axiontela::JobSystem>(w, axiontela::ExecutionMode::Parallel);
        }
    }

    [[nodiscard]] bool canRunParallel(usize workCount, usize minThreshold) const noexcept {
        if (!jobSystem || jobSystem->workerCount() == 0u) {
            return false;
        }
        if (settings.executionMode == ExecutionMode::Sequential) {
            return false;
        }
        if (settings.executionMode == ExecutionMode::Auto) {
            return workCount >= std::max<usize>(minThreshold, 128);
        }
        return workCount >= minThreshold;
    }

    void recomputeBodyMass(BodyRecord2D& body) {
        if (body.type != BodyType::Dynamic) {
            body.mass = 0.f;
            body.invMass = 0.f;
            body.inertia = 0.f;
            body.invInertia = 0.f;
            body.localCom = {};
            return;
        }
        if (body.overrideMass) {
            body.mass = std::clamp(body.customMass, settings.limits.minMass, settings.limits.maxMass);
            body.invMass = 1.f / body.mass;
            body.localCom = {};
            if (body.fixedRotation || body.customInertia <= 0.f) {
                body.inertia = 0.f;
                body.invInertia = 0.f;
            } else {
                body.inertia = body.customInertia;
                body.invInertia = 1.f / body.inertia;
            }
            return;
        }

        f32 totalMass = 0.f;
        Vec2 weightedCom{};
        struct Part {
            f32 m;
            Vec2 c;
            f32 i;
        };
        axiontela::SmallVector<Part, 8> parts;
        for (const ColliderId2D cid : body.colliders) {
            const ColliderRecord2D* col = colliders.find(cid);
            if (!col || !col->shape || col->isTrigger) {
                continue;
            }
            const MassProperties2D mp = col->shape->massProperties(col->material.density);
            if (mp.mass <= 0.f) {
                continue;
            }
            const Vec2 c = col->localTransform.apply(mp.centerOfMass);
            totalMass += mp.mass;
            weightedCom = weightedCom + c * mp.mass;
            parts.push_back({mp.mass, c, mp.inertia});
        }
        if (totalMass <= 0.f) {
            body.mass = 1.f;
            body.invMass = 1.f;
            body.localCom = {};
            body.inertia = body.fixedRotation ? 0.f : 1.f;
            body.invInertia = body.fixedRotation ? 0.f : 1.f;
            return;
        }

        const Vec2 com = weightedCom / totalMass;
        f32 totalInertia = 0.f;
        for (const auto& p : parts) {
            const Vec2 d = p.c - com;
            totalInertia += p.i + p.m * lengthSquared(d);
        }
        body.mass = std::clamp(totalMass, settings.limits.minMass, settings.limits.maxMass);
        body.invMass = 1.f / body.mass;
        body.localCom = com;
        if (body.fixedRotation || totalInertia <= 1.0e-8f) {
            body.inertia = 0.f;
            body.invInertia = 0.f;
        } else {
            body.inertia = totalInertia;
            body.invInertia = 1.f / totalInertia;
        }
    }

    void syncColliderProxy(ColliderRecord2D& col, const BodyRecord2D& body, Vec2 displacement, bool forceReinsert) {
        const Transform2 worldXf = body.xf * col.localTransform;
        col.worldBounds = col.shape->computeBounds(worldXf);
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

    void wakeBodyInternal(BodyRecord2D& b) {
        if (b.type == BodyType::Dynamic && b.active && !b.awake) {
            b.awake = true;
            b.sleepTimer = 0.f;
            pendingSleepEvents.push_back({BodySleepEventKind::Wake, b.id});
        } else if (b.type == BodyType::Dynamic) {
            b.sleepTimer = 0.f;
        }
    }

    void solveIslandBatch(u32 batchIdx, SolverConstraint2D* constraints, std::span<BodyRecord2D> bodyVals) noexcept {
        const detail::IslandBatch& batch = islandBuilder.batches[batchIdx];
        for (u32 off = 0; off < batch.islandCount; ++off) {
            const detail::IslandRange& isl = islandBuilder.islands[batch.firstIsland + off];
            if (isl.constraintCount == 0) {
                continue;
            }
            const u32 cBegin = isl.constraintOffset;
            const u32 cEnd = cBegin + isl.constraintCount;

            // Warm Start 적용
            if (settings.warmStarting) {
                for (u32 k = cBegin; k < cEnd; ++k) {
                    const SolverConstraint2D& c = constraints[islandBuilder.islandConstraints[k]];
                    BodyRecord2D& bodyA = bodyVals[c.bodyDenseA];
                    BodyRecord2D& bodyB = bodyVals[c.bodyDenseB];
                    for (u32 pi = 0; pi < c.pointCount; ++pi) {
                        const auto& sp = c.points[pi];
                        if (sp.normalImpulse != 0.f || sp.tangentImpulse != 0.f) {
                            const Vec2 P = c.normal * sp.normalImpulse + c.tangent * sp.tangentImpulse;
                            if (c.isDynA) {
                                bodyA.linearVelocity = bodyA.linearVelocity - P * bodyA.invMass;
                                bodyA.angularVelocity -= bodyA.invInertia * cross(sp.rA, P);
                            }
                            if (c.isDynB) {
                                bodyB.linearVelocity = bodyB.linearVelocity + P * bodyB.invMass;
                                bodyB.angularVelocity += bodyB.invInertia * cross(sp.rB, P);
                            }
                        }
                    }
                }
            }

            // Velocity Solver 반복
            for (u32 iter = 0; iter < settings.velocityIterations; ++iter) {
                for (u32 k = cBegin; k < cEnd; ++k) {
                    SolverConstraint2D& c = constraints[islandBuilder.islandConstraints[k]];
                    BodyRecord2D& bodyA = bodyVals[c.bodyDenseA];
                    BodyRecord2D& bodyB = bodyVals[c.bodyDenseB];
                    for (u32 pi = 0; pi < c.pointCount; ++pi) {
                        auto& sp = c.points[pi];
                        // 1) 마찰(접선)
                        {
                            const Vec2 vA = bodyA.linearVelocity + cross(bodyA.angularVelocity, sp.rA);
                            const Vec2 vB = bodyB.linearVelocity + cross(bodyB.angularVelocity, sp.rB);
                            const f32 vt = dot(vB - vA, c.tangent) - c.surfaceSpeed;
                            const f32 mu = (std::fabs(vt) < settings.tolerance.staticFrictionSpeed) ? c.staticFriction
                                                                                                    : c.friction;
                            f32 lambda = -vt * sp.tangentMass;
                            const f32 maxF = mu * sp.normalImpulse;
                            const f32 newImp = std::clamp(sp.tangentImpulse + lambda, -maxF, maxF);
                            lambda = newImp - sp.tangentImpulse;
                            sp.tangentImpulse = newImp;
                            const Vec2 P = c.tangent * lambda;
                            if (c.isDynA) {
                                bodyA.linearVelocity = bodyA.linearVelocity - P * bodyA.invMass;
                                bodyA.angularVelocity -= bodyA.invInertia * cross(sp.rA, P);
                            }
                            if (c.isDynB) {
                                bodyB.linearVelocity = bodyB.linearVelocity + P * bodyB.invMass;
                                bodyB.angularVelocity += bodyB.invInertia * cross(sp.rB, P);
                            }
                        }
                        // 2) 법선
                        {
                            const Vec2 vA = bodyA.linearVelocity + cross(bodyA.angularVelocity, sp.rA);
                            const Vec2 vB = bodyB.linearVelocity + cross(bodyB.angularVelocity, sp.rB);
                            const f32 vn = dot(vB - vA, c.normal);
                            f32 lambda = -(vn - sp.velocityBias) * sp.normalMass;
                            const f32 newImp = std::max(sp.normalImpulse + lambda, 0.f);
                            lambda = newImp - sp.normalImpulse;
                            sp.normalImpulse = newImp;
                            const Vec2 P = c.normal * lambda;
                            if (c.isDynA) {
                                bodyA.linearVelocity = bodyA.linearVelocity - P * bodyA.invMass;
                                bodyA.angularVelocity -= bodyA.invInertia * cross(sp.rA, P);
                            }
                            if (c.isDynB) {
                                bodyB.linearVelocity = bodyB.linearVelocity + P * bodyB.invMass;
                                bodyB.angularVelocity += bodyB.invInertia * cross(sp.rB, P);
                            }
                        }
                    }
                }
            }

            // Split Impulse 위치 보정
            if (settings.splitImpulse && settings.positionIterations > 0) {
                for (u32 iter = 0; iter < settings.positionIterations; ++iter) {
                    for (u32 k = cBegin; k < cEnd; ++k) {
                        const SolverConstraint2D& c = constraints[islandBuilder.islandConstraints[k]];
                        BodyRecord2D& bodyA = bodyVals[c.bodyDenseA];
                        BodyRecord2D& bodyB = bodyVals[c.bodyDenseB];
                        for (u32 pi = 0; pi < c.pointCount; ++pi) {
                            const auto& sp = c.points[pi];
                            if (sp.positionBias <= 0.f) {
                                continue;
                            }
                            const Vec2 pvA = bodyA.pseudoLinearVelocity + cross(bodyA.pseudoAngularVelocity, sp.rA);
                            const Vec2 pvB = bodyB.pseudoLinearVelocity + cross(bodyB.pseudoAngularVelocity, sp.rB);
                            const f32 pvn = dot(pvB - pvA, c.normal);
                            const f32 lambda = std::max(0.f, (sp.positionBias - pvn) * sp.normalMass);
                            const Vec2 P = c.normal * lambda;
                            if (c.isDynA) {
                                bodyA.pseudoLinearVelocity = bodyA.pseudoLinearVelocity - P * bodyA.invMass;
                                bodyA.pseudoAngularVelocity -= bodyA.invInertia * cross(sp.rA, P);
                            }
                            if (c.isDynB) {
                                bodyB.pseudoLinearVelocity = bodyB.pseudoLinearVelocity + P * bodyB.invMass;
                                bodyB.pseudoAngularVelocity += bodyB.invInertia * cross(sp.rB, P);
                            }
                        }
                    }
                }
            }
        }
    }

    void stepSingle(f32 dt) {
        axiontela::Stopwatch stepSw;
        frameArena.reset();
        pendingCollisionEvents.clear();
        pendingTriggerEvents.clear();
        pendingSleepEvents.clear();
        locked = true;

        auto bodyVals = bodies.values();
        const usize bodyCount = bodyVals.size();
        bodyToDense.clear();
        bodyToDense.reserve(bodyCount);
        for (u32 i = 0; i < bodyCount; ++i) {
            bodyToDense.emplace(bodyVals[i].id.toU64(), i);
        }

        u32 totalTasks = 0;
        f64 integrateForceMs = 0.0;
        f64 bpMs = 0.0;
        f64 npMs = 0.0;
        f64 islMs = 0.0;
        f64 solverMs = 0.0;
        f64 integratePosMs = 0.0;
        u32 narrowTested = 0;
        SolverConstraint2D* constraints = nullptr;
        u32 activeConstraints = 0;

        // TaskGraph 기반 파이프라인 단계 정의
        auto stageIntegrateForces = [&]() {
            axiontela::Stopwatch sw;
            auto runRange = [&](usize bIdx, usize eIdx) {
                for (usize i = bIdx; i < eIdx; ++i) {
                    BodyRecord2D& b = bodyVals[i];
                    b.prevPosition = b.xf.position;
                    b.preStepLinearVelocity = b.linearVelocity;
                    b.preStepAngularVelocity = b.angularVelocity;
                    b.pseudoLinearVelocity = {};
                    b.pseudoAngularVelocity = 0.f;
                    if (!b.active || !b.awake || b.type != BodyType::Dynamic) {
                        b.force = {};
                        b.torque = 0.f;
                        continue;
                    }
                    const Vec2 acc = settings.gravity2D * b.gravityScale + b.force * b.invMass;
                    b.linearVelocity = b.linearVelocity + acc * dt;
                    b.angularVelocity += (b.torque * b.invInertia) * dt;
                    b.linearVelocity = b.linearVelocity * (1.f / (1.f + b.linearDamping * dt));
                    b.angularVelocity *= 1.f / (1.f + b.angularDamping * dt);

                    const f32 speedSq = lengthSquared(b.linearVelocity);
                    const f32 maxLin = settings.limits.maxLinearSpeed;
                    if (speedSq > maxLin * maxLin) {
                        b.linearVelocity = b.linearVelocity * (maxLin / std::sqrt(speedSq));
                    }
                    b.angularVelocity =
                        std::clamp(b.angularVelocity, -settings.limits.maxAngularSpeed, settings.limits.maxAngularSpeed);
                    b.force = {};
                    b.torque = 0.f;
                }
            };
            if (canRunParallel(bodyCount, 256)) {
                axiontela::parallelFor(jobSystem.get(), bodyCount, 128, runRange);
                totalTasks += jobSystem->workerCount() + 1;
            } else {
                runRange(0, bodyCount);
                ++totalTasks;
            }
            integrateForceMs = sw.elapsedMilliseconds();
        };

        auto stageBroadPhase = [&]() {
            axiontela::Stopwatch sw;
            for (ColliderRecord2D& col : colliders) {
                const BodyRecord2D* body = bodies.find(col.body);
                if (!body || !body->active) {
                    continue;
                }
                if (body->type != BodyType::Static && body->awake) {
                    syncColliderProxy(col, *body, body->linearVelocity * dt, false);
                }
            }

            // 읽기 전용 트리 위에서 병렬 Pair 생성
            broadPhase.collectLeaves(bpLeaves);
            if (canRunParallel(bpLeaves.size(), 256)) {
                const usize chunks = std::min<usize>(static_cast<usize>(jobSystem->workerCount()) + 1, bpLeaves.size() / 64);
                const usize per = (bpLeaves.size() + chunks - 1) / chunks;
                chunkPairs.resize(chunks);
                axiontela::parallelFor(jobSystem.get(), chunks, 1, [&](usize cb, usize ce) {
                    for (usize c = cb; c < ce; ++c) {
                        const usize lo = c * per;
                        const usize hi = std::min(bpLeaves.size(), lo + per);
                        if (lo < hi) {
                            broadPhase.computePairsForLeafRange(std::span<const i32>(bpLeaves.data() + lo, hi - lo),
                                                                chunkPairs[c]);
                        } else {
                            chunkPairs[c].clear();
                        }
                    }
                });
                pairs.clear();
                usize total = 0;
                for (usize c = 0; c < chunks; ++c) {
                    total += chunkPairs[c].size();
                }
                pairs.reserve(total);
                for (usize c = 0; c < chunks; ++c) {
                    pairs.insert(pairs.end(), chunkPairs[c].begin(), chunkPairs[c].end());
                }
                totalTasks += static_cast<u32>(chunks);
            } else {
                broadPhase.computeAllPairs(pairs);
                ++totalTasks;
            }

            std::sort(pairs.begin(), pairs.end(), [](const BroadPhasePair& a, const BroadPhasePair& b) {
                return a.proxyA < b.proxyA || (a.proxyA == b.proxyA && a.proxyB < b.proxyB);
            });
            bpMs = sw.elapsedMilliseconds();
        };

        auto stageNarrowPhase = [&]() {
            axiontela::Stopwatch sw;
            const usize pairCount = pairs.size();
            narrowResults.resize(pairCount);

            auto evalRange = [&](usize bIdx, usize eIdx) {
                for (usize i = bIdx; i < eIdx; ++i) {
                    NarrowResult2D& nr = narrowResults[i];
                    nr.valid = false;
                    const BroadPhasePair& pair = pairs[i];
                    if (pair.proxyA >= proxyToCollider.size() || pair.proxyB >= proxyToCollider.size()) {
                        continue;
                    }
                    const ColliderRecord2D* colA = colliders.find(proxyToCollider[pair.proxyA]);
                    const ColliderRecord2D* colB = colliders.find(proxyToCollider[pair.proxyB]);
                    if (!colA || !colB || colA->body == colB->body) {
                        continue;
                    }
                    if (!shouldCollide(colA->filter, colB->filter)) {
                        continue;
                    }
                    const auto itA = bodyToDense.find(colA->body.toU64());
                    const auto itB = bodyToDense.find(colB->body.toU64());
                    if (itA == bodyToDense.end() || itB == bodyToDense.end()) {
                        continue;
                    }
                    const BodyRecord2D& bodyA = bodyVals[itA->second];
                    const BodyRecord2D& bodyB = bodyVals[itB->second];
                    if (!bodyA.active || !bodyB.active) {
                        continue;
                    }
                    const bool isTrigger = colA->isTrigger || colB->isTrigger;
                    if (!isTrigger && bodyA.type != BodyType::Dynamic && bodyB.type != BodyType::Dynamic) {
                        continue;
                    }
                    if (!bodyA.awake && !bodyB.awake) {
                        continue;
                    }
                    const Transform2 xfA = bodyA.xf * colA->localTransform;
                    const Transform2 xfB = bodyB.xf * colB->localTransform;
                    nr.raw.count = 0;
                    collideShapeWithCompound2D(*colA->shape, xfA, *colB->shape, xfB,
                                               isTrigger ? 0.f : settings.tolerance.speculativeDistance, nr.raw);
                    if (nr.raw.count > 0) {
                        nr.valid = true;
                        nr.isTrigger = isTrigger;
                        nr.bodyDenseA = itA->second;
                        nr.bodyDenseB = itB->second;
                        nr.colliderA = colA->id;
                        nr.colliderB = colB->id;
                        nr.matA = colA->material;
                        nr.matB = colB->material;
                        nr.xfA = xfA;
                        nr.xfB = xfB;
                    }
                }
            };

            if (canRunParallel(pairCount, 128)) {
                axiontela::parallelFor(jobSystem.get(), pairCount, 64, evalRange);
                totalTasks += jobSystem->workerCount() + 1;
            } else {
                evalRange(0, pairCount);
                ++totalTasks;
            }

            // 단일 스레드에서 정규 순서대로 ContactCache 병합 및 Manifold 구축 (결정론 보장)
            for (auto& [k, entry] : contactCache) {
                entry.activeThisStep = false;
            }
            manifolds.clear();
            narrowTested = static_cast<u32>(pairCount);

            for (usize i = 0; i < pairCount; ++i) {
                const NarrowResult2D& nr = narrowResults[i];
                if (!nr.valid) {
                    continue;
                }
                BodyRecord2D& bodyA = bodyVals[nr.bodyDenseA];
                BodyRecord2D& bodyB = bodyVals[nr.bodyDenseB];

                if (!nr.isTrigger && nr.raw.points[0].separation <= 0.f) {
                    const f32 wakeLin = settings.tolerance.sleepLinearThreshold * 2.f;
                    const f32 wakeSq = wakeLin * wakeLin;
                    const f32 wakeAng = settings.tolerance.sleepAngularThreshold * 2.f;
                    const bool aMoving = bodyA.awake && (bodyA.type == BodyType::Kinematic ||
                                                         lengthSquared(bodyA.preStepLinearVelocity) > wakeSq ||
                                                         std::fabs(bodyA.preStepAngularVelocity) > wakeAng);
                    const bool bMoving = bodyB.awake && (bodyB.type == BodyType::Kinematic ||
                                                         lengthSquared(bodyB.preStepLinearVelocity) > wakeSq ||
                                                         std::fabs(bodyB.preStepAngularVelocity) > wakeAng);
                    if (bodyA.type == BodyType::Dynamic && !bodyA.awake && bMoving) {
                        wakeBodyInternal(bodyA);
                    }
                    if (bodyB.type == BodyType::Dynamic && !bodyB.awake && aMoving) {
                        wakeBodyInternal(bodyB);
                    }
                }

                ContactManifold2D m{};
                m.bodyA = bodyA.id;
                m.bodyB = bodyB.id;
                m.colliderA = nr.colliderA;
                m.colliderB = nr.colliderB;
                m.normal = nr.raw.normal;
                m.pointCount = nr.raw.count;
                m.isTrigger = nr.isTrigger;

                const CombinedMaterial cm = resolveMaterial2D(settings, nr.matA, nr.matB);
                m.friction = cm.dynamicFriction;
                m.staticFriction = cm.staticFriction;
                m.restitution = cm.restitution;
                const Vec2 tangent = perpLeft(m.normal);
                const Vec2 svA = nr.xfA.rotation.apply({nr.matA.surfaceVelocity.x, nr.matA.surfaceVelocity.y});
                const Vec2 svB = nr.xfB.rotation.apply({nr.matB.surfaceVelocity.x, nr.matB.surfaceVelocity.y});
                m.surfaceSpeed = dot(svB - svA, tangent);

                const ContactPairKey key = makeContactPairKey(nr.colliderA.toU64(), nr.colliderB.toU64());
                auto cacheIt = contactCache.find(key);
                const bool existed = (cacheIt != contactCache.end());
                m.lifetime = existed ? (cacheIt->second.manifold.lifetime + 1) : 1;

                for (u32 pi = 0; pi < nr.raw.count; ++pi) {
                    ContactPoint2D& dst = m.points[pi];
                    dst.worldPointA = nr.raw.points[pi].pointA;
                    dst.worldPointB = nr.raw.points[pi].pointB;
                    dst.localPointA = bodyA.xf.applyInverse(dst.worldPointA);
                    dst.localPointB = bodyB.xf.applyInverse(dst.worldPointB);
                    dst.separation = nr.raw.points[pi].separation;
                    dst.featureId = nr.raw.points[pi].feature;

                    if (existed && settings.warmStarting) {
                        const ContactManifold2D& prev = cacheIt->second.manifold;
                        const f32 breakSq =
                            settings.tolerance.contactBreakThreshold * settings.tolerance.contactBreakThreshold;
                        for (u32 j = 0; j < prev.pointCount; ++j) {
                            const bool sameFeat = (prev.points[j].featureId == dst.featureId);
                            const bool closePos = lengthSquared(prev.points[j].localPointA - dst.localPointA) <= breakSq;
                            if (sameFeat || closePos) {
                                dst.normalImpulse = prev.points[j].normalImpulse;
                                dst.tangentImpulse = prev.points[j].tangentImpulse;
                                break;
                            }
                        }
                    }
                }

                if (existed) {
                    cacheIt->second.manifold = m;
                    cacheIt->second.activeThisStep = true;
                } else {
                    contactCache.emplace(key, CachedContact2D{m, true});
                }
                manifolds.push_back(m);
            }
            npMs = sw.elapsedMilliseconds();
        };

        auto stageIslandsAndSolve = [&]() {
            axiontela::Stopwatch islSw;
            const f32 invDt = dt > 0.f ? (1.f / dt) : 0.f;
            const usize mCount = manifolds.size();
            constraints = mCount > 0 ? frameArena.allocateArray<SolverConstraint2D>(mCount) : nullptr;
            activeConstraints = 0;

            for (usize mi = 0; mi < mCount; ++mi) {
                const ContactManifold2D& m = manifolds[mi];
                if (m.isTrigger || m.pointCount == 0 || constraints == nullptr) {
                    continue;
                }
                const auto itA = bodyToDense.find(m.bodyA.toU64());
                const auto itB = bodyToDense.find(m.bodyB.toU64());
                if (itA == bodyToDense.end() || itB == bodyToDense.end()) {
                    continue;
                }
                const BodyRecord2D& bodyA = bodyVals[itA->second];
                const BodyRecord2D& bodyB = bodyVals[itB->second];

                SolverConstraint2D& c = constraints[activeConstraints++];
                c = SolverConstraint2D{};
                c.manifoldIndex = static_cast<u32>(mi);
                c.bodyDenseA = itA->second;
                c.bodyDenseB = itB->second;
                c.isDynA = (bodyA.type == BodyType::Dynamic);
                c.isDynB = (bodyB.type == BodyType::Dynamic);
                c.normal = m.normal;
                c.tangent = perpLeft(m.normal);
                c.friction = m.friction;
                c.staticFriction = m.staticFriction;
                c.restitution = m.restitution;
                c.surfaceSpeed = m.surfaceSpeed;
                c.pointCount = m.pointCount;

                const Vec2 comA = bodyA.worldCom();
                const Vec2 comB = bodyB.worldCom();
                for (u32 pi = 0; pi < m.pointCount; ++pi) {
                    const ContactPoint2D& cp = m.points[pi];
                    auto& sp = c.points[pi];
                    const Vec2 mid = (cp.worldPointA + cp.worldPointB) * 0.5f;
                    sp.rA = mid - comA;
                    sp.rB = mid - comB;
                    sp.separation = cp.separation;
                    sp.normalImpulse = settings.warmStarting ? cp.normalImpulse : 0.f;
                    sp.tangentImpulse = settings.warmStarting ? cp.tangentImpulse : 0.f;

                    const f32 rnA = cross(sp.rA, c.normal);
                    const f32 rnB = cross(sp.rB, c.normal);
                    const f32 kN = bodyA.invMass + bodyB.invMass + bodyA.invInertia * rnA * rnA +
                                   bodyB.invInertia * rnB * rnB;
                    sp.normalMass = kN > 1.0e-10f ? (1.f / kN) : 0.f;

                    const f32 rtA = cross(sp.rA, c.tangent);
                    const f32 rtB = cross(sp.rB, c.tangent);
                    const f32 kT = bodyA.invMass + bodyB.invMass + bodyA.invInertia * rtA * rtA +
                                   bodyB.invInertia * rtB * rtB;
                    sp.tangentMass = kT > 1.0e-10f ? (1.f / kT) : 0.f;

                    const Vec2 vA = bodyA.linearVelocity + cross(bodyA.angularVelocity, sp.rA);
                    const Vec2 vB = bodyB.linearVelocity + cross(bodyB.angularVelocity, sp.rB);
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
                }
            }

            struct Endpoint {
                u32 idxA;
                u32 idxB;
                bool isDynA;
                bool isDynB;
            };
            islandBuilder.build(
                static_cast<u32>(bodyCount), activeConstraints,
                [&](u32 bi) noexcept { return bodyVals[bi].active && bodyVals[bi].type == BodyType::Dynamic; },
                [&](u32 ci) noexcept {
                    return Endpoint{constraints[ci].bodyDenseA, constraints[ci].bodyDenseB, constraints[ci].isDynA,
                                    constraints[ci].isDynB};
                },
                24u);
            islMs = islSw.elapsedMilliseconds();

            // Parallel Island Solver
            axiontela::Stopwatch solvSw;
            const usize batchCount = islandBuilder.batches.size();
            if (canRunParallel(batchCount, 2)) {
                axiontela::parallelFor(jobSystem.get(), batchCount, 1, [&](usize bIdx, usize eIdx) {
                    for (usize bi = bIdx; bi < eIdx; ++bi) {
                        solveIslandBatch(static_cast<u32>(bi), constraints, bodyVals);
                    }
                });
                totalTasks += static_cast<u32>(batchCount);
            } else {
                for (usize bi = 0; bi < batchCount; ++bi) {
                    solveIslandBatch(static_cast<u32>(bi), constraints, bodyVals);
                }
                ++totalTasks;
            }

            // 솔버 결과(누적 충격량)를 Manifold 및 ContactCache 에 기록
            for (u32 ci = 0; ci < activeConstraints; ++ci) {
                const SolverConstraint2D& c = constraints[ci];
                ContactManifold2D& m = manifolds[c.manifoldIndex];
                for (u32 pi = 0; pi < c.pointCount; ++pi) {
                    m.points[pi].normalImpulse = c.points[pi].normalImpulse;
                    m.points[pi].tangentImpulse = c.points[pi].tangentImpulse;
                }
                const ContactPairKey key = makeContactPairKey(m.colliderA.toU64(), m.colliderB.toU64());
                if (auto it = contactCache.find(key); it != contactCache.end()) {
                    it->second.manifold = m;
                }
            }
            solverMs = solvSw.elapsedMilliseconds();
        };

        auto stageIntegratePositionsAndSleep = [&]() {
            axiontela::Stopwatch sw;
            auto integrateRange = [&](usize bIdx, usize eIdx) {
                for (usize i = bIdx; i < eIdx; ++i) {
                    BodyRecord2D& b = bodyVals[i];
                    if (!b.active) {
                        continue;
                    }
                    if (b.type == BodyType::Kinematic) {
                        b.xf.position = b.xf.position + b.linearVelocity * dt;
                        b.xf.rotation = integrateRotation(b.xf.rotation, b.angularVelocity, dt);
                    } else if (b.type == BodyType::Dynamic && b.awake) {
                        const Vec2 totalLin = b.linearVelocity + b.pseudoLinearVelocity;
                        const f32 totalAng = b.angularVelocity + b.pseudoAngularVelocity;
                        const Vec2 oldWorldCom = b.worldCom();
                        b.xf.rotation = integrateRotation(b.xf.rotation, totalAng, dt);
                        const Vec2 newWorldCom = oldWorldCom + totalLin * dt;
                        b.xf.position = newWorldCom - b.xf.rotation.apply(b.localCom);

                        if (settings.allowSleeping && b.allowSleep) {
                            const f32 linSq = lengthSquared(b.linearVelocity);
                            const f32 angAbs = std::fabs(b.angularVelocity);
                            if (linSq <= settings.tolerance.sleepLinearThreshold * settings.tolerance.sleepLinearThreshold &&
                                angAbs <= settings.tolerance.sleepAngularThreshold) {
                                b.sleepTimer += dt;
                            } else {
                                b.sleepTimer = 0.f;
                            }
                        } else {
                            b.sleepTimer = 0.f;
                        }
                    }
                }
            };
            if (canRunParallel(bodyCount, 256)) {
                axiontela::parallelFor(jobSystem.get(), bodyCount, 128, integrateRange);
                totalTasks += jobSystem->workerCount() + 1;
            } else {
                integrateRange(0, bodyCount);
                ++totalTasks;
            }

            // Island 단위 수면 판정 (이미 구축된 islandBuilder 재사용)
            if (settings.allowSleeping) {
                for (const detail::IslandRange& isl : islandBuilder.islands) {
                    f32 minSleep = kMaxFloat;
                    bool canSleep = true;
                    bool anyAwake = false;
                    for (u32 k = 0; k < isl.bodyCount; ++k) {
                        const BodyRecord2D& b = bodyVals[islandBuilder.islandBodies[isl.bodyOffset + k]];
                        if (!b.allowSleep) {
                            canSleep = false;
                            break;
                        }
                        if (b.awake) {
                            anyAwake = true;
                            minSleep = std::min(minSleep, b.sleepTimer);
                        }
                    }
                    if (canSleep && anyAwake && minSleep >= settings.tolerance.sleepTimeThreshold) {
                        for (u32 k = 0; k < isl.bodyCount; ++k) {
                            BodyRecord2D& b = bodyVals[islandBuilder.islandBodies[isl.bodyOffset + k]];
                            if (b.awake) {
                                b.awake = false;
                                b.linearVelocity = {};
                                b.angularVelocity = 0.f;
                                pendingSleepEvents.push_back({BodySleepEventKind::Sleep, b.id});
                            }
                        }
                    }
                }
            }

            // 적분 후 콜라이더 프록시 동기화
            for (ColliderRecord2D& col : colliders) {
                const BodyRecord2D* body = bodies.find(col.body);
                if (!body || !body->active || body->type == BodyType::Static) {
                    continue;
                }
                syncColliderProxy(col, *body, body->xf.position - body->prevPosition, false);
            }
            integratePosMs = sw.elapsedMilliseconds();
        };

        // 파이프라인 실행: 병렬 모드에서는 Axiontela TaskGraph 로 단계 의존성 관리
        if (jobSystem && jobSystem->workerCount() > 0 && settings.executionMode != ExecutionMode::Sequential) {
            axiontela::TaskGraph graph;
            const auto n1 = graph.addNode(stageIntegrateForces, axiontela::TaskPriority::High);
            const auto n2 = graph.addNode(stageBroadPhase, axiontela::TaskPriority::High);
            const auto n3 = graph.addNode(stageNarrowPhase, axiontela::TaskPriority::High);
            const auto n4 = graph.addNode(stageIslandsAndSolve, axiontela::TaskPriority::High);
            const auto n5 = graph.addNode(stageIntegratePositionsAndSleep, axiontela::TaskPriority::High);
            (void)graph.addDependency(n1, n2);
            (void)graph.addDependency(n2, n3);
            (void)graph.addDependency(n3, n4);
            (void)graph.addDependency(n4, n5);
            (void)graph.run(*jobSystem);
        } else {
            stageIntegrateForces();
            stageBroadPhase();
            stageNarrowPhase();
            stageIslandsAndSolve();
            stageIntegratePositionsAndSleep();
        }

        // 이벤트 수집 및 비활성 캐시 정리
        for (const ContactManifold2D& m : manifolds) {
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
                const ContactManifold2D& m = it->second.manifold;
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

        // 통계 집계
        u32 staticCnt = 0, kinCnt = 0, dynCnt = 0, activeCnt = 0, sleepCnt = 0;
        for (const BodyRecord2D& b : bodyVals) {
            if (b.type == BodyType::Static) {
                ++staticCnt;
            } else if (b.type == BodyType::Kinematic) {
                ++kinCnt;
                if (b.active) {
                    ++activeCnt;
                }
            } else {
                ++dynCnt;
                if (b.active) {
                    if (b.awake) {
                        ++activeCnt;
                    } else {
                        ++sleepCnt;
                    }
                }
            }
        }
        ++stats.stepCount;
        stats.bodyCount = static_cast<u32>(bodyCount);
        stats.staticBodyCount = staticCnt;
        stats.kinematicBodyCount = kinCnt;
        stats.dynamicBodyCount = dynCnt;
        stats.activeBodyCount = activeCnt;
        stats.sleepingBodyCount = sleepCnt;
        stats.colliderCount = static_cast<u32>(colliders.size());
        stats.broadPhaseProxyCount = broadPhase.proxyCount();
        stats.broadPhaseCandidateCount = static_cast<u32>(pairs.size());
        stats.narrowPhasePairCount = narrowTested;
        stats.manifoldCount = static_cast<u32>(manifolds.size());
        u32 totalPts = 0;
        for (const auto& m : manifolds) {
            totalPts += m.pointCount;
        }
        stats.contactPointCount = totalPts;
        stats.constraintCount = activeConstraints;
        stats.islandCount = static_cast<u32>(islandBuilder.islands.size());
        stats.solverIterations = settings.velocityIterations;
        stats.workerCount = jobSystem ? jobSystem->workerCount() : 0u;
        stats.taskCount = totalTasks;
        stats.broadPhaseTimeMs = bpMs;
        stats.narrowPhaseTimeMs = npMs;
        stats.islandBuildTimeMs = islMs;
        stats.solverTimeMs = solverMs;
        stats.integrateTimeMs = integrateForceMs + integratePosMs;
        stats.frameArenaBytesUsed = frameArena.bytesUsed();
        stats.frameArenaBytesReserved = frameArena.bytesReserved();
        stats.estimatedBodyStorageBytes =
            bodyCount * sizeof(BodyRecord2D) + colliders.size() * sizeof(ColliderRecord2D);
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
PhysicsWorld2D::PhysicsWorld2D(const PhysicsSettings& settings)
    : m_impl(std::make_unique<Impl>(isValidSettings(settings) ? settings : PhysicsSettings{})) {}
PhysicsWorld2D::~PhysicsWorld2D() = default;
PhysicsWorld2D::PhysicsWorld2D(PhysicsWorld2D&&) noexcept = default;
PhysicsWorld2D& PhysicsWorld2D::operator=(PhysicsWorld2D&&) noexcept = default;

const PhysicsSettings& PhysicsWorld2D::settings() const noexcept {
    return m_impl->settings;
}

Status PhysicsWorld2D::setSettings(const PhysicsSettings& settings) noexcept {
    if (!isValidSettings(settings)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid PhysicsSettings");
    }
    m_impl->settings = settings;
    m_impl->rebuildJobSystem();
    return {};
}

void PhysicsWorld2D::setGravity(Vec2 gravity) noexcept {
    if (isFinite(gravity)) {
        m_impl->settings.gravity2D = gravity;
    }
}

Vec2 PhysicsWorld2D::gravity() const noexcept {
    return m_impl->settings.gravity2D;
}

void PhysicsWorld2D::setEventCallbacks(WorldEventCallbacks2D callbacks) {
    m_impl->callbacks = std::move(callbacks);
}

bool PhysicsWorld2D::isLocked() const noexcept {
    return m_impl->locked;
}

PhysicsStatistics PhysicsWorld2D::statistics() const noexcept {
    return m_impl->stats;
}

Status PhysicsWorld2D::applyCommands(const PhysicsCommandBuffer2D& buffer) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld2D is locked");
    }
    for (const PhysicsCommand2D& c : buffer.commands()) {
        switch (c.kind) {
        case PhysicsCommandKind::CreateBody:
            (void)createBody(c.bodyDesc);
            break;
        case PhysicsCommandKind::DestroyBody:
            (void)destroyBody(c.body);
            break;
        case PhysicsCommandKind::AddCollider:
            (void)addCollider(c.body, c.colliderDesc);
            break;
        case PhysicsCommandKind::RemoveCollider:
            (void)removeCollider(c.collider);
            break;
        case PhysicsCommandKind::ApplyForce:
            (void)applyForce(c.body, c.vecA);
            break;
        case PhysicsCommandKind::ApplyForceAtPoint:
            (void)applyForceAtPoint(c.body, c.vecA, c.vecB);
            break;
        case PhysicsCommandKind::ApplyTorque:
            (void)applyTorque(c.body, c.scalar);
            break;
        case PhysicsCommandKind::ApplyLinearImpulse:
            (void)applyLinearImpulse(c.body, c.vecA);
            break;
        case PhysicsCommandKind::ApplyImpulseAtPoint:
            (void)applyImpulseAtPoint(c.body, c.vecA, c.vecB);
            break;
        case PhysicsCommandKind::ApplyAngularImpulse:
            (void)applyAngularImpulse(c.body, c.scalar);
            break;
        case PhysicsCommandKind::Teleport:
            (void)teleport(c.body, c.vecA, c.scalar);
            break;
        case PhysicsCommandKind::SetLinearVelocity:
            (void)setLinearVelocity(c.body, c.vecA);
            break;
        case PhysicsCommandKind::SetAngularVelocity:
            (void)setAngularVelocity(c.body, c.scalar);
            break;
        case PhysicsCommandKind::WakeUp:
            (void)wakeUp(c.body);
            break;
        case PhysicsCommandKind::Sleep:
            (void)sleep(c.body);
            break;
        case PhysicsCommandKind::SetActive:
            (void)setActive(c.body, c.flag);
            break;
        case PhysicsCommandKind::SetColliderMaterial:
            (void)setColliderMaterial(c.collider, c.material);
            break;
        case PhysicsCommandKind::SetColliderFilter:
            (void)setColliderFilter(c.collider, c.filter);
            break;
        }
    }
    return {};
}

Result<u32> PhysicsWorld2D::step(f32 dt) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld2D is locked");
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

Status PhysicsWorld2D::stepFixed(f32 fixedDt) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld2D is locked");
    }
    if (!isValidPositive(fixedDt)) {
        return makeError(ErrorCode::InvalidArgument, "fixedDt must be positive and finite");
    }
    m_impl->stepSingle(fixedDt);
    return {};
}

void PhysicsWorld2D::clear() {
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

Result<BodyId2D> PhysicsWorld2D::createBody(const BodyDesc2D& desc) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld2D is locked");
    }
    if (m_impl->bodies.size() >= m_impl->settings.limits.maxBodies) {
        return makeError(ErrorCode::OutOfRange, "maxBodies limit exceeded");
    }
    if (!isFinite(desc.position) || !isFinite(desc.rotation) || !isFinite(desc.linearVelocity) ||
        !isFinite(desc.angularVelocity) || !isValidNonNegative(desc.linearDamping) ||
        !isValidNonNegative(desc.angularDamping) || !isFinite(desc.gravityScale)) {
        return makeError(ErrorCode::InvalidArgument, "BodyDesc2D contains invalid numeric parameters");
    }
    if (desc.overrideMass && desc.type == BodyType::Dynamic &&
        (!isValidPositive(desc.mass) || !isValidNonNegative(desc.inertia))) {
        return makeError(ErrorCode::InvalidArgument, "Invalid custom mass or inertia");
    }
    if (desc.shape) {
        if (!isValidMaterial(desc.material)) {
            return makeError(ErrorCode::InvalidArgument, "Invalid collider material");
        }
        if (desc.type == BodyType::Dynamic && !desc.isTrigger && !desc.shape->supportsDynamic()) {
            return makeError(ErrorCode::Unsupported, "Shape2D does not support Dynamic body");
        }
    }

    BodyRecord2D rec{};
    rec.type = desc.type;
    rec.xf = {desc.position, Rot2::fromAngle(desc.rotation)};
    rec.prevPosition = desc.position;
    rec.linearVelocity = desc.type == BodyType::Static ? Vec2{} : desc.linearVelocity;
    rec.angularVelocity = desc.type == BodyType::Static ? 0.f : desc.angularVelocity;
    rec.linearDamping = desc.linearDamping;
    rec.angularDamping = desc.angularDamping;
    rec.gravityScale = desc.gravityScale;
    rec.allowSleep = desc.allowSleep;
    rec.awake = desc.type == BodyType::Static ? false : desc.awake;
    rec.fixedRotation = desc.fixedRotation;
    rec.overrideMass = desc.overrideMass;
    rec.customMass = desc.mass;
    rec.customInertia = desc.inertia;
    rec.motionQuality = desc.motionQuality;
    rec.userData = desc.userData;

    const BodyId2D id = m_impl->bodies.insert(std::move(rec));
    BodyRecord2D* stored = m_impl->bodies.find(id);
    stored->id = id;
    m_impl->recomputeBodyMass(*stored);

    if (desc.shape) {
        ColliderDesc2D cdesc{};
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

Status PhysicsWorld2D::destroyBody(BodyId2D body) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld2D is locked");
    }
    BodyRecord2D* rec = m_impl->bodies.find(body);
    if (!rec) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    axiontela::SmallVector<ColliderId2D, 8> toRemove;
    for (const ColliderId2D cid : rec->colliders) {
        toRemove.push_back(cid);
    }
    for (const ColliderId2D cid : toRemove) {
        if (ColliderRecord2D* col = m_impl->colliders.find(cid)) {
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

bool PhysicsWorld2D::isValid(BodyId2D body) const noexcept {
    return m_impl->bodies.contains(body);
}

u32 PhysicsWorld2D::bodyCount() const noexcept {
    return static_cast<u32>(m_impl->bodies.size());
}

Result<ColliderId2D> PhysicsWorld2D::addCollider(BodyId2D body, const ColliderDesc2D& desc) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld2D is locked");
    }
    BodyRecord2D* brec = m_impl->bodies.find(body);
    if (!brec) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (m_impl->colliders.size() >= m_impl->settings.limits.maxColliders) {
        return makeError(ErrorCode::OutOfRange, "maxColliders limit exceeded");
    }
    if (!desc.shape || !isValidTransform2(desc.localTransform) || !isValidMaterial(desc.material)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid ColliderDesc2D");
    }
    if (brec->type == BodyType::Dynamic && !desc.isTrigger && !desc.shape->supportsDynamic()) {
        return makeError(ErrorCode::Unsupported, "Shape2D does not support Dynamic body");
    }

    ColliderRecord2D crec{};
    crec.body = body;
    crec.shape = desc.shape;
    crec.localTransform = {desc.localTransform.position, normalizeSafeRot2(desc.localTransform.rotation)};
    crec.material = desc.material;
    crec.filter = desc.filter;
    crec.isTrigger = desc.isTrigger;
    crec.userData = desc.userData;

    const ColliderId2D cid = m_impl->colliders.insert(std::move(crec));
    ColliderRecord2D* stored = m_impl->colliders.find(cid);
    stored->id = cid;
    brec->colliders.push_back(cid);
    m_impl->recomputeBodyMass(*brec);
    m_impl->syncColliderProxy(*stored, *brec, {}, false);
    return cid;
}

Status PhysicsWorld2D::removeCollider(ColliderId2D collider) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld2D is locked");
    }
    ColliderRecord2D* col = m_impl->colliders.find(collider);
    if (!col) {
        return makeError(ErrorCode::NotFound, "ColliderId2D not found");
    }
    const BodyId2D bid = col->body;
    if (col->proxyId != kNullProxy) {
        m_impl->broadPhase.removeProxy(col->proxyId);
        if (static_cast<usize>(col->proxyId) < m_impl->proxyToCollider.size()) {
            m_impl->proxyToCollider[col->proxyId] = {};
        }
    }
    m_impl->colliders.erase(collider);
    if (BodyRecord2D* brec = m_impl->bodies.find(bid)) {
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

bool PhysicsWorld2D::isValid(ColliderId2D collider) const noexcept {
    return m_impl->colliders.contains(collider);
}

u32 PhysicsWorld2D::colliderCount() const noexcept {
    return static_cast<u32>(m_impl->colliders.size());
}

Result<BodyId2D> PhysicsWorld2D::colliderBody(ColliderId2D collider) const noexcept {
    const ColliderRecord2D* col = m_impl->colliders.find(collider);
    return col ? Result<BodyId2D>(col->body) : makeError(ErrorCode::NotFound, "ColliderId2D not found");
}

Status PhysicsWorld2D::setColliderMaterial(ColliderId2D collider, const Material& material) noexcept {
    if (!isValidMaterial(material)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid Material");
    }
    ColliderRecord2D* col = m_impl->colliders.find(collider);
    if (!col) {
        return makeError(ErrorCode::NotFound, "ColliderId2D not found");
    }
    col->material = material;
    if (BodyRecord2D* b = m_impl->bodies.find(col->body)) {
        m_impl->recomputeBodyMass(*b);
    }
    return {};
}

Status PhysicsWorld2D::setColliderFilter(ColliderId2D collider, const CollisionFilter& filter) noexcept {
    ColliderRecord2D* col = m_impl->colliders.find(collider);
    if (!col) {
        return makeError(ErrorCode::NotFound, "ColliderId2D not found");
    }
    col->filter = filter;
    return {};
}

Result<Aabb2> PhysicsWorld2D::colliderBounds(ColliderId2D collider) const noexcept {
    const ColliderRecord2D* col = m_impl->colliders.find(collider);
    return col ? Result<Aabb2>(col->worldBounds) : makeError(ErrorCode::NotFound, "ColliderId2D not found");
}

Result<BodyType> PhysicsWorld2D::bodyType(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<BodyType>(b->type) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}
Result<Transform2> PhysicsWorld2D::transform(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<Transform2>(b->xf) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}
Result<Vec2> PhysicsWorld2D::position(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<Vec2>(b->xf.position) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}
Result<f32> PhysicsWorld2D::rotation(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<f32>(b->xf.rotation.angle()) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}
Result<Vec2> PhysicsWorld2D::linearVelocity(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<Vec2>(b->linearVelocity) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}
Result<f32> PhysicsWorld2D::angularVelocity(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<f32>(b->angularVelocity) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}
Result<f32> PhysicsWorld2D::mass(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<f32>(b->mass) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}
Result<f32> PhysicsWorld2D::inertia(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<f32>(b->inertia) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}
Result<bool> PhysicsWorld2D::isAwake(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<bool>(b->awake) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}
Result<bool> PhysicsWorld2D::isActive(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<bool>(b->active) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}
Result<u64> PhysicsWorld2D::userData(BodyId2D body) const noexcept {
    const BodyRecord2D* b = m_impl->bodies.find(body);
    return b ? Result<u64>(b->userData) : makeError(ErrorCode::NotFound, "BodyId2D not found");
}

Status PhysicsWorld2D::teleport(BodyId2D body, Vec2 position, f32 rotation) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld2D is locked");
    }
    if (!isFinite(position) || !isFinite(rotation)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid teleport transform");
    }
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    b->xf = {position, Rot2::fromAngle(rotation)};
    b->prevPosition = position;
    if (b->type == BodyType::Dynamic) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    for (const ColliderId2D cid : b->colliders) {
        if (ColliderRecord2D* col = m_impl->colliders.find(cid)) {
            m_impl->syncColliderProxy(*col, *b, {}, true);
        }
    }
    return {};
}

Status PhysicsWorld2D::setLinearVelocity(BodyId2D body, Vec2 velocity) noexcept {
    if (!isFinite(velocity)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid velocity");
    }
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (b->type == BodyType::Static) {
        return {};
    }
    b->linearVelocity = velocity;
    if (lengthSquared(velocity) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld2D::setAngularVelocity(BodyId2D body, f32 omega) noexcept {
    if (!isFinite(omega)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid angular velocity");
    }
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (b->type == BodyType::Static) {
        return {};
    }
    b->angularVelocity = b->fixedRotation ? 0.f : omega;
    if (std::fabs(omega) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld2D::applyForce(BodyId2D body, Vec2 force) noexcept {
    if (!isFinite(force)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid force");
    }
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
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

Status PhysicsWorld2D::applyForceAtPoint(BodyId2D body, Vec2 force, Vec2 worldPoint) noexcept {
    if (!isFinite(force) || !isFinite(worldPoint)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid force or point");
    }
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->force = b->force + force;
    b->torque += cross(worldPoint - b->worldCom(), force);
    if (lengthSquared(force) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld2D::applyTorque(BodyId2D body, f32 torque) noexcept {
    if (!isFinite(torque)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid torque");
    }
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->torque += torque;
    if (std::fabs(torque) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld2D::applyLinearImpulse(BodyId2D body, Vec2 impulse) noexcept {
    if (!isFinite(impulse)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid impulse");
    }
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->linearVelocity = b->linearVelocity + impulse * b->invMass;
    if (lengthSquared(impulse) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld2D::applyImpulseAtPoint(BodyId2D body, Vec2 impulse, Vec2 worldPoint) noexcept {
    if (!isFinite(impulse) || !isFinite(worldPoint)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid impulse or point");
    }
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->linearVelocity = b->linearVelocity + impulse * b->invMass;
    b->angularVelocity += b->invInertia * cross(worldPoint - b->worldCom(), impulse);
    if (lengthSquared(impulse) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld2D::applyAngularImpulse(BodyId2D body, f32 impulse) noexcept {
    if (!isFinite(impulse)) {
        return makeError(ErrorCode::InvalidArgument, "Invalid angular impulse");
    }
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (b->type != BodyType::Dynamic) {
        return {};
    }
    b->angularVelocity += b->invInertia * impulse;
    if (std::fabs(impulse) > 0.f) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld2D::wakeUp(BodyId2D body) noexcept {
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (b->type == BodyType::Dynamic) {
        b->awake = true;
        b->sleepTimer = 0.f;
    }
    return {};
}

Status PhysicsWorld2D::sleep(BodyId2D body) noexcept {
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (b->type == BodyType::Dynamic) {
        b->awake = false;
        b->linearVelocity = {};
        b->angularVelocity = 0.f;
    }
    return {};
}

Status PhysicsWorld2D::setActive(BodyId2D body, bool active) {
    if (m_impl->locked) {
        return makeError(ErrorCode::PermissionDenied, "PhysicsWorld2D is locked");
    }
    BodyRecord2D* b = m_impl->bodies.find(body);
    if (!b) {
        return makeError(ErrorCode::NotFound, "BodyId2D not found");
    }
    if (b->active == active) {
        return {};
    }
    b->active = active;
    for (const ColliderId2D cid : b->colliders) {
        if (ColliderRecord2D* col = m_impl->colliders.find(cid)) {
            m_impl->syncColliderProxy(*col, *b, {}, false);
        }
    }
    return {};
}

std::span<const ContactManifold2D> PhysicsWorld2D::contactManifolds() const noexcept {
    return m_impl->manifolds;
}

std::optional<RaycastHit2D> PhysicsWorld2D::raycastClosest(Vec2 origin, Vec2 direction, f32 maxDistance,
                                                           const QueryFilter2D& filter) const {
    const f32 dLen = length(direction);
    if (!isFinite(origin) || !isFinite(direction) || !isValidNonNegative(maxDistance) || dLen <= 1.0e-8f) {
        return std::nullopt;
    }
    const Vec2 dir = direction / dLen;
    std::optional<RaycastHit2D> best;
    m_impl->broadPhase.raycast(origin, dir, maxDistance, [&](i32 proxyId, u32, f32& maxT) {
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord2D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord2D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        const detail::RayHit2Local h =
            detail::raycastShape2D(*col->shape, body->xf * col->localTransform, origin, dir, maxT);
        if (h.hit && (!best || h.t < best->distance)) {
            best = RaycastHit2D{body->id, col->id, h.point, h.normal, maxDistance > 0.f ? (h.t / maxDistance) : 0.f,
                                h.t};
            maxT = h.t;
        }
        return true;
    });
    return best;
}

bool PhysicsWorld2D::raycastAny(Vec2 origin, Vec2 direction, f32 maxDistance, const QueryFilter2D& filter) const {
    const f32 dLen = length(direction);
    if (!isFinite(origin) || !isFinite(direction) || !isValidNonNegative(maxDistance) || dLen <= 1.0e-8f) {
        return false;
    }
    const Vec2 dir = direction / dLen;
    bool found = false;
    m_impl->broadPhase.raycast(origin, dir, maxDistance, [&](i32 proxyId, u32, f32& maxT) {
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord2D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord2D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        if (detail::raycastShape2D(*col->shape, body->xf * col->localTransform, origin, dir, maxT).hit) {
            found = true;
            return false;
        }
        return true;
    });
    return found;
}

usize PhysicsWorld2D::raycastAll(Vec2 origin, Vec2 direction, f32 maxDistance, std::span<RaycastHit2D> outHits,
                                 const QueryFilter2D& filter) const {
    auto all = raycastAll(origin, direction, maxDistance, filter);
    const usize n = std::min(all.size(), outHits.size());
    for (usize i = 0; i < n; ++i) {
        outHits[i] = all[i];
    }
    return n;
}

std::vector<RaycastHit2D> PhysicsWorld2D::raycastAll(Vec2 origin, Vec2 direction, f32 maxDistance,
                                                     const QueryFilter2D& filter) const {
    std::vector<RaycastHit2D> hits;
    const f32 dLen = length(direction);
    if (!isFinite(origin) || !isFinite(direction) || !isValidNonNegative(maxDistance) || dLen <= 1.0e-8f) {
        return hits;
    }
    const Vec2 dir = direction / dLen;
    m_impl->broadPhase.raycast(origin, dir, maxDistance, [&](i32 proxyId, u32, f32& maxT) {
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord2D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord2D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        const detail::RayHit2Local h =
            detail::raycastShape2D(*col->shape, body->xf * col->localTransform, origin, dir, maxT);
        if (h.hit) {
            hits.push_back(
                {body->id, col->id, h.point, h.normal, maxDistance > 0.f ? (h.t / maxDistance) : 0.f, h.t});
        }
        return true;
    });
    std::sort(hits.begin(), hits.end(), [](const RaycastHit2D& a, const RaycastHit2D& b) {
        return a.distance < b.distance || (a.distance == b.distance && a.collider < b.collider);
    });
    return hits;
}

usize PhysicsWorld2D::overlapAabb(const Aabb2& aabb, std::span<OverlapHit2D> outHits,
                                  const QueryFilter2D& filter) const {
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
        const ColliderRecord2D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col || !col->worldBounds.overlaps(aabb)) {
            return true;
        }
        const BodyRecord2D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        outHits[count++] = {body->id, col->id};
        return count < outHits.size();
    });
    return count;
}

usize PhysicsWorld2D::overlapCircle(Vec2 center, f32 radius, std::span<OverlapHit2D> outHits,
                                    const QueryFilter2D& filter) const {
    if (!isFinite(center) || !isValidPositive(radius) || outHits.empty()) {
        return 0;
    }
    const CircleShape2D circle(radius);
    const Transform2 xf{center, {}};
    const Aabb2 aabb = circle.computeBounds(xf);
    usize count = 0;
    m_impl->broadPhase.query(aabb, [&](i32 proxyId, u32) {
        if (count >= outHits.size()) {
            return false;
        }
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord2D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord2D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        detail::Manifold2 m{};
        collideShapeWithCompound2D(circle, xf, *col->shape, body->xf * col->localTransform, 0.f, m);
        if (m.count > 0) {
            outHits[count++] = {body->id, col->id};
        }
        return count < outHits.size();
    });
    return count;
}

usize PhysicsWorld2D::overlapBox(const Transform2& xf, Vec2 halfExtents, std::span<OverlapHit2D> outHits,
                                 const QueryFilter2D& filter) const {
    if (!isValidTransform2(xf) || !isFinite(halfExtents) || halfExtents.x <= 0.f || halfExtents.y <= 0.f ||
        outHits.empty()) {
        return 0;
    }
    const BoxShape2D box(halfExtents);
    const Aabb2 aabb = box.computeBounds(xf);
    usize count = 0;
    m_impl->broadPhase.query(aabb, [&](i32 proxyId, u32) {
        if (count >= outHits.size()) {
            return false;
        }
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord2D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord2D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        detail::Manifold2 m{};
        collideShapeWithCompound2D(box, xf, *col->shape, body->xf * col->localTransform, 0.f, m);
        if (m.count > 0) {
            outHits[count++] = {body->id, col->id};
        }
        return count < outHits.size();
    });
    return count;
}

std::optional<ShapeCastHit2D> PhysicsWorld2D::shapeCast(const Shape2D& shape, const Transform2& startXf,
                                                        Vec2 displacement, const QueryFilter2D& filter) const {
    if (!isValidTransform2(startXf) || !isFinite(displacement)) {
        return std::nullopt;
    }
    const Aabb2 startB = shape.computeBounds(startXf);
    const Transform2 endXf{startXf.position + displacement, startXf.rotation};
    const Aabb2 swept = unionOf(startB, shape.computeBounds(endXf));

    std::optional<ShapeCastHit2D> best;
    m_impl->broadPhase.query(swept, [&](i32 proxyId, u32) {
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord2D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord2D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        const Transform2 targetXf = body->xf * col->localTransform;
        detail::Manifold2 m0{};
        collideShapeWithCompound2D(shape, startXf, *col->shape, targetXf, 0.f, m0);
        if (m0.count > 0) {
            best = ShapeCastHit2D{body->id, col->id, m0.points[0].pointB, -m0.normal, 0.f, true};
            return false;
        }
        constexpr int kSamples = 16;
        const f32 upperLimit = best ? best->fraction : 1.f;
        f32 prevT = 0.f;
        for (int s = 1; s <= kSamples; ++s) {
            const f32 t = upperLimit * (static_cast<f32>(s) / static_cast<f32>(kSamples));
            const Transform2 curXf{startXf.position + displacement * t, startXf.rotation};
            detail::Manifold2 m{};
            collideShapeWithCompound2D(shape, curXf, *col->shape, targetXf, 0.f, m);
            if (m.count > 0) {
                f32 lo = prevT;
                f32 hi = t;
                detail::Manifold2 hitM = m;
                for (int b = 0; b < 10; ++b) {
                    const f32 mid = 0.5f * (lo + hi);
                    const Transform2 midXf{startXf.position + displacement * mid, startXf.rotation};
                    detail::Manifold2 mm{};
                    collideShapeWithCompound2D(shape, midXf, *col->shape, targetXf, 0.f, mm);
                    if (mm.count > 0) {
                        hi = mid;
                        hitM = mm;
                    } else {
                        lo = mid;
                    }
                }
                if (!best || hi < best->fraction) {
                    best = ShapeCastHit2D{body->id, col->id, hitM.points[0].pointB, -hitM.normal, hi, false};
                }
                break;
            }
            prevT = t;
        }
        return true;
    });
    return best;
}

std::optional<ClosestPointHit2D> PhysicsWorld2D::closestPoint(Vec2 point, f32 maxDistance,
                                                              const QueryFilter2D& filter) const {
    if (!isFinite(point) || !isValidNonNegative(maxDistance)) {
        return std::nullopt;
    }
    const Aabb2 queryBox{point - Vec2{maxDistance, maxDistance}, point + Vec2{maxDistance, maxDistance}};
    std::optional<ClosestPointHit2D> best;
    m_impl->broadPhase.query(queryBox, [&](i32 proxyId, u32) {
        if (proxyId < 0 || static_cast<usize>(proxyId) >= m_impl->proxyToCollider.size()) {
            return true;
        }
        const ColliderRecord2D* col = m_impl->colliders.find(m_impl->proxyToCollider[proxyId]);
        if (!col) {
            return true;
        }
        const BodyRecord2D* body = m_impl->bodies.find(col->body);
        if (!body || !body->active || !filter.accepts(body->id, body->type, col->filter, col->isTrigger)) {
            return true;
        }
        const detail::ClosestPoint2Local cp =
            detail::closestPointShape2D(*col->shape, body->xf * col->localTransform, point);
        if (cp.distance <= maxDistance && (!best || cp.distance < best->distance)) {
            best = ClosestPointHit2D{body->id, col->id, cp.point, cp.distance};
        }
        return true;
    });
    return best;
}

void PhysicsWorld2D::batchRaycastClosest(std::span<const Ray2D> rays, std::span<std::optional<RaycastHit2D>> outHits,
                                         const QueryFilter2D& filter) const {
    const usize count = std::min(rays.size(), outHits.size());
    if (m_impl->canRunParallel(count, 128)) {
        axiontela::parallelFor(m_impl->jobSystem.get(), count, 64, [&](usize b, usize e) {
            for (usize i = b; i < e; ++i) {
                outHits[i] = raycastClosest(rays[i].origin, rays[i].direction, rays[i].maxDistance, filter);
            }
        });
    } else {
        for (usize i = 0; i < count; ++i) {
            outHits[i] = raycastClosest(rays[i].origin, rays[i].direction, rays[i].maxDistance, filter);
        }
    }
}

void PhysicsWorld2D::batchClosestPoint(std::span<const Vec2> points, f32 maxDistance,
                                       std::span<std::optional<ClosestPointHit2D>> outHits,
                                       const QueryFilter2D& filter) const {
    const usize count = std::min(points.size(), outHits.size());
    if (m_impl->canRunParallel(count, 128)) {
        axiontela::parallelFor(m_impl->jobSystem.get(), count, 64, [&](usize b, usize e) {
            for (usize i = b; i < e; ++i) {
                outHits[i] = closestPoint(points[i], maxDistance, filter);
            }
        });
    } else {
        for (usize i = 0; i < count; ++i) {
            outHits[i] = closestPoint(points[i], maxDistance, filter);
        }
    }
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
