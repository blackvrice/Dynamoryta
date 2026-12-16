// v0.3.0 병렬 물리 · Island 격리 · Deferred Command · Batch Query · Worker 수별(0/1/2/4/8/16) 결정론 검증 테스트.

#include <doctest/doctest.h>

#include <vector>

#include <dynamoryta/physics.hpp>

using namespace dynamoryta;

namespace {

struct Snapshot2D {
    Transform2 xf{};
    Vec2 linVel{};
    f32 angVel = 0.f;
    friend bool operator==(const Snapshot2D&, const Snapshot2D&) noexcept = default;
};

struct Snapshot3D {
    Transform3 xf{};
    Vec3 linVel{};
    Vec3 angVel{};
    friend bool operator==(const Snapshot3D&, const Snapshot3D&) noexcept = default;
};

std::vector<Snapshot2D> run2DWithWorkers(ExecutionMode mode, u32 workers) {
    PhysicsSettings s{};
    s.executionMode = mode;
    s.workerCount = workers;
    s.allowSleeping = false;
    PhysicsWorld2D world(s);

    BodyDesc2D floor{};
    floor.type = BodyType::Static;
    floor.position = {0.f, -0.5f};
    floor.shape = BoxShape2({200.f, 0.5f});
    (void)world.createBody(floor);

    auto box = BoxShape2({0.4f, 0.4f});
    auto circle = CircleShape(0.4f);
    std::vector<BodyId2D> ids;
    // 30개의 독립 3층 스택 (총 90 Dynamic Body, Static 바닥 공유)
    for (int col = 0; col < 30; ++col) {
        for (int row = 0; row < 3; ++row) {
            BodyDesc2D d{};
            d.position = {static_cast<f32>(col) * 2.5f, 0.5f + static_cast<f32>(row) * 0.9f};
            d.linearVelocity = {(col % 2 == 0) ? 0.3f : -0.3f, 0.f};
            d.shape = (row == 2) ? circle : box;
            ids.push_back(*world.createBody(d));
        }
    }

    for (int step = 0; step < 60; ++step) {
        REQUIRE(world.stepFixed(1.f / 60.f));
    }

    // Static 바닥을 공유하더라도 30개 독립 섬으로 분리되어야 함
    CHECK(world.statistics().islandCount == 30);

    std::vector<Snapshot2D> snap;
    snap.reserve(ids.size());
    for (auto id : ids) {
        snap.push_back({*world.transform(id), *world.linearVelocity(id), *world.angularVelocity(id)});
    }
    return snap;
}

std::vector<Snapshot3D> run3DWithWorkers(ExecutionMode mode, u32 workers) {
    PhysicsSettings s{};
    s.executionMode = mode;
    s.workerCount = workers;
    s.allowSleeping = false;
    PhysicsWorld3D world(s);

    BodyDesc3D floor{};
    floor.type = BodyType::Static;
    floor.position = {0.f, 0.f, 0.f};
    floor.shape = PlaneShape({0.f, 1.f, 0.f}, 0.f);
    (void)world.createBody(floor);

    auto box = BoxShape({0.4f, 0.4f, 0.4f});
    auto sphere = SphereShape(0.4f);
    std::vector<BodyId> ids;
    // 25개의 독립 3층 스택 (총 75 Dynamic Body, Static 평면 공유)
    for (int col = 0; col < 25; ++col) {
        for (int row = 0; row < 3; ++row) {
            BodyDesc3D d{};
            d.position = {static_cast<f32>(col % 5) * 3.f, 0.5f + static_cast<f32>(row) * 0.9f,
                          static_cast<f32>(col / 5) * 3.f};
            d.linearVelocity = {(col % 2 == 0) ? 0.25f : -0.25f, 0.f, 0.1f};
            d.shape = (row == 2) ? sphere : box;
            ids.push_back(*world.createBody(d));
        }
    }

    for (int step = 0; step < 50; ++step) {
        REQUIRE(world.stepFixed(1.f / 60.f));
    }

    CHECK(world.statistics().islandCount == 25);

    std::vector<Snapshot3D> snap;
    snap.reserve(ids.size());
    for (auto id : ids) {
        snap.push_back({*world.transform(id), *world.linearVelocity(id), *world.angularVelocity(id)});
    }
    return snap;
}

} // namespace

TEST_CASE("determinism2d: bit-identical across 0, 1, 2, 4, 8, 16 workers") {
    const auto baseline = run2DWithWorkers(ExecutionMode::Sequential, 0);
    for (const u32 w : {1u, 2u, 4u, 8u, 16u}) {
        const auto cur = run2DWithWorkers(ExecutionMode::Deterministic, w);
        REQUIRE(cur.size() == baseline.size());
        for (usize i = 0; i < baseline.size(); ++i) {
            CHECK(cur[i] == baseline[i]);
        }
    }
}

TEST_CASE("determinism3d: bit-identical across 0, 1, 2, 4, 8, 16 workers") {
    const auto baseline = run3DWithWorkers(ExecutionMode::Sequential, 0);
    for (const u32 w : {1u, 2u, 4u, 8u, 16u}) {
        const auto cur = run3DWithWorkers(ExecutionMode::Deterministic, w);
        REQUIRE(cur.size() == baseline.size());
        for (usize i = 0; i < baseline.size(); ++i) {
            CHECK(cur[i] == baseline[i]);
        }
    }
}

TEST_CASE("deferred commands: deterministic sequenceKey ordering in 2D and 3D") {
    PhysicsWorld2D w2d;
    BodyDesc2D bd{};
    bd.position = {0.f, 0.f};
    bd.shape = CircleShape(0.5f);
    auto id = *w2d.createBody(bd);

    PhysicsCommandBuffer2D cmd;
    // 역순으로 기록하되 sequenceKey 로 논리 순서 지정: 1=속도 (10,0) 설정 → 2=임펄스 (0,5)
    cmd.applyLinearImpulse(id, {0.f, 5.f * (*w2d.mass(id))}, 2);
    cmd.setLinearVelocity(id, {10.f, 0.f}, 1);
    cmd.sortBySequenceKey();
    REQUIRE(w2d.applyCommands(cmd));
    const Vec2 v = *w2d.linearVelocity(id);
    CHECK(v.x == doctest::Approx(10.f));
    CHECK(v.y == doctest::Approx(5.f).epsilon(1e-4));

    PhysicsWorld3D w3d;
    BodyDesc3D bd3{};
    bd3.position = {0.f, 0.f, 0.f};
    bd3.shape = SphereShape(0.5f);
    auto id3 = *w3d.createBody(bd3);

    PhysicsCommandBuffer3D cmd3;
    cmd3.applyLinearImpulse(id3, {0.f, 0.f, 3.f * (*w3d.mass(id3))}, 20);
    cmd3.setLinearVelocity(id3, {7.f, 0.f, 0.f}, 10);
    cmd3.sortBySequenceKey();
    REQUIRE(w3d.applyCommands(cmd3));
    const Vec3 v3 = *w3d.linearVelocity(id3);
    CHECK(v3.x == doctest::Approx(7.f));
    CHECK(v3.z == doctest::Approx(3.f).epsilon(1e-4));
}

TEST_CASE("parallel query: batchRaycastClosest matches sequential across workers") {
    PhysicsSettings sSeq{};
    sSeq.executionMode = ExecutionMode::Sequential;
    PhysicsWorld3D wSeq(sSeq);

    PhysicsSettings sPar{};
    sPar.executionMode = ExecutionMode::Parallel;
    sPar.workerCount = 4;
    PhysicsWorld3D wPar(sPar);

    auto sphere = SphereShape(0.5f);
    for (int i = 0; i < 100; ++i) {
        BodyDesc3D d{};
        d.type = BodyType::Static;
        d.position = {static_cast<f32>(i % 10) * 2.f, static_cast<f32>(i / 10) * 2.f, 5.f};
        d.shape = sphere;
        (void)wSeq.createBody(d);
        (void)wPar.createBody(d);
    }

    std::vector<Ray3D> rays(300);
    for (usize i = 0; i < rays.size(); ++i) {
        rays[i].origin = {static_cast<f32>(i % 20), static_cast<f32>((i / 20) % 20), 0.f};
        rays[i].direction = {0.f, 0.f, 1.f};
        rays[i].maxDistance = 20.f;
    }

    std::vector<std::optional<RaycastHit3D>> hitsSeq(rays.size());
    std::vector<std::optional<RaycastHit3D>> hitsPar(rays.size());
    wSeq.batchRaycastClosest(rays, hitsSeq);
    wPar.batchRaycastClosest(rays, hitsPar);

    u32 matchedHits = 0;
    for (usize i = 0; i < rays.size(); ++i) {
        CHECK(hitsSeq[i].has_value() == hitsPar[i].has_value());
        if (hitsSeq[i] && hitsPar[i]) {
            CHECK(hitsSeq[i]->distance == doctest::Approx(hitsPar[i]->distance));
            CHECK(hitsSeq[i]->body == hitsPar[i]->body);
            ++matchedHits;
        }
    }
    CHECK(matchedHits > 0);
}
