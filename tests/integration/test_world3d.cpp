// 3D PhysicsWorld 통합 · 물리 정확성 · 안정성 · 질의 · 이벤트 · 결정론 테스트.

#include <doctest/doctest.h>

#include <cmath>
#include <vector>

#include <dynamoryta/physics.hpp>

using namespace dynamoryta;

TEST_CASE("world3d: body lifecycle, validation, axis lock and world inverse inertia") {
    PhysicsWorld3D world;
    auto box = BoxShape({0.5f, 1.f, 2.f});

    // 퇴화 쿼터니언 거부
    BodyDesc3D bad{};
    bad.rotation = {0.f, 0.f, 0.f, 0.f};
    CHECK(world.createBody(bad).error().code == ErrorCode::InvalidArgument);

    // Dynamic 에 Plane 거부 (지원하지 않는 조합을 성공 처리하지 않음)
    BodyDesc3D badPlane{};
    badPlane.type = BodyType::Dynamic;
    badPlane.shape = PlaneShape({0.f, 1.f, 0.f}, 0.f);
    CHECK(world.createBody(badPlane).error().code == ErrorCode::Unsupported);

    // 회전 시 월드 역관성 텐서 변환 확인
    BodyDesc3D desc{};
    desc.type = BodyType::Dynamic;
    desc.position = {0.f, 5.f, 0.f};
    desc.rotation = Quat::fromAxisAngle({0.f, 0.f, 1.f}, kPi * 0.5f);
    desc.shape = box;
    auto id = *world.createBody(desc);
    const Mat3 wi = *world.worldInverseInertia(id);
    CHECK(wi.c0.x > 0.f);
    CHECK(wi.c1.y > 0.f);
    CHECK(wi.c2.z > 0.f);

    // 삭제 후 핸들 무효화
    REQUIRE(world.destroyBody(id));
    CHECK_FALSE(world.isValid(id));
    CHECK(world.position(id).error().code == ErrorCode::NotFound);
}

TEST_CASE("world3d accuracy: free fall, elastic sphere collision and 3D box stacking") {
    // 1) 3D 자유 낙하
    {
        PhysicsSettings s{};
        s.gravity3D = {0.f, -9.81f, 0.f};
        PhysicsWorld3D world(s);
        BodyDesc3D d{};
        d.position = {0.f, 50.f, 0.f};
        d.linearDamping = 0.f;
        d.shape = SphereShape(0.5f);
        auto b = *world.createBody(d);
        for (int i = 0; i < 60; ++i) {
            REQUIRE(world.stepFixed(1.f / 60.f));
        }
        CHECK(world.linearVelocity(b)->y == doctest::Approx(-9.81f).epsilon(1e-3));
        CHECK(world.position(b)->y == doctest::Approx(50.f - 0.5f * 9.81f).epsilon(0.15));
    }

    // 2) 3D 구-구 탄성 충돌 (운동량 보존)
    {
        PhysicsSettings s{};
        s.gravity3D = {0.f, 0.f, 0.f};
        s.tolerance.restitutionThreshold = 0.f;
        s.tolerance.speculativeDistance = 0.f;
        PhysicsWorld3D world(s);
        Material elastic{};
        elastic.restitution = 1.f;
        elastic.staticFriction = 0.f;
        elastic.dynamicFriction = 0.f;

        BodyDesc3D a{};
        a.position = {-2.f, 0.f, 0.f};
        a.linearVelocity = {5.f, 0.f, 0.f};
        a.linearDamping = 0.f;
        a.shape = SphereShape(0.5f);
        a.material = elastic;
        BodyDesc3D b = a;
        b.position = {2.f, 0.f, 0.f};
        b.linearVelocity = {0.f, 0.f, 0.f};

        auto idA = *world.createBody(a);
        auto idB = *world.createBody(b);
        const f32 p0 = (*world.mass(idA)) * 5.f;

        for (int i = 0; i < 80; ++i) {
            REQUIRE(world.stepFixed(1.f / 60.f));
        }
        const f32 p1 = (*world.mass(idA)) * world.linearVelocity(idA)->x + (*world.mass(idB)) * world.linearVelocity(idB)->x;
        CHECK(p1 == doctest::Approx(p0).epsilon(0.05));
        CHECK(world.linearVelocity(idB)->x > 4.5f);
    }

    // 3) 3D 5층 상자 쌓기 안정성 + 수면
    {
        PhysicsSettings s{};
        s.gravity3D = {0.f, -9.81f, 0.f};
        s.velocityIterations = 10;
        s.positionIterations = 4;
        PhysicsWorld3D world(s);

        BodyDesc3D ground{};
        ground.type = BodyType::Static;
        ground.position = {0.f, 0.f, 0.f};
        ground.shape = PlaneShape({0.f, 1.f, 0.f}, 0.f);
        REQUIRE(world.createBody(ground));

        std::vector<BodyId> stack;
        for (int i = 0; i < 5; ++i) {
            BodyDesc3D box{};
            box.position = {0.f, 0.5f + static_cast<f32>(i) * 1.0f, 0.f};
            box.shape = BoxShape({0.5f, 0.5f, 0.5f});
            box.material.dynamicFriction = 0.6f;
            box.material.staticFriction = 0.7f;
            stack.push_back(*world.createBody(box));
        }

        for (int step = 0; step < 300; ++step) {
            REQUIRE(world.stepFixed(1.f / 60.f));
        }

        for (usize i = 0; i < stack.size(); ++i) {
            const Vec3 p = *world.position(stack[i]);
            CHECK(isFinite(p));
            CHECK(std::fabs(p.x) < 0.25f);
            CHECK(std::fabs(p.z) < 0.25f);
            CHECK(p.y == doctest::Approx(0.5f + static_cast<f32>(i) * 1.0f).epsilon(0.15));
        }
        CHECK(world.statistics().sleepingBodyCount >= 3);
    }
}

TEST_CASE("world3d: queries, events and determinism") {
    PhysicsWorld3D world;
    int beginCnt = 0;
    WorldEventCallbacks3D cb{};
    cb.onCollision = [&](const CollisionEvent3D& ev) {
        if (ev.kind == CollisionEventKind::Begin) {
            ++beginCnt;
        }
    };
    world.setEventCallbacks(cb);

    BodyDesc3D floor{};
    floor.type = BodyType::Static;
    floor.position = {0.f, -0.5f, 0.f};
    floor.shape = BoxShape({10.f, 0.5f, 10.f});
    REQUIRE(world.createBody(floor));

    BodyDesc3D sphere{};
    sphere.position = {0.f, 2.f, 0.f};
    sphere.shape = SphereShape(0.5f);
    auto sid = *world.createBody(sphere);

    for (int i = 0; i < 120; ++i) {
        REQUIRE(world.stepFixed(1.f / 60.f));
    }
    CHECK(beginCnt >= 1);

    auto hit = world.raycastClosest({0.f, 10.f, 0.f}, {0.f, -1.f, 0.f}, 20.f);
    REQUIRE(hit.has_value());
    CHECK(hit->body == sid);

    auto sc = world.shapeCast(SphereShape3D(0.25f), {{0.f, 5.f, 0.f}, {}}, {0.f, -10.f, 0.f});
    REQUIRE(sc.has_value());
    CHECK(sc->body == sid);

    auto cp = world.closestPoint({5.f, 0.5f, 0.f}, 10.f);
    REQUIRE(cp.has_value());

    // 결정론 검증
    auto run3D = []() {
        PhysicsWorld3D w;
        BodyDesc3D f{};
        f.type = BodyType::Static;
        f.position = {0.f, -0.5f, 0.f};
        f.shape = BoxShape({10.f, 0.5f, 10.f});
        (void)w.createBody(f);
        std::vector<BodyId> ids;
        for (int i = 0; i < 6; ++i) {
            BodyDesc3D d{};
            d.position = {-2.f + static_cast<f32>(i) * 0.9f, 2.f + static_cast<f32>(i % 2), 0.1f * static_cast<f32>(i)};
            d.shape = (i % 2 == 0) ? SphereShape(0.4f) : BoxShape({0.35f, 0.35f, 0.35f});
            ids.push_back(*w.createBody(d));
        }
        for (int s = 0; s < 100; ++s) {
            (void)w.stepFixed(1.f / 60.f);
        }
        std::vector<Transform3> out;
        for (auto id : ids) {
            out.push_back(*w.transform(id));
        }
        return out;
    };
    const auto a = run3D();
    const auto b = run3D();
    REQUIRE(a.size() == b.size());
    for (usize i = 0; i < a.size(); ++i) {
        CHECK(a[i] == b[i]);
    }
}
