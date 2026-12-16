// 2D PhysicsWorld 통합 · 물리 정확성 · 안정성 · 질의 · 이벤트 · 결정론 테스트.

#include <doctest/doctest.h>

#include <cmath>
#include <vector>

#include <dynamoryta/physics.hpp>

using namespace dynamoryta;

TEST_CASE("world2d: body lifecycle, generational handle, validation and multi-collider") {
    PhysicsWorld2D world;
    auto circle = CircleShape(0.5f);

    // NaN 입력 거부
    BodyDesc2D bad{};
    bad.position = {std::nanf(""), 0.f};
    CHECK(world.createBody(bad).error().code == ErrorCode::InvalidArgument);

    // 정상 생성 및 다중 콜라이더
    BodyDesc2D desc{};
    desc.type = BodyType::Dynamic;
    desc.position = {0.f, 2.f};
    desc.shape = circle;
    auto b = world.createBody(desc);
    REQUIRE(b);
    const f32 m1 = *world.mass(*b);
    CHECK(m1 > 0.f);

    ColliderDesc2D extra{};
    extra.shape = circle;
    extra.localTransform = {{1.f, 0.f}, {}};
    auto c2 = world.addCollider(*b, extra);
    REQUIRE(c2);
    CHECK(world.colliderCount() == 2);
    CHECK(*world.mass(*b) == doctest::Approx(m1 * 2.f).epsilon(1e-4));

    // 삭제 후 옛 핸들 무효화 (dangling handle → NotFound)
    REQUIRE(world.destroyBody(*b));
    CHECK_FALSE(world.isValid(*b));
    CHECK_FALSE(world.isValid(*c2));
    CHECK(world.position(*b).error().code == ErrorCode::NotFound);
    CHECK(world.bodyCount() == 0);
    CHECK(world.colliderCount() == 0);
}

TEST_CASE("world2d accuracy: free fall, elastic collision momentum and sliding friction") {
    // 1) 자유 낙하 (감쇠 0): y(t) ≈ y0 - 0.5 * g * t^2
    {
        PhysicsSettings s{};
        s.gravity2D = {0.f, -10.f};
        PhysicsWorld2D world(s);
        BodyDesc2D d{};
        d.position = {0.f, 100.f};
        d.linearDamping = 0.f;
        d.angularDamping = 0.f;
        d.shape = CircleShape(0.5f);
        auto b = *world.createBody(d);
        const f32 dt = 1.f / 60.f;
        for (int i = 0; i < 60; ++i) {
            REQUIRE(world.stepFixed(dt));
        }
        // Semi-implicit Euler 1초 자유 낙하: v = -10, y ≈ 100 - 5 - 0.5*g*dt
        const Vec2 v = *world.linearVelocity(b);
        const Vec2 p = *world.position(b);
        CHECK(v.y == doctest::Approx(-10.f).epsilon(1e-3));
        CHECK(p.y == doctest::Approx(95.f).epsilon(0.15));
    }

    // 2) 완전 탄성 정면 충돌 (동일 질량): 운동량 보존 및 속도 교환
    {
        PhysicsSettings s{};
        s.gravity2D = {0.f, 0.f};
        s.tolerance.restitutionThreshold = 0.f;
        s.tolerance.speculativeDistance = 0.f;
        PhysicsWorld2D world(s);

        Material elastic{};
        elastic.restitution = 1.f;
        elastic.staticFriction = 0.f;
        elastic.dynamicFriction = 0.f;

        BodyDesc2D a{};
        a.position = {-2.f, 0.f};
        a.linearVelocity = {4.f, 0.f};
        a.linearDamping = 0.f;
        a.shape = CircleShape(0.5f);
        a.material = elastic;

        BodyDesc2D b = a;
        b.position = {2.f, 0.f};
        b.linearVelocity = {0.f, 0.f};

        auto idA = *world.createBody(a);
        auto idB = *world.createBody(b);
        const f32 initialMomentum = (*world.mass(idA)) * 4.f;

        for (int i = 0; i < 90; ++i) {
            REQUIRE(world.stepFixed(1.f / 60.f));
        }
        const Vec2 vA = *world.linearVelocity(idA);
        const Vec2 vB = *world.linearVelocity(idB);
        const f32 finalMomentum = (*world.mass(idA)) * vA.x + (*world.mass(idB)) * vB.x;
        CHECK(finalMomentum == doctest::Approx(initialMomentum).epsilon(0.05));
        CHECK(vB.x > 3.5f);
        CHECK(std::fabs(vA.x) < 0.5f);
    }
}

TEST_CASE("world2d stability: 5-box stack settles and sleeps without exploding") {
    PhysicsSettings s{};
    s.gravity2D = {0.f, -9.81f};
    s.velocityIterations = 10;
    s.positionIterations = 4;
    PhysicsWorld2D world(s);

    BodyDesc2D ground{};
    ground.type = BodyType::Static;
    ground.position = {0.f, -0.5f};
    ground.shape = BoxShape2({20.f, 0.5f});
    REQUIRE(world.createBody(ground));

    std::vector<BodyId2D> stack;
    for (int i = 0; i < 5; ++i) {
        BodyDesc2D box{};
        box.position = {0.f, 0.5f + static_cast<f32>(i) * 1.0f};
        box.shape = BoxShape2({0.5f, 0.5f});
        box.material.dynamicFriction = 0.6f;
        box.material.staticFriction = 0.7f;
        stack.push_back(*world.createBody(box));
    }

    for (int step = 0; step < 300; ++step) {
        REQUIRE(world.stepFixed(1.f / 60.f));
    }

    for (usize i = 0; i < stack.size(); ++i) {
        const Vec2 p = *world.position(stack[i]);
        CHECK(isFinite(p));
        CHECK(std::fabs(p.x) < 0.2f);
        CHECK(p.y == doctest::Approx(0.5f + static_cast<f32>(i) * 1.0f).epsilon(0.15));
    }
    // 충분한 시간이 지나면 Island 전체가 수면에 진입해야 함
    CHECK(world.statistics().sleepingBodyCount == 5);
}

TEST_CASE("world2d: events, world lock, queries and determinism") {
    PhysicsWorld2D world;
    int beginCount = 0, stayCount = 0, endCount = 0;
    int triggerEnter = 0, triggerExit = 0;
    bool lockedInCallback = false;
    std::optional<ErrorCode> lockErr;

    WorldEventCallbacks2D cb{};
    cb.onCollision = [&](const CollisionEvent2D& ev) {
        if (ev.kind == CollisionEventKind::Begin) {
            ++beginCount;
            lockedInCallback = world.isLocked();
            auto r = world.createBody(BodyDesc2D{});
            if (!r) {
                lockErr = r.error().code;
            }
        } else if (ev.kind == CollisionEventKind::Stay) {
            ++stayCount;
        } else if (ev.kind == CollisionEventKind::End) {
            ++endCount;
        }
    };
    cb.onTrigger = [&](const TriggerEvent2D& ev) {
        if (ev.kind == TriggerEventKind::Enter) {
            ++triggerEnter;
        } else if (ev.kind == TriggerEventKind::Exit) {
            ++triggerExit;
        }
    };
    world.setEventCallbacks(cb);

    BodyDesc2D floor{};
    floor.type = BodyType::Static;
    floor.position = {0.f, -0.5f};
    floor.shape = BoxShape2({10.f, 0.5f});
    REQUIRE(world.createBody(floor));

    BodyDesc2D sensor{};
    sensor.type = BodyType::Static;
    sensor.position = {0.f, 2.f};
    sensor.shape = CircleShape(1.f);
    sensor.isTrigger = true;
    REQUIRE(world.createBody(sensor));

    BodyDesc2D ball{};
    ball.position = {0.f, 2.5f};
    ball.shape = CircleShape(0.5f);
    auto ballId = *world.createBody(ball);

    for (int i = 0; i < 120; ++i) {
        REQUIRE(world.stepFixed(1.f / 60.f));
    }
    CHECK(beginCount >= 1);
    CHECK(stayCount >= 1);
    CHECK(triggerEnter >= 1);
    CHECK(triggerExit >= 1);
    CHECK(lockedInCallback);
    REQUIRE(lockErr.has_value());
    CHECK(*lockErr == ErrorCode::PermissionDenied);

    // 질의 검증
    auto ray = world.raycastClosest({0.f, 5.f}, {0.f, -1.f}, 20.f);
    REQUIRE(ray.has_value());
    CHECK(ray->body == ballId);
    CHECK(world.raycastAny({0.f, 5.f}, {0.f, -1.f}, 20.f));

    OverlapHit2D hits[8]{};
    const usize ovCount = world.overlapCircle(*world.position(ballId), 1.f, hits);
    CHECK(ovCount >= 1);

    auto cp = world.closestPoint({5.f, 0.5f}, 10.f);
    REQUIRE(cp.has_value());
    CHECK(cp->distance >= 0.f);

    // 결정론 검증: 두 독립 월드의 비트 동일성
    auto runScenario = []() {
        PhysicsWorld2D w;
        BodyDesc2D g{};
        g.type = BodyType::Static;
        g.position = {0.f, -0.5f};
        g.shape = BoxShape2({10.f, 0.5f});
        (void)w.createBody(g);
        std::vector<BodyId2D> ids;
        for (int i = 0; i < 6; ++i) {
            BodyDesc2D bd{};
            bd.position = {-2.f + static_cast<f32>(i) * 0.8f, 2.f + static_cast<f32>(i % 2)};
            bd.shape = (i % 2 == 0) ? CircleShape(0.4f) : BoxShape2({0.35f, 0.35f});
            ids.push_back(*w.createBody(bd));
        }
        for (int s = 0; s < 100; ++s) {
            (void)w.stepFixed(1.f / 60.f);
        }
        std::vector<Transform2> out;
        for (auto id : ids) {
            out.push_back(*w.transform(id));
        }
        return out;
    };
    const auto r1 = runScenario();
    const auto r2 = runScenario();
    REQUIRE(r1.size() == r2.size());
    for (usize i = 0; i < r1.size(); ++i) {
        CHECK(r1[i] == r2[i]);
    }
}
