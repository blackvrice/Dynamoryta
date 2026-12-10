// 좁은 단계 (내부 API) 시험: GJK · EPA · 쓸기 · 접촉 다양체.

#include <doctest/doctest.h>

#include "collision/Contact3D.hpp"

using namespace dynamoryta;
using namespace dynamoryta::detail;

namespace {

Transform3 at(Vec3 p, Quat q = {}) {
    return {p, q};
}

} // namespace

TEST_CASE("gjk: distance between spheres and boxes") {
    auto s = SphereShape(1.f);
    auto b = BoxShape({1.f, 1.f, 1.f});
    const ConvexDistance d1 = convexDistance(makeConvex(*s, at({0, 0, 0})), makeConvex(*s, at({5, 0, 0})));
    REQUIRE(d1.valid);
    CHECK(d1.separation == doctest::Approx(3.f));
    CHECK(d1.normal.x == doctest::Approx(1.f));

    const ConvexDistance d2 = convexDistance(makeConvex(*b, at({0, 0, 0})), makeConvex(*b, at({3, 0.5f, 0})));
    REQUIRE(d2.valid);
    CHECK(d2.separation == doctest::Approx(1.f).epsilon(1e-4));

    // 구석 쪽 대각선 거리
    const ConvexDistance d3 = convexDistance(makeConvex(*b, at({0, 0, 0})), makeConvex(*s, at({3, 3, 3})));
    CHECK(d3.separation == doctest::Approx(std::sqrt(12.f) - 1.f).epsilon(1e-3));
}

TEST_CASE("epa: penetration depth of overlapping boxes") {
    auto b = BoxShape({1.f, 1.f, 1.f});
    const ConvexDistance d = convexDistance(makeConvex(*b, at({0, 0, 0})), makeConvex(*b, at({1.7f, 0.1f, 0.f})));
    REQUIRE(d.valid);
    CHECK(d.separation == doctest::Approx(-0.3f).epsilon(1e-3));
    CHECK(d.normal.x == doctest::Approx(1.f).epsilon(1e-3));
}

TEST_CASE("contact: resting box on box gives a four-point face manifold") {
    auto ground = BoxShape({5.f, 0.5f, 5.f});
    auto box = BoxShape({0.5f, 0.5f, 0.5f});
    Manifold3 m;
    const Convex3 a = makeConvex(*ground, at({0, 0, 0}));
    const Convex3 b = makeConvex(*box, at({0.3f, 0.99f, -0.2f}, Quat::fromAxisAngle({0, 1, 0}, 0.4f)));
    REQUIRE(collideConvex(a, b, 0.02f, m));
    CHECK(m.count == 4);
    CHECK(m.normal.y == doctest::Approx(1.f));
    for (int i = 0; i < m.count; ++i) {
        CHECK(m.points[i].separation == doctest::Approx(-0.01f).epsilon(1e-3));
        CHECK(m.points[i].pointA.y == doctest::Approx(0.5f).epsilon(1e-4));
    }
    // 뒤집어도 같은 접촉 (법선 반대)
    Manifold3 r;
    REQUIRE(collideConvex(b, a, 0.02f, r));
    CHECK(r.count == 4);
    CHECK(r.normal.y == doctest::Approx(-1.f));
}

TEST_CASE("contact: separated beyond the speculative distance gives no contact") {
    auto box = BoxShape({0.5f, 0.5f, 0.5f});
    Manifold3 m;
    CHECK_FALSE(collideConvex(makeConvex(*box, at({0, 0, 0})), makeConvex(*box, at({0, 1.1f, 0})), 0.05f, m));
    CHECK(collideConvex(makeConvex(*box, at({0, 0, 0})), makeConvex(*box, at({0, 1.03f, 0})), 0.05f, m));
    CHECK(m.points[0].separation == doctest::Approx(0.03f).epsilon(1e-3));
}

TEST_CASE("contact: edge-edge boxes use an edge axis") {
    auto box = BoxShape({0.5f, 0.5f, 0.5f});
    const Quat qa = Quat::fromAxisAngle({0, 0, 1}, kPi / 4.f);
    const Quat qb = Quat::fromAxisAngle({1, 0, 0}, kPi / 4.f);
    const f32 reach = 0.5f * std::sqrt(2.f);
    Manifold3 m;
    REQUIRE(collideConvex(makeConvex(*box, at({0, 0, 0}, qa)), makeConvex(*box, at({0, 2.f * reach - 0.05f, 0}, qb)),
                          0.02f, m));
    CHECK(m.count == 1);
    CHECK(m.normal.y == doctest::Approx(1.f).epsilon(1e-3));
    CHECK(m.points[0].separation == doctest::Approx(-0.05f).epsilon(1e-3));
}

TEST_CASE("contact: analytic sphere, capsule and box pairs") {
    auto s = SphereShape(0.5f);
    auto cap = CapsuleShape(1.f, 0.25f);
    auto box = BoxShape({1.f, 1.f, 1.f});
    Manifold3 m;
    REQUIRE(collideConvex(makeConvex(*s, at({0, 0, 0})), makeConvex(*s, at({0.9f, 0, 0})), 0.f, m));
    CHECK(m.points[0].separation == doctest::Approx(-0.1f));

    REQUIRE(collideConvex(makeConvex(*s, at({0, 1.4f, 0})), makeConvex(*box, at({0, 0, 0})), 0.f, m));
    CHECK(m.normal.y == doctest::Approx(-1.f));
    CHECK(m.points[0].separation == doctest::Approx(-0.1f));

    // 누운 캡슐 두 개가 나란하면 두 점
    const Quat lying = Quat::fromAxisAngle({0, 0, 1}, kPi / 2.f);
    REQUIRE(collideConvex(makeConvex(*cap, at({0, 0, 0}, lying)), makeConvex(*cap, at({0.5f, 0.45f, 0}, lying)), 0.f, m));
    CHECK(m.count == 2);
    CHECK(m.points[0].separation == doctest::Approx(-0.05f).epsilon(1e-3));

    // 상자 위에 누운 캡슐도 두 점
    REQUIRE(collideConvex(makeConvex(*cap, at({0, 1.2f, 0}, lying)), makeConvex(*box, at({0, 0, 0})), 0.f, m));
    CHECK(m.count == 2);
    CHECK(m.normal.y == doctest::Approx(-1.f));
    CHECK(m.points[0].separation == doctest::Approx(-0.05f).epsilon(1e-3));
}

TEST_CASE("contact: plane against box and cylinder") {
    auto box = BoxShape({0.5f, 0.5f, 0.5f});
    auto cyl = CylinderShape(0.5f, 0.5f);
    Manifold3 m;
    REQUIRE(collidePlane({0, 1, 0}, 0.f, makeConvex(*box, at({0, 0.49f, 0})), 0.f, m));
    CHECK(m.count == 4);
    CHECK(m.points[0].separation == doctest::Approx(-0.01f).epsilon(1e-3));
    REQUIRE(collidePlane({0, 1, 0}, 0.f, makeConvex(*cyl, at({0, 0.48f, 0})), 0.f, m));
    CHECK(m.count == 4);
    CHECK(m.points[0].separation == doctest::Approx(-0.02f).epsilon(1e-3));
}

TEST_CASE("cast: sphere swept into a box stops at the surface") {
    auto s = SphereShape(0.5f);
    auto box = BoxShape({1.f, 1.f, 1.f});
    const CastResult r = castConvex(makeConvex(*s, at({-5, 0, 0})), {10, 0, 0}, makeConvex(*box, at({0, 0, 0})));
    REQUIRE(r.hit);
    CHECK_FALSE(r.initialOverlap);
    CHECK(r.t * 10.f - 5.f == doctest::Approx(-1.5f).epsilon(2e-3));
    CHECK(r.normal.x == doctest::Approx(1.f).epsilon(1e-3));
    const CastResult miss = castConvex(makeConvex(*s, at({-5, 3, 0})), {10, 0, 0}, makeConvex(*box, at({0, 0, 0})));
    CHECK_FALSE(miss.hit);
}
