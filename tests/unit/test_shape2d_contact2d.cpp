// 2D 도형 및 2D 협역 충돌 검출 단위 테스트.

#include <doctest/doctest.h>

#include <cmath>
#include <vector>

#include <dynamoryta/collision/Shape2D.hpp>
#include "collision/Contact2D.hpp"

using namespace dynamoryta;
using namespace dynamoryta::detail;

TEST_CASE("shape2d: factories validate arguments and compute analytic mass") {
    CHECK(CircleShape(0.f) == nullptr);
    CHECK(CircleShape(std::nanf("")) == nullptr);
    CHECK(BoxShape2({1.f, -1.f}) == nullptr);
    CHECK(CapsuleShape2(-1.f, 0.5f) == nullptr);
    CHECK(SegmentShape2({0.f, 0.f}, {0.f, 0.f}) == nullptr);

    auto c = CircleShape(2.f);
    REQUIRE(c != nullptr);
    const auto mc = c->massProperties(10.f);
    CHECK(mc.mass == doctest::Approx(10.f * kPi * 4.f));
    CHECK(mc.inertia == doctest::Approx(0.5f * mc.mass * 4.f));

    auto b = BoxShape2({1.f, 2.f});
    REQUIRE(b != nullptr);
    const auto mb = b->massProperties(5.f);
    CHECK(mb.mass == doctest::Approx(5.f * 2.f * 4.f));
    CHECK(mb.inertia == doctest::Approx(mb.mass * (4.f + 16.f) / 12.f));

    const std::vector<Vec2> quad{{-1.f, -2.f}, {1.f, -2.f}, {1.f, 2.f}, {-1.f, 2.f}, {0.f, 0.f}};
    auto poly = ConvexPolygonShape(quad);
    REQUIRE(poly);
    const auto mp = (*poly)->massProperties(5.f);
    CHECK(mp.mass == doctest::Approx(mb.mass).epsilon(1e-4));
    CHECK(mp.inertia == doctest::Approx(mb.inertia).epsilon(1e-3));

    const std::vector<Vec2> collinear{{0.f, 0.f}, {1.f, 0.f}, {2.f, 0.f}};
    CHECK_FALSE(ConvexPolygonShape(collinear));
}

TEST_CASE("contact2d: circle, box, capsule, polygon and segment narrow phase") {
    auto c = CircleShape(0.5f);
    auto b = BoxShape2({1.f, 0.5f});
    auto cap = CapsuleShape2(0.5f, 0.25f);
    auto seg = SegmentShape2({-5.f, 0.f}, {5.f, 0.f});

    Manifold2 m{};
    // Circle - Circle
    REQUIRE(collideShapes2D(*c, {{0.f, 0.f}, {}}, *c, {{0.8f, 0.f}, {}}, 0.f, m));
    CHECK(m.count == 1);
    CHECK(m.normal.x == doctest::Approx(1.f));
    CHECK(m.points[0].separation == doctest::Approx(-0.2f));

    // 동일 중심점 (퇴화 케이스 처리)
    REQUIRE(collideShapes2D(*c, {{0.f, 0.f}, {}}, *c, {{0.f, 0.f}, {}}, 0.f, m));
    CHECK(m.count == 1);
    CHECK(isFinite(m.normal));

    // Box - Box 2점 접촉 다양체
    REQUIRE(collideShapes2D(*b, {{0.f, 0.f}, {}}, *b, {{0.f, 0.95f}, {}}, 0.f, m));
    CHECK(m.count == 2);
    CHECK(m.normal.y == doctest::Approx(1.f));
    CHECK(m.points[0].separation == doctest::Approx(-0.05f).epsilon(1e-4));
    CHECK(m.points[1].separation == doctest::Approx(-0.05f).epsilon(1e-4));

    // Circle - Box
    REQUIRE(collideShapes2D(*c, {{0.f, 0.9f}, {}}, *b, {{0.f, 0.f}, {}}, 0.f, m));
    CHECK(m.count == 1);
    CHECK(m.normal.y == doctest::Approx(-1.f));
    CHECK(m.points[0].separation == doctest::Approx(-0.1f).epsilon(1e-4));

    // Capsule - Box
    REQUIRE(collideShapes2D(*cap, {{0.f, 1.2f}, {}}, *b, {{0.f, 0.f}, {}}, 0.f, m));
    CHECK(m.count == 1);
    CHECK(m.points[0].separation == doctest::Approx(-0.05f).epsilon(1e-3));

    // Segment - Circle
    REQUIRE(collideShapes2D(*seg, {{0.f, 0.f}, {}}, *c, {{0.f, 0.4f}, {}}, 0.f, m));
    CHECK(m.count == 1);
    CHECK(m.normal.y == doctest::Approx(1.f));
    CHECK(m.points[0].separation == doctest::Approx(-0.1f).epsilon(1e-4));
}
