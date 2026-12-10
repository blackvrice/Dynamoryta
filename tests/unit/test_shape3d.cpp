#include <doctest/doctest.h>

#include <dynamoryta/collision/Shape3D.hpp>

using namespace dynamoryta;

TEST_CASE("math: Mat3 inverse, quaternion round trip and eigen decomposition") {
    const Quat q = normalize(Quat{0.3f, -0.2f, 0.5f, 0.8f});
    const Mat3 r = Mat3::fromQuat(q);
    const Vec3 v{1.f, 2.f, 3.f};
    const Vec3 a = r * v;
    const Vec3 b = rotate(q, v);
    CHECK(a.x == doctest::Approx(b.x));
    CHECK(a.y == doctest::Approx(b.y));
    CHECK(a.z == doctest::Approx(b.z));
    const Quat q2 = quatFromMat3(r);
    CHECK(std::fabs(dot(q, q2)) == doctest::Approx(1.f));
    const Mat3 m = r * Mat3::diagonal({2.f, 5.f, 9.f}) * transpose(r);
    const Mat3 id = m * inverse(m);
    CHECK(id.c0.x == doctest::Approx(1.f));
    CHECK(id.c1.x == doctest::Approx(0.f).epsilon(1e-4));
    Mat3 axes;
    Vec3 ev = eigenSymmetric(m, axes);
    f32 e[3] = {ev.x, ev.y, ev.z};
    std::sort(e, e + 3);
    CHECK(e[0] == doctest::Approx(2.f));
    CHECK(e[1] == doctest::Approx(5.f));
    CHECK(e[2] == doctest::Approx(9.f));
    CHECK(determinant(axes) == doctest::Approx(1.f));
}

TEST_CASE("shape3d: primitive factories validate arguments") {
    CHECK(SphereShape(0.f) == nullptr);
    CHECK(SphereShape(std::nanf("")) == nullptr);
    CHECK(BoxShape({1.f, -1.f, 1.f}) == nullptr);
    CHECK(CapsuleShape(-1.f, 1.f) == nullptr);
    CHECK(CylinderShape(1.f, 0.f) == nullptr);
    CHECK(PlaneShape({0.f, 0.f, 0.f}, 0.f) == nullptr);
    REQUIRE(SphereShape(1.f) != nullptr);
    CHECK(SphereShape(1.f)->type() == ShapeType3D::Sphere);
    CHECK_FALSE(PlaneShape({0.f, 1.f, 0.f}, 0.f)->supportsDynamic());
}

TEST_CASE("shape3d: mass properties match analytic formulas") {
    const f32 rho = 1000.f;
    const auto sphere = SphereShape(0.5f)->massProperties(rho);
    CHECK(sphere.mass == doctest::Approx(rho * 4.f / 3.f * kPi * 0.125f));
    CHECK(sphere.inertia.c0.x == doctest::Approx(0.4f * sphere.mass * 0.25f));

    const auto box = BoxShape({1.f, 2.f, 3.f})->massProperties(rho);
    CHECK(box.mass == doctest::Approx(rho * 48.f));
    CHECK(box.inertia.c0.x == doctest::Approx(box.mass / 3.f * (4.f + 9.f)));
    CHECK(box.inertia.c2.z == doctest::Approx(box.mass / 3.f * (1.f + 4.f)));

    const auto cyl = CylinderShape(1.f, 0.5f)->massProperties(rho);
    CHECK(cyl.mass == doctest::Approx(rho * kPi * 0.25f * 2.f));
    CHECK(cyl.inertia.c1.y == doctest::Approx(0.5f * cyl.mass * 0.25f));

    // 반지름이 아주 작은 캡슐 ≈ 원기둥이 아닌 선분, 높이 0 캡슐 = 구
    const auto cap = CapsuleShape(0.f, 0.5f)->massProperties(rho);
    CHECK(cap.mass == doctest::Approx(sphere.mass));
    CHECK(cap.inertia.c0.x == doctest::Approx(sphere.inertia.c0.x).epsilon(1e-3));
}

TEST_CASE("shape3d: convex hull of cube corners merges into six quads and matches box mass") {
    std::vector<Vec3> pts;
    for (int i = 0; i < 8; ++i) {
        pts.push_back({(i & 1) ? 1.f : -1.f, (i & 2) ? 2.f : -2.f, (i & 4) ? 3.f : -3.f});
    }
    pts.push_back({0.f, 0.f, 0.f});  // 안쪽 점은 버린다
    pts.push_back({1.f, 0.f, 0.f});  // 면 위의 점도
    auto hull = ConvexHullShape(pts);
    REQUIRE(hull);
    const auto& poly = static_cast<const ConvexHullShape3D&>(**hull).polyhedron();
    CHECK(poly.vertices.size() == 8);
    CHECK(poly.faces.size() == 6);
    CHECK(poly.edges.size() == 24);
    CHECK(poly.edgeDirections.size() == 3);
    for (const auto& f : poly.faces) {
        CHECK(f.indexCount == 4);
    }
    const auto mHull = (*hull)->massProperties(1.f);
    const auto mBox = BoxShape({1.f, 2.f, 3.f})->massProperties(1.f);
    CHECK(mHull.mass == doctest::Approx(mBox.mass));
    CHECK(mHull.centerOfMass.x == doctest::Approx(0.f).epsilon(1e-5));
    CHECK(mHull.inertia.c0.x == doctest::Approx(mBox.inertia.c0.x));
    CHECK(mHull.inertia.c1.y == doctest::Approx(mBox.inertia.c1.y));
    CHECK(mHull.inertia.c0.y == doctest::Approx(0.f).epsilon(1e-4));
}

TEST_CASE("shape3d: convex hull rejects degenerate input") {
    std::vector<Vec3> flat{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}};
    CHECK_FALSE(ConvexHullShape(flat));
    std::vector<Vec3> few{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    CHECK_FALSE(ConvexHullShape(few));
    std::vector<Vec3> nan{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, std::nanf("")}};
    CHECK(ConvexHullShape(nan).error().code == ErrorCode::InvalidArgument);
}

TEST_CASE("shape3d: triangle mesh, height field and compound") {
    const std::vector<Vec3> v{{0, 0, 0}, {1, 0, 0}, {0, 0, 1}, {1, 0, 1}};
    const std::vector<u32> idx{0, 2, 1, 1, 2, 3, 0, 0, 0};
    auto mesh = TriangleMeshShape(v, idx);
    REQUIRE(mesh);
    CHECK(static_cast<const TriangleMeshShape3D&>(**mesh).triangleCount() == 2); // 퇴화 삼각형은 버린다
    CHECK_FALSE((*mesh)->supportsDynamic());
    const std::vector<u32> bad{0, 1, 9};
    CHECK_FALSE(TriangleMeshShape(v, bad));

    const std::vector<f32> h{0, 1, 2, 3};
    auto hf = HeightFieldShape(2, 2, h, {2.f, 1.f, 2.f});
    REQUIRE(hf);
    CHECK((*hf)->localBounds().max.y == doctest::Approx(3.f));
    Vec3 a, b, c;
    static_cast<const HeightFieldShape3D&>(**hf).cellTriangle(0, 0, 0, a, b, c);
    CHECK(cross(b - a, c - a).y > 0.f); // 위를 본다

    const CompoundChild3D kids[2] = {{SphereShape(1.f), {{-2.f, 0.f, 0.f}, {}}}, {SphereShape(1.f), {{2.f, 0.f, 0.f}, {}}}};
    auto comp = CompoundShape(kids);
    REQUIRE(comp);
    const auto mp = (*comp)->massProperties(1.f);
    const f32 ms = 4.f / 3.f * kPi;
    CHECK(mp.mass == doctest::Approx(2.f * ms));
    CHECK(mp.inertia.c1.y == doctest::Approx(2.f * (0.4f * ms + ms * 4.f)));
    const CompoundChild3D nested[1] = {{*comp, {}}};
    CHECK_FALSE(CompoundShape(nested));
}
