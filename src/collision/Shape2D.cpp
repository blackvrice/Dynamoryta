// 2D 충돌 모양 구현 (collision 모듈).

#include <dynamoryta/collision/Shape2D.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

Shape2D::~Shape2D() = default;

bool Shape2D::supportsDynamic() const noexcept {
    switch (m_type) {
    case ShapeType2D::Circle:
    case ShapeType2D::Box:
    case ShapeType2D::Capsule:
    case ShapeType2D::ConvexPolygon:
        return true;
    case ShapeType2D::Segment:
        return false;
    case ShapeType2D::Compound: {
        const auto& c = static_cast<const CompoundShape2D&>(*this);
        for (const auto& child : c.children()) {
            if (!child.shape || !child.shape->supportsDynamic()) {
                return false;
            }
        }
        return !c.children().empty();
    }
    }
    return false;
}

MassProperties2D Shape2D::massProperties(f32 density) const {
    if (!isFinite(density) || density <= 0.f) {
        return {};
    }
    switch (m_type) {
    case ShapeType2D::Circle: {
        const f32 r = static_cast<const CircleShape2D&>(*this).radius();
        const f32 area = kPi * r * r;
        const f32 mass = density * area;
        const f32 inertia = 0.5f * mass * r * r;
        return {mass, {}, inertia};
    }
    case ShapeType2D::Box: {
        const Vec2 h = static_cast<const BoxShape2D&>(*this).halfExtents();
        const f32 w = 2.f * h.x;
        const f32 ht = 2.f * h.y;
        const f32 mass = density * w * ht;
        const f32 inertia = mass * (w * w + ht * ht) / 12.f;
        return {mass, {}, inertia};
    }
    case ShapeType2D::Capsule: {
        const auto& cap = static_cast<const CapsuleShape2D&>(*this);
        const f32 r = cap.radius();
        const f32 hh = cap.halfHeight();
        // 직사각형(폭 2r, 높이 2hh) + 양 끝 반원(합쳐서 원 반지름 r)
        const f32 rectArea = 4.f * r * hh;
        const f32 circArea = kPi * r * r;
        const f32 rectMass = density * rectArea;
        const f32 circMass = density * circArea;
        const f32 mass = rectMass + circMass;
        const f32 rectI = rectMass * (4.f * r * r + 4.f * hh * hh) / 12.f;
        // 각 반원의 질량중심 오프셋: hh + 4r/(3π)
        const f32 semiI = circMass * (0.5f * r * r + hh * hh + (4.f * r * hh) / (3.f * kPi));
        return {mass, {}, rectI + semiI};
    }
    case ShapeType2D::Segment:
        return {};
    case ShapeType2D::ConvexPolygon: {
        const auto& poly = static_cast<const ConvexPolygonShape2D&>(*this);
        const auto verts = poly.vertices();
        if (verts.size() < 3) {
            return {};
        }
        // 기준점을 첫 정점으로 이동하여 수치 정밀도 확보
        const Vec2 ref = verts[0];
        f32 area = 0.f;
        Vec2 center{};
        f32 inertiaRef = 0.f;
        for (usize i = 1; i + 1 < verts.size(); ++i) {
            const Vec2 e1 = verts[i] - ref;
            const Vec2 e2 = verts[i + 1] - ref;
            const f32 d = cross(e1, e2);
            const f32 triArea = 0.5f * d;
            area += triArea;
            center = center + (e1 + e2) * (triArea / 3.f);
            const f32 ix = e1.x * e1.x + e1.x * e2.x + e2.x * e2.x;
            const f32 iy = e1.y * e1.y + e1.y * e2.y + e2.y * e2.y;
            inertiaRef += (d / 12.f) * (ix + iy);
        }
        if (area <= 1.0e-10f) {
            return {};
        }
        const Vec2 localCom = center / area;
        const f32 mass = density * area;
        // 평행축 정리로 질량 중심 기준 관성으로 변환
        const f32 inertia = std::max(0.f, density * inertiaRef - mass * lengthSquared(localCom));
        return {mass, ref + localCom, inertia};
    }
    case ShapeType2D::Compound: {
        const auto& comp = static_cast<const CompoundShape2D&>(*this);
        f32 totalMass = 0.f;
        Vec2 weightedCom{};
        struct ChildMp {
            f32 mass;
            Vec2 com;
            f32 inertia;
        };
        std::vector<ChildMp> parts;
        parts.reserve(comp.children().size());
        for (const auto& child : comp.children()) {
            const f32 rho = child.hasMaterial ? child.material.density : density;
            const MassProperties2D mp = child.shape->massProperties(rho);
            if (mp.mass <= 0.f) {
                continue;
            }
            const Vec2 c = child.localTransform.apply(mp.centerOfMass);
            totalMass += mp.mass;
            weightedCom = weightedCom + c * mp.mass;
            parts.push_back({mp.mass, c, mp.inertia});
        }
        if (totalMass <= 0.f) {
            return {};
        }
        const Vec2 com = weightedCom / totalMass;
        f32 totalInertia = 0.f;
        for (const auto& p : parts) {
            const Vec2 d = p.com - com;
            totalInertia += p.inertia + p.mass * lengthSquared(d);
        }
        return {totalMass, com, totalInertia};
    }
    }
    return {};
}

Aabb2 Shape2D::computeBounds(const Transform2& xf) const noexcept {
    switch (m_type) {
    case ShapeType2D::Circle: {
        const f32 r = static_cast<const CircleShape2D&>(*this).radius();
        return {xf.position - Vec2{r, r}, xf.position + Vec2{r, r}};
    }
    case ShapeType2D::Box: {
        const Vec2 h = static_cast<const BoxShape2D&>(*this).halfExtents();
        const f32 ac = std::fabs(xf.rotation.c);
        const f32 as = std::fabs(xf.rotation.s);
        const Vec2 ext{ac * h.x + as * h.y, as * h.x + ac * h.y};
        return {xf.position - ext, xf.position + ext};
    }
    case ShapeType2D::Capsule: {
        const auto& cap = static_cast<const CapsuleShape2D&>(*this);
        const Vec2 p0 = xf.apply({0.f, -cap.halfHeight()});
        const Vec2 p1 = xf.apply({0.f, cap.halfHeight()});
        Aabb2 b{minPerElem(p0, p1), maxPerElem(p0, p1)};
        return b.expanded(cap.radius());
    }
    case ShapeType2D::Segment: {
        const auto& seg = static_cast<const SegmentShape2D&>(*this);
        const Vec2 p0 = xf.apply(seg.a());
        const Vec2 p1 = xf.apply(seg.b());
        return {minPerElem(p0, p1), maxPerElem(p0, p1)};
    }
    case ShapeType2D::ConvexPolygon: {
        const auto& poly = static_cast<const ConvexPolygonShape2D&>(*this);
        Aabb2 b{};
        for (const Vec2& v : poly.vertices()) {
            b.include(xf.apply(v));
        }
        return b;
    }
    case ShapeType2D::Compound: {
        const auto& comp = static_cast<const CompoundShape2D&>(*this);
        Aabb2 b{};
        for (const auto& child : comp.children()) {
            b.include(child.shape->computeBounds(xf * child.localTransform));
        }
        return b;
    }
    }
    return {};
}

// ---------------------------------------------------------------- 생성자
CircleShape2D::CircleShape2D(f32 radius) noexcept
    : Shape2D(ShapeType2D::Circle, {{-radius, -radius}, {radius, radius}}), m_radius(radius) {}

BoxShape2D::BoxShape2D(Vec2 halfExtents) noexcept
    : Shape2D(ShapeType2D::Box, {-halfExtents, halfExtents}), m_halfExtents(halfExtents) {}

CapsuleShape2D::CapsuleShape2D(f32 halfHeight, f32 radius) noexcept
    : Shape2D(ShapeType2D::Capsule, {{-radius, -(halfHeight + radius)}, {radius, halfHeight + radius}}),
      m_halfHeight(halfHeight), m_radius(radius) {}

SegmentShape2D::SegmentShape2D(Vec2 a, Vec2 b) noexcept
    : Shape2D(ShapeType2D::Segment, {minPerElem(a, b), maxPerElem(a, b)}), m_a(a), m_b(b) {}

ConvexPolygonShape2D::ConvexPolygonShape2D(std::vector<Vec2> vertices, std::vector<Vec2> normals, Vec2 centroid)
    : Shape2D(ShapeType2D::ConvexPolygon, {}),
      m_vertices(std::move(vertices)),
      m_normals(std::move(normals)),
      m_centroid(centroid) {
    Aabb2 b{};
    for (const Vec2& v : m_vertices) {
        b.include(v);
    }
    setLocalBounds(b);
}

CompoundShape2D::CompoundShape2D(std::vector<CompoundChild2D> children)
    : Shape2D(ShapeType2D::Compound, {}), m_children(std::move(children)) {
    Aabb2 b{};
    for (const auto& child : m_children) {
        b.include(child.shape->computeBounds(child.localTransform));
    }
    setLocalBounds(b);
}

// ---------------------------------------------------------------- 팩토리
ShapeRef2D CircleShape(f32 radius) {
    if (!isFinite(radius) || radius <= 0.f) {
        return nullptr;
    }
    return std::make_shared<CircleShape2D>(radius);
}

ShapeRef2D BoxShape2(Vec2 halfExtents) {
    if (!isFinite(halfExtents) || halfExtents.x <= 0.f || halfExtents.y <= 0.f) {
        return nullptr;
    }
    return std::make_shared<BoxShape2D>(halfExtents);
}

ShapeRef2D CapsuleShape2(f32 halfHeight, f32 radius) {
    if (!isFinite(halfHeight) || !isFinite(radius) || halfHeight < 0.f || radius <= 0.f) {
        return nullptr;
    }
    return std::make_shared<CapsuleShape2D>(halfHeight, radius);
}

ShapeRef2D SegmentShape2(Vec2 a, Vec2 b) {
    if (!isFinite(a) || !isFinite(b) || lengthSquared(b - a) <= 1.0e-10f) {
        return nullptr;
    }
    return std::make_shared<SegmentShape2D>(a, b);
}

Result<ShapeRef2D> ConvexPolygonShape(std::span<const Vec2> points) {
    if (points.size() < 3 || points.size() > ConvexPolygonShape2D::kMaxPolygonVertices) {
        return makeError(ErrorCode::InvalidArgument, "ConvexPolygonShape requires 3..64 points");
    }
    std::vector<Vec2> pts;
    pts.reserve(points.size());
    for (const Vec2& p : points) {
        if (!isFinite(p)) {
            return makeError(ErrorCode::InvalidArgument, "ConvexPolygonShape point is not finite");
        }
        pts.push_back(p);
    }

    // Andrew's Monotone Chain 으로 2D 볼록 껍질(반시계) 계산
    std::sort(pts.begin(), pts.end(), [](Vec2 a, Vec2 b) {
        return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
    // 중복 점 제거
    pts.erase(std::unique(pts.begin(), pts.end(), [](Vec2 a, Vec2 b) {
                  return lengthSquared(a - b) <= 1.0e-10f;
              }),
              pts.end());
    if (pts.size() < 3) {
        return makeError(ErrorCode::InvalidArgument, "ConvexPolygonShape degenerate point set");
    }

    std::vector<Vec2> hull;
    hull.reserve(pts.size() * 2);
    for (const Vec2& p : pts) {
        while (hull.size() >= 2 && cross(hull[hull.size() - 1] - hull[hull.size() - 2], p - hull[hull.size() - 2]) <= 1.0e-7f) {
            hull.pop_back();
        }
        hull.push_back(p);
    }
    const usize lowerSize = hull.size();
    for (usize i = pts.size() - 1; i-- > 0;) {
        const Vec2& p = pts[i];
        while (hull.size() > lowerSize &&
               cross(hull[hull.size() - 1] - hull[hull.size() - 2], p - hull[hull.size() - 2]) <= 1.0e-7f) {
            hull.pop_back();
        }
        hull.push_back(p);
    }
    hull.pop_back(); // 마지막 점은 첫 점과 중복

    if (hull.size() < 3) {
        return makeError(ErrorCode::InvalidArgument, "ConvexPolygonShape points are collinear");
    }

    // 면적 검증 및 법선 계산 (반시계 정점 → 바깥 법선 = perpRight(edge))
    f32 area2 = 0.f;
    Vec2 centroid{};
    std::vector<Vec2> normals(hull.size());
    for (usize i = 0; i < hull.size(); ++i) {
        const Vec2 a = hull[i];
        const Vec2 b = hull[(i + 1) % hull.size()];
        const Vec2 e = b - a;
        const f32 len = length(e);
        if (len <= 1.0e-6f) {
            return makeError(ErrorCode::InvalidArgument, "ConvexPolygonShape has zero-length edge");
        }
        normals[i] = Vec2{e.y / len, -e.x / len};
        area2 += cross(a, b);
        centroid = centroid + a;
    }
    if (area2 <= 1.0e-7f) {
        return makeError(ErrorCode::InvalidArgument, "ConvexPolygonShape area is zero");
    }
    centroid = centroid / static_cast<f32>(hull.size());

    return ShapeRef2D(std::make_shared<ConvexPolygonShape2D>(std::move(hull), std::move(normals), centroid));
}

Result<ShapeRef2D> CompoundShape2(std::span<const CompoundChild2D> children) {
    if (children.empty()) {
        return makeError(ErrorCode::InvalidArgument, "CompoundShape2 requires at least one child");
    }
    std::vector<CompoundChild2D> list;
    list.reserve(children.size());
    for (const auto& c : children) {
        if (!c.shape) {
            return makeError(ErrorCode::InvalidArgument, "CompoundShape2 child shape is null");
        }
        if (c.shape->type() == ShapeType2D::Compound) {
            return makeError(ErrorCode::InvalidArgument, "CompoundShape2 nested compounds are not supported");
        }
        if (!isFinite(c.localTransform.position) || !isFinite(c.localTransform.rotation.c) ||
            !isFinite(c.localTransform.rotation.s)) {
            return makeError(ErrorCode::InvalidArgument, "CompoundShape2 child transform is invalid");
        }
        if (c.hasMaterial && !isValidMaterial(c.material)) {
            return makeError(ErrorCode::InvalidArgument, "CompoundShape2 child material is invalid");
        }
        list.push_back(c);
    }
    return ShapeRef2D(std::make_shared<CompoundShape2D>(std::move(list)));
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
