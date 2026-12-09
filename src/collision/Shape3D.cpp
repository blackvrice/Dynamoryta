// 3D 모양: 만들기 · 경계 · 질량 특성 · 메시 BVH.

#include <dynamoryta/collision/Shape3D.hpp>

#include <algorithm>
#include <cmath>
#include <numeric>

#include "collision/ConvexHullBuilder.hpp"

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {
namespace {

bool positiveFinite(f32 v) {
    return std::isfinite(v) && v > 0.f;
}

// 다면체 질량 특성 (공분산 방법 — 기준점에서 면 삼각형으로 사면체 분할)
MassProperties3D polyhedronMass(const ConvexPolyhedron& poly, f32 density) {
    const Vec3 ref = poly.centroid;
    f32 volume = 0.f;
    Vec3 comSum{};
    Mat3 cov = Mat3::zero();
    const Mat3 canon{{2.f / 120.f, 1.f / 120.f, 1.f / 120.f},
                     {1.f / 120.f, 2.f / 120.f, 1.f / 120.f},
                     {1.f / 120.f, 1.f / 120.f, 2.f / 120.f}};
    for (const auto& f : poly.faces) {
        const Vec3 a = poly.vertices[poly.faceIndices[f.firstIndex]] - ref;
        for (u32 k = 1; k + 1 < f.indexCount; ++k) {
            const Vec3 b = poly.vertices[poly.faceIndices[f.firstIndex + k]] - ref;
            const Vec3 c = poly.vertices[poly.faceIndices[f.firstIndex + k + 1]] - ref;
            const Mat3 A{a, b, c};
            const f32 det = determinant(A);
            volume += det / 6.f;
            comSum += (a + b + c) * (det / 24.f);
            cov = cov + (A * canon * transpose(A)) * det;
        }
    }
    MassProperties3D mp;
    if (volume <= 0.f) {
        return mp;
    }
    const Vec3 com = comSum / volume;
    cov = cov - Mat3::outer(com, com) * volume;
    const Mat3 inertia = Mat3::identity() * trace(cov) - cov;
    mp.mass = volume * density;
    mp.centerOfMass = com + ref;
    mp.inertia = inertia * density;
    return mp;
}

ConvexPolyhedron boxPolyhedron(Vec3 h) {
    ConvexPolyhedron p;
    for (int i = 0; i < 8; ++i) {
        p.vertices.push_back({(i & 1) ? h.x : -h.x, (i & 2) ? h.y : -h.y, (i & 4) ? h.z : -h.z});
    }
    // 바깥에서 볼 때 반시계
    const u32 faces[6][4] = {
        {1, 3, 7, 5}, // +x
        {0, 4, 6, 2}, // -x
        {2, 6, 7, 3}, // +y
        {0, 1, 5, 4}, // -y
        {4, 5, 7, 6}, // +z
        {0, 2, 3, 1}, // -z
    };
    const Vec3 normals[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    for (int f = 0; f < 6; ++f) {
        ConvexPolyhedron::Face face;
        face.normal = normals[f];
        face.offset = dot(normals[f], p.vertices[faces[f][0]]);
        face.firstIndex = static_cast<u32>(p.faceIndices.size());
        face.indexCount = 4;
        for (u32 v : faces[f]) {
            p.faceIndices.push_back(v);
        }
        p.faces.push_back(face);
    }
    detail::finalizePolyhedron(p);
    return p;
}

Aabb3 polyBounds(const ConvexPolyhedron& p) {
    Aabb3 b;
    for (const Vec3& v : p.vertices) {
        b.include(v);
    }
    return b;
}

// 물체를 회전 r, 이동 t 했을 때의 관성 (질량 중심 기준 텐서를 부모 원점 기준 아닌 새 질량 중심 기준으로 옮기는 데 쓴다)
Mat3 rotateInertia(const Mat3& inertia, const Quat& q) {
    const Mat3 r = Mat3::fromQuat(q);
    return r * inertia * transpose(r);
}
// 평행축: 질량 m 이 질량 중심에서 d 만큼 떨어진 축에 대한 관성 증가분
Mat3 parallelAxis(f32 m, Vec3 d) {
    return (Mat3::identity() * dot(d, d) - Mat3::outer(d, d)) * m;
}

} // namespace

Shape3D::~Shape3D() = default;

bool Shape3D::supportsDynamic() const noexcept {
    switch (m_type) {
    case ShapeType3D::TriangleMesh:
    case ShapeType3D::HeightField:
    case ShapeType3D::Plane:
        return false;
    case ShapeType3D::Compound:
        for (const auto& c : static_cast<const CompoundShape3D*>(this)->children()) {
            if (!c.shape->supportsDynamic()) {
                return false;
            }
        }
        return true;
    default:
        return true;
    }
}

MassProperties3D Shape3D::massProperties(f32 density) const {
    MassProperties3D mp;
    switch (m_type) {
    case ShapeType3D::Sphere: {
        const f32 r = static_cast<const SphereShape3D*>(this)->radius();
        mp.mass = density * (4.f / 3.f) * kPi * r * r * r;
        const f32 i = 0.4f * mp.mass * r * r;
        mp.inertia = Mat3::diagonal({i, i, i});
        break;
    }
    case ShapeType3D::Box: {
        const Vec3 h = static_cast<const BoxShape3D*>(this)->halfExtents();
        mp.mass = density * 8.f * h.x * h.y * h.z;
        const f32 k = mp.mass / 3.f;
        mp.inertia = Mat3::diagonal({k * (h.y * h.y + h.z * h.z), k * (h.x * h.x + h.z * h.z), k * (h.x * h.x + h.y * h.y)});
        break;
    }
    case ShapeType3D::Capsule: {
        const auto* c = static_cast<const CapsuleShape3D*>(this);
        const f32 r = c->radius();
        const f32 h = c->halfHeight();
        const f32 mc = density * kPi * r * r * 2.f * h;                 // 원기둥
        const f32 mh = density * (2.f / 3.f) * kPi * r * r * r;         // 반구 하나
        mp.mass = mc + 2.f * mh;
        const f32 iyy = mc * r * r * 0.5f + 2.f * mh * 0.4f * r * r;
        const f32 dist = h + 0.375f * r;                                 // 반구 질량 중심까지
        const f32 ixx = mc * (r * r / 4.f + (2.f * h) * (2.f * h) / 12.f) +
                        2.f * (mh * (83.f / 320.f) * r * r + mh * dist * dist);
        mp.inertia = Mat3::diagonal({ixx, iyy, ixx});
        break;
    }
    case ShapeType3D::Cylinder: {
        const auto* c = static_cast<const CylinderShape3D*>(this);
        const f32 r = c->radius();
        const f32 h = c->halfHeight();
        mp.mass = density * kPi * r * r * 2.f * h;
        const f32 iyy = 0.5f * mp.mass * r * r;
        const f32 ixx = mp.mass * (3.f * r * r + 4.f * h * h) / 12.f;
        mp.inertia = Mat3::diagonal({ixx, iyy, ixx});
        break;
    }
    case ShapeType3D::ConvexHull:
        mp = polyhedronMass(static_cast<const ConvexHullShape3D*>(this)->polyhedron(), density);
        break;
    case ShapeType3D::Compound: {
        // 자식 재질 밀도가 있으면 그것을 쓴다
        f32 total = 0.f;
        Vec3 comSum{};
        std::vector<MassProperties3D> parts;
        const auto children = static_cast<const CompoundShape3D*>(this)->children();
        for (const auto& c : children) {
            MassProperties3D cm = c.shape->massProperties(c.hasMaterial ? c.material.density : density);
            cm.centerOfMass = c.localTransform.apply(cm.centerOfMass);
            cm.inertia = rotateInertia(cm.inertia, c.localTransform.rotation);
            total += cm.mass;
            comSum += cm.centerOfMass * cm.mass;
            parts.push_back(cm);
        }
        if (total <= 0.f) {
            break;
        }
        mp.mass = total;
        mp.centerOfMass = comSum / total;
        mp.inertia = Mat3::zero();
        for (const auto& p : parts) {
            mp.inertia = mp.inertia + p.inertia + parallelAxis(p.mass, p.centerOfMass - mp.centerOfMass);
        }
        break;
    }
    case ShapeType3D::TriangleMesh:
    case ShapeType3D::HeightField:
    case ShapeType3D::Plane:
        break;
    }
    return mp;
}

SphereShape3D::SphereShape3D(f32 radius) noexcept
    : Shape3D(ShapeType3D::Sphere, Aabb3{{-radius, -radius, -radius}, {radius, radius, radius}}), m_radius(radius) {}

BoxShape3D::BoxShape3D(Vec3 halfExtents)
    : Shape3D(ShapeType3D::Box, Aabb3{-halfExtents, halfExtents}), m_halfExtents(halfExtents),
      m_poly(boxPolyhedron(halfExtents)) {}

CapsuleShape3D::CapsuleShape3D(f32 halfHeight, f32 radius) noexcept
    : Shape3D(ShapeType3D::Capsule, Aabb3{{-radius, -halfHeight - radius, -radius}, {radius, halfHeight + radius, radius}}),
      m_halfHeight(halfHeight), m_radius(radius) {}

CylinderShape3D::CylinderShape3D(f32 halfHeight, f32 radius) noexcept
    : Shape3D(ShapeType3D::Cylinder, Aabb3{{-radius, -halfHeight, -radius}, {radius, halfHeight, radius}}),
      m_halfHeight(halfHeight), m_radius(radius) {}

ConvexHullShape3D::ConvexHullShape3D(ConvexPolyhedron poly)
    : Shape3D(ShapeType3D::ConvexHull, polyBounds(poly)), m_poly(std::move(poly)) {}

TriangleMeshShape3D::TriangleMeshShape3D(std::vector<Vec3> vertices, std::vector<u32> indices)
    : Shape3D(ShapeType3D::TriangleMesh, Aabb3{}), m_vertices(std::move(vertices)), m_indices(std::move(indices)) {
    const usize triCount = m_indices.size() / 3;
    m_triOrder.resize(triCount);
    std::iota(m_triOrder.begin(), m_triOrder.end(), 0u);
    std::vector<Aabb3> triBox(triCount);
    std::vector<Vec3> centroid(triCount);
    for (usize t = 0; t < triCount; ++t) {
        Vec3 a, b, c;
        triangle(t, a, b, c);
        triBox[t].include(a);
        triBox[t].include(b);
        triBox[t].include(c);
        centroid[t] = (a + b + c) / 3.f;
    }
    // 위에서 아래로: 가장 긴 축의 중앙값으로 나눈다. 잎은 삼각형 4 개 이하
    struct Build {
        u32 node;
        u32 begin;
        u32 end;
    };
    m_nodes.push_back({});
    std::vector<Build> stack{{0u, 0u, static_cast<u32>(triCount)}};
    while (!stack.empty()) {
        const Build b = stack.back();
        stack.pop_back();
        Aabb3 bounds;
        Aabb3 cbounds;
        for (u32 i = b.begin; i < b.end; ++i) {
            bounds.include(triBox[m_triOrder[i]]);
            cbounds.include(centroid[m_triOrder[i]]);
        }
        m_nodes[b.node].bounds = bounds;
        if (b.end - b.begin <= 4) {
            m_nodes[b.node].firstTri = b.begin;
            m_nodes[b.node].triCount = b.end - b.begin;
            continue;
        }
        const Vec3 ext = cbounds.max - cbounds.min;
        const int axis = ext.x >= ext.y && ext.x >= ext.z ? 0 : (ext.y >= ext.z ? 1 : 2);
        const u32 mid = (b.begin + b.end) / 2;
        std::nth_element(m_triOrder.begin() + b.begin, m_triOrder.begin() + mid, m_triOrder.begin() + b.end,
                         [&](u32 x, u32 y) {
                             const f32 cx = comp(centroid[x], axis);
                             const f32 cy = comp(centroid[y], axis);
                             return cx != cy ? cx < cy : x < y;
                         });
        const u32 left = static_cast<u32>(m_nodes.size());
        m_nodes.push_back({});
        m_nodes.push_back({});
        m_nodes[b.node].left = left;
        m_nodes[b.node].right = left + 1;
        stack.push_back({left, b.begin, mid});
        stack.push_back({left + 1, mid, b.end});
    }
    setLocalBounds(m_nodes[0].bounds);
}

HeightFieldShape3D::HeightFieldShape3D(u32 columns, u32 rows, std::vector<f32> heights, Vec3 scale)
    : Shape3D(ShapeType3D::HeightField, Aabb3{}), m_columns(columns), m_rows(rows), m_heights(std::move(heights)),
      m_scale(scale) {
    f32 lo = kMaxFloat;
    f32 hi = -kMaxFloat;
    m_cellMin.resize(static_cast<usize>(columns - 1) * (rows - 1));
    m_cellMax.resize(m_cellMin.size());
    for (u32 z = 0; z + 1 < rows; ++z) {
        for (u32 x = 0; x + 1 < columns; ++x) {
            const f32 h[4] = {height(x, z), height(x + 1, z), height(x, z + 1), height(x + 1, z + 1)};
            const f32 mn = std::min({h[0], h[1], h[2], h[3]}) * scale.y;
            const f32 mx = std::max({h[0], h[1], h[2], h[3]}) * scale.y;
            m_cellMin[z * (columns - 1) + x] = std::min(mn, mx);
            m_cellMax[z * (columns - 1) + x] = std::max(mn, mx);
            lo = std::min(lo, std::min(mn, mx));
            hi = std::max(hi, std::max(mn, mx));
        }
    }
    setLocalBounds(Aabb3{{0.f, lo, 0.f},
                         {static_cast<f32>(columns - 1) * scale.x, hi, static_cast<f32>(rows - 1) * scale.z}});
}

void HeightFieldShape3D::cellTriangle(u32 x, u32 z, u32 k, Vec3& a, Vec3& b, Vec3& c) const noexcept {
    // 칸의 네 점: p00 (x, z) · p10 (x+1, z) · p01 (x, z+1) · p11. 위 (+Y) 에서 볼 때 반시계
    const Vec3 p00 = vertex(x, z);
    const Vec3 p10 = vertex(x + 1, z);
    const Vec3 p01 = vertex(x, z + 1);
    const Vec3 p11 = vertex(x + 1, z + 1);
    if (k == 0) {
        a = p00;
        b = p01;
        c = p10;
    } else {
        a = p10;
        b = p01;
        c = p11;
    }
}

PlaneShape3D::PlaneShape3D(Vec3 normal, f32 offset) noexcept
    : Shape3D(ShapeType3D::Plane, Aabb3{{-kHalfSize, -kHalfSize, -kHalfSize}, {kHalfSize, kHalfSize, kHalfSize}}),
      m_normal(normal), m_offset(offset) {
    // 축에 맞춘 평면이면 경계를 얇게 (광역 단계의 거짓 쌍을 줄인다): 법선 축 방향으로는 평면 아래 kHalfSize 까지만
    Aabb3 b = localBounds();
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(comp(normal, i)) > 0.9999f) {
            const f32 s = comp(normal, i) > 0.f ? 1.f : -1.f;
            const f32 surface = offset * s;
            if (s > 0.f) {
                setComp(b.max, i, surface);
            } else {
                setComp(b.min, i, -surface);
            }
        }
    }
    setLocalBounds(b);
}

CompoundShape3D::CompoundShape3D(std::vector<CompoundChild3D> children)
    : Shape3D(ShapeType3D::Compound, Aabb3{}), m_children(std::move(children)) {
    Aabb3 b;
    for (const auto& c : m_children) {
        b.include(transformAabb(c.shape->localBounds(), c.localTransform));
    }
    setLocalBounds(b);
}

// ---------------------------------------------------------------- 만들기
ShapeRef3D SphereShape(f32 radius) {
    if (!positiveFinite(radius)) {
        return nullptr;
    }
    return std::make_shared<SphereShape3D>(radius);
}

ShapeRef3D BoxShape(Vec3 h) {
    if (!positiveFinite(h.x) || !positiveFinite(h.y) || !positiveFinite(h.z)) {
        return nullptr;
    }
    return std::make_shared<BoxShape3D>(h);
}

ShapeRef3D CapsuleShape(f32 halfHeight, f32 radius) {
    if (!positiveFinite(radius) || !std::isfinite(halfHeight) || halfHeight < 0.f) {
        return nullptr;
    }
    return std::make_shared<CapsuleShape3D>(halfHeight, radius);
}

ShapeRef3D CylinderShape(f32 halfHeight, f32 radius) {
    if (!positiveFinite(radius) || !positiveFinite(halfHeight)) {
        return nullptr;
    }
    return std::make_shared<CylinderShape3D>(halfHeight, radius);
}

ShapeRef3D PlaneShape(Vec3 normal, f32 offset) {
    if (!isFinite(normal) || !std::isfinite(offset) || lengthSquared(normal) < 1.0e-12f) {
        return nullptr;
    }
    return std::make_shared<PlaneShape3D>(normalize(normal), offset);
}

Result<ShapeRef3D> ConvexHullShape(std::span<const Vec3> points) {
    if (points.size() > ConvexHullShape3D::kMaxHullPoints) {
        return makeError(ErrorCode::InvalidArgument, "too many convex hull points");
    }
    auto poly = detail::buildConvexHull(points);
    if (!poly) {
        return std::unexpected(poly.error());
    }
    return ShapeRef3D(std::make_shared<ConvexHullShape3D>(std::move(*poly)));
}

Result<ShapeRef3D> TriangleMeshShape(std::span<const Vec3> vertices, std::span<const u32> indices) {
    if (indices.empty() || indices.size() % 3 != 0) {
        return makeError(ErrorCode::InvalidArgument, "triangle mesh index count must be a positive multiple of 3");
    }
    for (const Vec3& v : vertices) {
        if (!isFinite(v)) {
            return makeError(ErrorCode::InvalidArgument, "triangle mesh vertex is not finite");
        }
    }
    std::vector<u32> kept;
    kept.reserve(indices.size());
    for (usize t = 0; t < indices.size(); t += 3) {
        const u32 a = indices[t], b = indices[t + 1], c = indices[t + 2];
        if (a >= vertices.size() || b >= vertices.size() || c >= vertices.size()) {
            return makeError(ErrorCode::InvalidArgument, "triangle mesh index out of range");
        }
        // 넓이가 0 인 삼각형은 버린다 (법선이 없다)
        if (lengthSquared(cross(vertices[b] - vertices[a], vertices[c] - vertices[a])) <= 1.0e-20f) {
            continue;
        }
        kept.insert(kept.end(), {a, b, c});
    }
    if (kept.empty()) {
        return makeError(ErrorCode::InvalidArgument, "triangle mesh has only degenerate triangles");
    }
    return ShapeRef3D(std::make_shared<TriangleMeshShape3D>(std::vector<Vec3>(vertices.begin(), vertices.end()),
                                                            std::move(kept)));
}

Result<ShapeRef3D> HeightFieldShape(u32 columns, u32 rows, std::span<const f32> heights, Vec3 scale) {
    if (columns < 2 || rows < 2 || heights.size() != static_cast<usize>(columns) * rows) {
        return makeError(ErrorCode::InvalidArgument, "height field needs columns, rows >= 2 and rows*columns heights");
    }
    if (!positiveFinite(scale.x) || !std::isfinite(scale.y) || !positiveFinite(scale.z)) {
        return makeError(ErrorCode::InvalidArgument, "height field scale must be finite (x, z > 0)");
    }
    for (f32 h : heights) {
        if (!std::isfinite(h)) {
            return makeError(ErrorCode::InvalidArgument, "height field sample is not finite");
        }
    }
    return ShapeRef3D(std::make_shared<HeightFieldShape3D>(columns, rows, std::vector<f32>(heights.begin(), heights.end()),
                                                           scale));
}

Result<ShapeRef3D> CompoundShape(std::span<const CompoundChild3D> children) {
    if (children.empty()) {
        return makeError(ErrorCode::InvalidArgument, "compound shape needs at least one child");
    }
    for (const auto& c : children) {
        if (!c.shape) {
            return makeError(ErrorCode::InvalidArgument, "compound child shape is null");
        }
        if (c.shape->type() == ShapeType3D::Compound || c.shape->type() == ShapeType3D::Plane) {
            return makeError(ErrorCode::InvalidArgument, "compound child cannot be a compound or plane shape");
        }
        if (!isFinite(c.localTransform.position) || !isFinite(c.localTransform.rotation)) {
            return makeError(ErrorCode::InvalidArgument, "compound child transform is not finite");
        }
    }
    std::vector<CompoundChild3D> v(children.begin(), children.end());
    for (auto& c : v) {
        c.localTransform.rotation = normalize(c.localTransform.rotation);
    }
    return ShapeRef3D(std::make_shared<CompoundShape3D>(std::move(v)));
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
