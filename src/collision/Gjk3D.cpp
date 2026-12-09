// GJK (존슨 부분 알고리즘 대신 Ericson 의 최근접점 영역 판정) · EPA · 보수적 전진.

#include "collision/Gjk3D.hpp"

#include <algorithm>
#include <cmath>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail {

// ---------------------------------------------------------------- 지지 함수
Vec3 Convex3::supportLocal(Vec3 d) const noexcept {
    switch (kind) {
    case Kind::Point:
        return v0;
    case Kind::Segment:
        return dot(d, v1 - v0) > 0.f ? v1 : v0;
    case Kind::Box:
        return {d.x >= 0.f ? v0.x : -v0.x, d.y >= 0.f ? v0.y : -v0.y, d.z >= 0.f ? v0.z : -v0.z};
    case Kind::Cylinder: {
        const f32 s = std::sqrt(d.x * d.x + d.z * d.z);
        const f32 y = d.y >= 0.f ? halfHeight : -halfHeight;
        if (s > 1.0e-9f) {
            return {cylRadius * d.x / s, y, cylRadius * d.z / s};
        }
        return {0.f, y, 0.f};
    }
    case Kind::Polyhedron: {
        const auto& vs = poly->vertices;
        usize best = 0;
        f32 bestDot = dot(vs[0], d);
        for (usize i = 1; i < vs.size(); ++i) {
            const f32 p = dot(vs[i], d);
            if (p > bestDot) {
                bestDot = p;
                best = i;
            }
        }
        return vs[best];
    }
    case Kind::Triangle: {
        const f32 a = dot(v0, d), b = dot(v1, d), c = dot(v2, d);
        if (a >= b && a >= c) {
            return v0;
        }
        return b >= c ? v1 : v2;
    }
    }
    return v0;
}

Vec3 Convex3::centerWorld() const noexcept {
    switch (kind) {
    case Kind::Point:
        return xf.apply(v0);
    case Kind::Segment:
        return xf.apply((v0 + v1) * 0.5f);
    case Kind::Triangle:
        return xf.apply((v0 + v1 + v2) / 3.f);
    case Kind::Polyhedron:
        return xf.apply(poly->centroid);
    default:
        return xf.position;
    }
}

Convex3 makeConvex(const Shape3D& shape, const Transform3& xf) noexcept {
    Convex3 c;
    c.xf = xf;
    switch (shape.type()) {
    case ShapeType3D::Sphere:
        c.kind = Convex3::Kind::Point;
        c.radius = static_cast<const SphereShape3D&>(shape).radius();
        break;
    case ShapeType3D::Capsule: {
        const auto& cap = static_cast<const CapsuleShape3D&>(shape);
        c.kind = Convex3::Kind::Segment;
        c.v0 = {0.f, -cap.halfHeight(), 0.f};
        c.v1 = {0.f, cap.halfHeight(), 0.f};
        c.radius = cap.radius();
        break;
    }
    case ShapeType3D::Box: {
        const auto& box = static_cast<const BoxShape3D&>(shape);
        c.kind = Convex3::Kind::Box;
        c.v0 = box.halfExtents();
        c.poly = &box.polyhedron();
        break;
    }
    case ShapeType3D::Cylinder: {
        const auto& cyl = static_cast<const CylinderShape3D&>(shape);
        c.kind = Convex3::Kind::Cylinder;
        c.halfHeight = cyl.halfHeight();
        c.cylRadius = cyl.radius();
        break;
    }
    case ShapeType3D::ConvexHull:
        c.kind = Convex3::Kind::Polyhedron;
        c.poly = &static_cast<const ConvexHullShape3D&>(shape).polyhedron();
        break;
    default:
        break;
    }
    return c;
}

Convex3 makeTriangle(Vec3 a, Vec3 b, Vec3 c, const Transform3& xf) noexcept {
    Convex3 t;
    t.kind = Convex3::Kind::Triangle;
    t.v0 = a;
    t.v1 = b;
    t.v2 = c;
    t.xf = xf;
    return t;
}

Convex3 makePoint(Vec3 p) noexcept {
    Convex3 c;
    c.kind = Convex3::Kind::Point;
    c.xf.position = p;
    return c;
}

namespace {

struct SVert {
    Vec3 a, b, w;
};

SVert supportPair(const Convex3& A, const Convex3& B, Vec3 d) {
    const Vec3 a = A.support(d);
    const Vec3 b = B.support(-d);
    return {a, b, a - b};
}

// 원점에 가장 가까운 삼각형 위의 점 (무게중심 좌표)
void closestOnTriangle(Vec3 a, Vec3 b, Vec3 c, f32 bary[3]) {
    const Vec3 ab = b - a, ac = c - a, ap = -a;
    const f32 d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0.f && d2 <= 0.f) {
        bary[0] = 1.f, bary[1] = 0.f, bary[2] = 0.f;
        return;
    }
    const Vec3 bp = -b;
    const f32 d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0.f && d4 <= d3) {
        bary[0] = 0.f, bary[1] = 1.f, bary[2] = 0.f;
        return;
    }
    const f32 vc = d1 * d4 - d3 * d2;
    if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f) {
        const f32 v = d1 / (d1 - d3);
        bary[0] = 1.f - v, bary[1] = v, bary[2] = 0.f;
        return;
    }
    const Vec3 cp = -c;
    const f32 d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0.f && d5 <= d6) {
        bary[0] = 0.f, bary[1] = 0.f, bary[2] = 1.f;
        return;
    }
    const f32 vb = d5 * d2 - d1 * d6;
    if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f) {
        const f32 w = d2 / (d2 - d6);
        bary[0] = 1.f - w, bary[1] = 0.f, bary[2] = w;
        return;
    }
    const f32 va = d3 * d6 - d5 * d4;
    if (va <= 0.f && (d4 - d3) >= 0.f && (d5 - d6) >= 0.f) {
        const f32 w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        bary[0] = 0.f, bary[1] = 1.f - w, bary[2] = w;
        return;
    }
    const f32 sum = va + vb + vc;
    if (std::fabs(sum) < 1.0e-30f) {
        // 퇴화 (일직선) — 가장 긴 변으로
        bary[0] = 1.f, bary[1] = 0.f, bary[2] = 0.f;
        return;
    }
    const f32 denom = 1.f / sum;
    const f32 v = vb * denom;
    const f32 w = vc * denom;
    bary[0] = 1.f - v - w, bary[1] = v, bary[2] = w;
}

// 단체에서 원점에 가장 가까운 점 v 를 구하고 단체를 그 점을 이루는 정점으로 줄인다. 원점을 품으면 true
bool reduceSimplex(SVert* s, int& n, f32* lambda, Vec3& v) {
    if (n == 1) {
        lambda[0] = 1.f;
        v = s[0].w;
        return false;
    }
    if (n == 2) {
        const Vec3 d = s[1].w - s[0].w;
        const f32 dd = dot(d, d);
        f32 t = dd > 0.f ? -dot(s[0].w, d) / dd : 0.f;
        if (t <= 0.f) {
            n = 1;
            lambda[0] = 1.f;
            v = s[0].w;
        } else if (t >= 1.f) {
            s[0] = s[1];
            n = 1;
            lambda[0] = 1.f;
            v = s[0].w;
        } else {
            lambda[0] = 1.f - t;
            lambda[1] = t;
            v = s[0].w * lambda[0] + s[1].w * lambda[1];
        }
        return false;
    }
    if (n == 3) {
        f32 b[3];
        closestOnTriangle(s[0].w, s[1].w, s[2].w, b);
        SVert keep[3];
        int k = 0;
        for (int i = 0; i < 3; ++i) {
            if (b[i] > 0.f) {
                keep[k] = s[i];
                lambda[k] = b[i];
                ++k;
            }
        }
        v = {};
        for (int i = 0; i < k; ++i) {
            s[i] = keep[i];
            v += s[i].w * lambda[i];
        }
        n = k;
        return false;
    }
    // n == 4: 사면체
    static constexpr int faces[4][4] = {{0, 1, 2, 3}, {0, 3, 1, 2}, {0, 2, 3, 1}, {1, 3, 2, 0}};
    f32 bestD2 = kMaxFloat;
    int bestFace = -1;
    f32 bestBary[3]{};
    Vec3 bestV{};
    for (const auto& f : faces) {
        const Vec3 a = s[f[0]].w, b = s[f[1]].w, c = s[f[2]].w, d = s[f[3]].w;
        const Vec3 nrm = cross(b - a, c - a);
        const f32 sideO = dot(nrm, -a);
        const f32 sideD = dot(nrm, d - a);
        const bool degenerate = std::fabs(sideD) <= 1.0e-12f * std::max(1.f, lengthSquared(nrm));
        if (!degenerate && sideO * sideD >= 0.f) {
            continue; // 원점이 이 면의 안쪽
        }
        f32 bb[3];
        closestOnTriangle(a, b, c, bb);
        const Vec3 p = a * bb[0] + b * bb[1] + c * bb[2];
        const f32 d2 = dot(p, p);
        if (d2 < bestD2) {
            bestD2 = d2;
            bestFace = static_cast<int>(&f - faces);
            bestBary[0] = bb[0], bestBary[1] = bb[1], bestBary[2] = bb[2];
            bestV = p;
        }
    }
    if (bestFace < 0) {
        return true; // 원점이 사면체 안
    }
    const auto& f = faces[bestFace];
    SVert keep[3];
    int k = 0;
    for (int i = 0; i < 3; ++i) {
        if (bestBary[i] > 0.f) {
            keep[k] = s[f[i]];
            lambda[k] = bestBary[i];
            ++k;
        }
    }
    for (int i = 0; i < k; ++i) {
        s[i] = keep[i];
    }
    n = k;
    v = bestV;
    return false;
}

} // namespace

GjkResult gjkDistance(const Convex3& A, const Convex3& B) noexcept {
    GjkResult r;
    SVert s[4];
    int n = 0;
    f32 lambda[4] = {1.f, 0.f, 0.f, 0.f};
    Vec3 d = B.centerWorld() - A.centerWorld();
    if (lengthSquared(d) < 1.0e-12f) {
        d = {1.f, 0.f, 0.f};
    }
    // w = a − b 의 지지점: −d 방향 (B 쪽으로 가는 방향의 반대 — 원점으로 향하는 쪽)
    s[n++] = supportPair(A, B, -d);
    Vec3 v{};
    f32 prev = kMaxFloat;
    for (int iter = 0; iter < 64; ++iter) {
        if (reduceSimplex(s, n, lambda, v)) {
            r.overlap = true;
            break;
        }
        const f32 vv = dot(v, v);
        if (vv < 1.0e-12f) {
            r.overlap = true;
            break;
        }
        if (vv >= prev) {
            break; // 더 줄지 않는다 — 수치 한계
        }
        prev = vv;
        const SVert w = supportPair(A, B, -v);
        if (vv - dot(v, w.w) <= 1.0e-6f * vv) {
            break; // 수렴
        }
        bool dup = false;
        for (int i = 0; i < n; ++i) {
            if (lengthSquared(s[i].w - w.w) < 1.0e-14f) {
                dup = true;
            }
        }
        if (dup || n == 4) {
            break;
        }
        s[n++] = w;
    }
    r.simplexCount = n;
    for (int i = 0; i < n; ++i) {
        r.simplexA[i] = s[i].a;
        r.simplexB[i] = s[i].b;
    }
    if (r.overlap) {
        r.distance = 0.f;
        Vec3 pa{}, pb{};
        // 겹칠 때 점은 의미가 약하다 — 단체 평균
        for (int i = 0; i < n; ++i) {
            pa += s[i].a;
            pb += s[i].b;
        }
        r.pointA = pa / static_cast<f32>(std::max(n, 1));
        r.pointB = pb / static_cast<f32>(std::max(n, 1));
        return r;
    }
    Vec3 pa{}, pb{};
    for (int i = 0; i < n; ++i) {
        pa += s[i].a * lambda[i];
        pb += s[i].b * lambda[i];
    }
    r.pointA = pa;
    r.pointB = pb;
    r.distance = std::sqrt(dot(v, v));
    return r;
}

// ---------------------------------------------------------------- EPA
namespace {

struct EpaFace {
    int i[3];
    Vec3 n;
    f32 d;
    bool alive;
};

bool makeFace(const std::vector<SVert>& vs, int a, int b, int c, EpaFace& f) {
    const Vec3 nrm = cross(vs[b].w - vs[a].w, vs[c].w - vs[a].w);
    const f32 len = length(nrm);
    if (len < 1.0e-12f) {
        return false;
    }
    f.i[0] = a, f.i[1] = b, f.i[2] = c;
    f.n = nrm / len;
    f.d = dot(f.n, vs[a].w);
    f.alive = true;
    return true;
}

void barycentric(Vec3 p, Vec3 a, Vec3 b, Vec3 c, f32 out[3]) {
    const Vec3 v0 = b - a, v1 = c - a, v2 = p - a;
    const f32 d00 = dot(v0, v0), d01 = dot(v0, v1), d11 = dot(v1, v1), d20 = dot(v2, v0), d21 = dot(v2, v1);
    const f32 den = d00 * d11 - d01 * d01;
    if (std::fabs(den) < 1.0e-30f) {
        out[0] = 1.f, out[1] = 0.f, out[2] = 0.f;
        return;
    }
    const f32 v = (d11 * d20 - d01 * d21) / den;
    const f32 w = (d00 * d21 - d01 * d20) / den;
    out[0] = 1.f - v - w, out[1] = v, out[2] = w;
}

} // namespace

PenetrationResult epaPenetration(const Convex3& A, const Convex3& B, const GjkResult& gjk) noexcept {
    PenetrationResult res;
    std::vector<SVert> vs;
    vs.reserve(64);
    for (int i = 0; i < gjk.simplexCount; ++i) {
        vs.push_back({gjk.simplexA[i], gjk.simplexB[i], gjk.simplexA[i] - gjk.simplexB[i]});
    }
    if (vs.empty()) {
        vs.push_back(supportPair(A, B, {1.f, 0.f, 0.f}));
    }
    const Vec3 axes[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    // 사면체로 키운다
    if (vs.size() == 1) {
        for (const Vec3& ax : axes) {
            const SVert w = supportPair(A, B, ax);
            if (lengthSquared(w.w - vs[0].w) > 1.0e-10f) {
                vs.push_back(w);
                break;
            }
        }
    }
    if (vs.size() == 2) {
        const Vec3 d = vs[1].w - vs[0].w;
        Vec3 t1, t2;
        orthonormalBasis(normalize(d), t1, t2);
        const Vec3 dirs[4] = {t1, -t1, t2, -t2};
        f32 best = 0.f;
        SVert pick{};
        for (const Vec3& dir : dirs) {
            const SVert w = supportPair(A, B, dir);
            const Vec3 off = w.w - vs[0].w;
            const f32 dist = lengthSquared(cross(off, normalize(d)));
            if (dist > best) {
                best = dist;
                pick = w;
            }
        }
        if (best > 1.0e-10f) {
            vs.push_back(pick);
        }
    }
    if (vs.size() == 3) {
        const Vec3 n = normalize(cross(vs[1].w - vs[0].w, vs[2].w - vs[0].w));
        const SVert p = supportPair(A, B, n);
        const SVert q = supportPair(A, B, -n);
        const f32 dp = std::fabs(dot(n, p.w - vs[0].w));
        const f32 dq = std::fabs(dot(n, q.w - vs[0].w));
        if (std::max(dp, dq) > 1.0e-7f) {
            vs.push_back(dp >= dq ? p : q);
        }
    }
    if (vs.size() < 4) {
        return res;
    }
    vs.resize(4);
    const Vec3 inner = (vs[0].w + vs[1].w + vs[2].w + vs[3].w) * 0.25f;
    std::vector<EpaFace> faces;
    faces.reserve(128);
    const int tet[4][3] = {{0, 1, 2}, {0, 3, 1}, {0, 2, 3}, {1, 3, 2}};
    for (const auto& t : tet) {
        EpaFace f;
        if (!makeFace(vs, t[0], t[1], t[2], f)) {
            return res;
        }
        if (dot(f.n, inner) - f.d > 0.f) {
            if (!makeFace(vs, t[0], t[2], t[1], f)) {
                return res;
            }
        }
        faces.push_back(f);
    }

    std::vector<std::pair<int, int>> edges;
    EpaFace best{};
    for (int iter = 0; iter < 64; ++iter) {
        int bi = -1;
        for (usize i = 0; i < faces.size(); ++i) {
            if (faces[i].alive && (bi < 0 || faces[i].d < faces[static_cast<usize>(bi)].d)) {
                bi = static_cast<int>(i);
            }
        }
        if (bi < 0) {
            return res;
        }
        best = faces[static_cast<usize>(bi)];
        const SVert w = supportPair(A, B, best.n);
        const f32 gain = dot(w.w, best.n) - best.d;
        if (gain < 1.0e-5f + 1.0e-4f * std::fabs(best.d) || vs.size() >= 128) {
            break;
        }
        const int wi = static_cast<int>(vs.size());
        vs.push_back(w);
        edges.clear();
        for (auto& f : faces) {
            if (f.alive && dot(f.n, w.w) - f.d > 1.0e-7f) {
                f.alive = false;
                for (int k = 0; k < 3; ++k) {
                    edges.emplace_back(f.i[k], f.i[(k + 1) % 3]);
                }
            }
        }
        bool ok = true;
        for (const auto& e : edges) {
            if (std::find(edges.begin(), edges.end(), std::make_pair(e.second, e.first)) != edges.end()) {
                continue;
            }
            EpaFace f;
            if (makeFace(vs, e.first, e.second, wi, f)) {
                faces.push_back(f);
            } else {
                ok = false;
            }
        }
        std::erase_if(faces, [](const EpaFace& f) { return !f.alive; });
        if (!ok || faces.empty()) {
            break;
        }
    }
    res.valid = true;
    res.normal = best.n;
    res.depth = std::max(0.f, best.d);
    f32 bc[3];
    barycentric(best.n * best.d, vs[static_cast<usize>(best.i[0])].w, vs[static_cast<usize>(best.i[1])].w,
                vs[static_cast<usize>(best.i[2])].w, bc);
    res.pointA = vs[static_cast<usize>(best.i[0])].a * bc[0] + vs[static_cast<usize>(best.i[1])].a * bc[1] +
                 vs[static_cast<usize>(best.i[2])].a * bc[2];
    res.pointB = vs[static_cast<usize>(best.i[0])].b * bc[0] + vs[static_cast<usize>(best.i[1])].b * bc[1] +
                 vs[static_cast<usize>(best.i[2])].b * bc[2];
    return res;
}

ConvexDistance convexDistance(const Convex3& A, const Convex3& B) noexcept {
    ConvexDistance out;
    const GjkResult g = gjkDistance(A, B);
    if (!g.overlap && g.distance > 1.0e-6f) {
        const Vec3 n = (g.pointB - g.pointA) / g.distance;
        out.valid = true;
        out.normal = n;
        out.separation = g.distance - A.radius - B.radius;
        out.pointA = g.pointA + n * A.radius;
        out.pointB = g.pointB - n * B.radius;
        return out;
    }
    const PenetrationResult p = epaPenetration(A, B, g);
    if (!p.valid) {
        // 핵심이 평평하게 맞닿은 퇴화 (점 · 선분 · 삼각형끼리) — 중심 방향을 법선으로
        Vec3 n = B.centerWorld() - A.centerWorld();
        if (lengthSquared(n) < 1.0e-12f) {
            n = {0.f, 1.f, 0.f};
        }
        n = normalize(n);
        if (A.kind == Convex3::Kind::Triangle || B.kind == Convex3::Kind::Triangle) {
            const Convex3& T = A.kind == Convex3::Kind::Triangle ? A : B;
            Vec3 tn = T.xf.rotateVec(normalize(cross(T.v1 - T.v0, T.v2 - T.v0)));
            if (dot(tn, n) < 0.f) {
                tn = -tn;
            }
            n = tn;
        }
        out.valid = true;
        out.normal = n;
        out.separation = -A.radius - B.radius;
        out.pointA = g.pointA + n * A.radius;
        out.pointB = g.pointB - n * B.radius;
        return out;
    }
    out.valid = true;
    out.normal = p.normal;
    out.separation = -p.depth - A.radius - B.radius;
    out.pointA = p.pointA + p.normal * A.radius;
    out.pointB = p.pointB - p.normal * B.radius;
    return out;
}

CastResult castConvex(const Convex3& A, Vec3 delta, const Convex3& B, f32 tolerance) noexcept {
    CastResult r;
    Convex3 moving = A;
    f32 t = 0.f;
    for (int iter = 0; iter < 40; ++iter) {
        moving.xf.position = A.xf.position + delta * t;
        const ConvexDistance cd = convexDistance(moving, B);
        if (!cd.valid) {
            return r;
        }
        if (cd.separation <= tolerance) {
            r.hit = true;
            r.initialOverlap = iter == 0 && cd.separation < 0.f;
            r.t = t;
            r.normal = cd.normal;
            r.point = cd.pointB;
            return r;
        }
        const f32 vn = dot(delta, cd.normal);
        if (vn <= 1.0e-9f) {
            return r; // 멀어진다
        }
        t += (cd.separation - tolerance * 0.5f) / vn;
        if (t > 1.f) {
            return r;
        }
    }
    return r;
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail
