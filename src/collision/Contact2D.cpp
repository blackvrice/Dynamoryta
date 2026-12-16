// 내부 전용: 2D 협역 충돌 검출(Narrow Phase) — 해석식 + SAT + 선분 클리핑.

#include "collision/Contact2D.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail {

namespace {

struct Poly2View {
    Vec2 verts[ConvexPolygonShape2D::kMaxPolygonVertices]{};
    Vec2 normals[ConvexPolygonShape2D::kMaxPolygonVertices]{};
    u32 count = 0;
};

void buildBoxPolyWorld(const BoxShape2D& box, const Transform2& xf, Poly2View& out) noexcept {
    const Vec2 h = box.halfExtents();
    const Vec2 localV[4] = {{-h.x, -h.y}, {h.x, -h.y}, {h.x, h.y}, {-h.x, h.y}};
    const Vec2 localN[4] = {{0.f, -1.f}, {1.f, 0.f}, {0.f, 1.f}, {-1.f, 0.f}};
    out.count = 4;
    for (u32 i = 0; i < 4; ++i) {
        out.verts[i] = xf.apply(localV[i]);
        out.normals[i] = xf.rotation.apply(localN[i]);
    }
}

void buildConvexPolyWorld(const ConvexPolygonShape2D& poly, const Transform2& xf, Poly2View& out) noexcept {
    const auto v = poly.vertices();
    const auto n = poly.normals();
    out.count = static_cast<u32>(v.size());
    for (u32 i = 0; i < out.count; ++i) {
        out.verts[i] = xf.apply(v[i]);
        out.normals[i] = xf.rotation.apply(n[i]);
    }
}

Vec2 closestPointOnSegment(Vec2 p, Vec2 a, Vec2 b) noexcept {
    const Vec2 ab = b - a;
    const f32 lenSq = lengthSquared(ab);
    if (lenSq <= 1.0e-12f) {
        return a;
    }
    const f32 t = std::clamp(dot(p - a, ab) / lenSq, 0.f, 1.f);
    return a + ab * t;
}

void closestSegmentSegment2D(Vec2 p1, Vec2 q1, Vec2 p2, Vec2 q2, Vec2& c1, Vec2& c2) noexcept {
    const Vec2 d1 = q1 - p1;
    const Vec2 d2 = q2 - p2;
    const Vec2 r = p1 - p2;
    const f32 a = dot(d1, d1);
    const f32 e = dot(d2, d2);
    const f32 f = dot(d2, r);
    f32 s = 0.f;
    f32 t = 0.f;
    if (a <= 1.0e-12f && e <= 1.0e-12f) {
        c1 = p1;
        c2 = p2;
        return;
    }
    if (a <= 1.0e-12f) {
        t = std::clamp(f / e, 0.f, 1.f);
    } else {
        const f32 c = dot(d1, r);
        if (e <= 1.0e-12f) {
            s = std::clamp(-c / a, 0.f, 1.f);
        } else {
            const f32 b = dot(d1, d2);
            const f32 denom = a * e - b * b;
            if (denom > 1.0e-12f) {
                s = std::clamp((b * f - c * e) / denom, 0.f, 1.f);
            } else {
                s = 0.f;
            }
            t = (b * s + f) / e;
            if (t < 0.f) {
                t = 0.f;
                s = std::clamp(-c / a, 0.f, 1.f);
            } else if (t > 1.f) {
                t = 1.f;
                s = std::clamp((b - c) / a, 0.f, 1.f);
            }
        }
    }
    c1 = p1 + d1 * s;
    c2 = p2 + d2 * t;
}

bool collideCircleCircle(Vec2 cA, f32 rA, Vec2 cB, f32 rB, f32 speculative, Manifold2& out) noexcept {
    const Vec2 d = cB - cA;
    const f32 distSq = lengthSquared(d);
    const f32 sumR = rA + rB;
    const f32 maxDist = sumR + speculative;
    if (distSq > maxDist * maxDist) {
        return false;
    }
    const f32 dist = std::sqrt(distSq);
    const Vec2 n = dist > 1.0e-6f ? (d / dist) : Vec2{1.f, 0.f};
    out.normal = n;
    out.count = 1;
    out.points[0].pointA = cA + n * rA;
    out.points[0].pointB = cB - n * rB;
    out.points[0].separation = dist - sumR;
    out.points[0].feature = 0;
    return true;
}

// 원(중심 c, 반지름 r) vs 볼록 다각형(월드) — normal 은 Circle(A) → Poly(B)
bool collideCirclePoly(Vec2 c, f32 r, const Poly2View& poly, f32 speculative, Manifold2& out) noexcept {
    // 1) 각 변에 대한 부호 거리 검사
    f32 maxSep = -kMaxFloat;
    u32 bestEdge = 0;
    for (u32 i = 0; i < poly.count; ++i) {
        const f32 sep = dot(poly.normals[i], c - poly.verts[i]);
        if (sep > r + speculative) {
            return false;
        }
        if (sep > maxSep) {
            maxSep = sep;
            bestEdge = i;
        }
    }

    const Vec2 v1 = poly.verts[bestEdge];
    const Vec2 v2 = poly.verts[(bestEdge + 1) % poly.count];
    if (maxSep <= 0.f) {
        // 원 중심이 다각형 내부
        const Vec2 n = -poly.normals[bestEdge]; // Circle → Poly
        out.normal = n;
        out.count = 1;
        out.points[0].pointA = c + n * r;
        out.points[0].pointB = c - poly.normals[bestEdge] * maxSep;
        out.points[0].separation = maxSep - r;
        out.points[0].feature = bestEdge;
        return true;
    }

    // 원 중심이 다각형 외부: 가장 가까운 점(변 또는 꼭짓점) 탐색
    const Vec2 closest = closestPointOnSegment(c, v1, v2);
    const Vec2 diff = closest - c; // Circle → Poly
    const f32 distSq = lengthSquared(diff);
    const f32 maxD = r + speculative;
    if (distSq > maxD * maxD) {
        return false;
    }
    const f32 dist = std::sqrt(distSq);
    const Vec2 n = dist > 1.0e-6f ? (diff / dist) : -poly.normals[bestEdge];
    out.normal = n;
    out.count = 1;
    out.points[0].pointA = c + n * r;
    out.points[0].pointB = closest;
    out.points[0].separation = dist - r;
    out.points[0].feature = bestEdge;
    return true;
}

struct ClipVertex2 {
    Vec2 v{};
    u32 id = 0;
};

int clipSegmentToLine(const ClipVertex2 in[2], ClipVertex2 out[2], Vec2 normal, f32 offset, u32 clipEdge) noexcept {
    int count = 0;
    const f32 d0 = dot(normal, in[0].v) - offset;
    const f32 d1 = dot(normal, in[1].v) - offset;
    if (d0 <= 0.f) {
        out[count++] = in[0];
    }
    if (d1 <= 0.f) {
        out[count++] = in[1];
    }
    if (d0 * d1 < 0.f && count < 2) {
        const f32 alpha = d0 / (d0 - d1);
        out[count].v = in[0].v + (in[1].v - in[0].v) * alpha;
        out[count].id = (in[0].id & 0xFFFFu) | (clipEdge << 16);
        ++count;
    }
    return count;
}

f32 findMaxSeparationPoly(const Poly2View& a, const Poly2View& b, u32& outEdge) noexcept {
    f32 bestSep = -kMaxFloat;
    u32 bestIdx = 0;
    for (u32 i = 0; i < a.count; ++i) {
        const Vec2 n = a.normals[i];
        const Vec2 va = a.verts[i];
        f32 minProj = kMaxFloat;
        for (u32 j = 0; j < b.count; ++j) {
            const f32 p = dot(n, b.verts[j] - va);
            if (p < minProj) {
                minProj = p;
            }
        }
        if (minProj > bestSep) {
            bestSep = minProj;
            bestIdx = i;
        }
    }
    outEdge = bestIdx;
    return bestSep;
}

// 볼록 다각형 vs 볼록 다각형 (SAT + Sutherland-Hodgman 클리핑, 최대 2점)
bool collidePolyPoly(const Poly2View& a, const Poly2View& b, f32 speculative, Manifold2& out) noexcept {
    u32 edgeA = 0;
    const f32 sepA = findMaxSeparationPoly(a, b, edgeA);
    if (sepA > speculative) {
        return false;
    }
    u32 edgeB = 0;
    const f32 sepB = findMaxSeparationPoly(b, a, edgeB);
    if (sepB > speculative) {
        return false;
    }

    bool flip = false;
    const Poly2View* ref = &a;
    const Poly2View* inc = &b;
    u32 refEdge = edgeA;
    // 프레임 간 플리핑 방지를 위한 약간의 히스테리시스
    if (sepB > sepA + 0.002f) {
        flip = true;
        ref = &b;
        inc = &a;
        refEdge = edgeB;
    }

    const Vec2 refNormal = ref->normals[refEdge];
    const Vec2 v1 = ref->verts[refEdge];
    const Vec2 v2 = ref->verts[(refEdge + 1) % ref->count];

    // 입사 변(가장 반평행한 법선을 가진 변) 선택
    u32 incEdge = 0;
    f32 minDot = kMaxFloat;
    for (u32 i = 0; i < inc->count; ++i) {
        const f32 d = dot(refNormal, inc->normals[i]);
        if (d < minDot) {
            minDot = d;
            incEdge = i;
        }
    }

    ClipVertex2 incident[2] = {
        {inc->verts[incEdge], (refEdge << 8) | incEdge},
        {inc->verts[(incEdge + 1) % inc->count], (refEdge << 8) | ((incEdge + 1) % inc->count)},
    };

    // 기준 변 양옆 평면으로 클리핑
    const Vec2 sideNormal = normalize(v2 - v1);
    const f32 sideOffset1 = -dot(sideNormal, v1);
    const f32 sideOffset2 = dot(sideNormal, v2);
    const f32 frontOffset = dot(refNormal, v1);

    ClipVertex2 clip1[2];
    if (clipSegmentToLine(incident, clip1, -sideNormal, sideOffset1, 1) < 2) {
        return false;
    }
    ClipVertex2 clip2[2];
    if (clipSegmentToLine(clip1, clip2, sideNormal, sideOffset2, 2) < 2) {
        return false;
    }

    out.normal = flip ? -refNormal : refNormal; // 항상 A → B
    out.count = 0;
    for (int i = 0; i < 2; ++i) {
        const f32 sep = dot(refNormal, clip2[i].v) - frontOffset;
        if (sep <= speculative) {
            ContactPoint2Local& cp = out.points[out.count++];
            cp.separation = sep;
            cp.feature = clip2[i].id;
            const Vec2 onRef = clip2[i].v - refNormal * sep;
            if (!flip) {
                cp.pointA = onRef;
                cp.pointB = clip2[i].v;
            } else {
                cp.pointA = clip2[i].v;
                cp.pointB = onRef;
            }
        }
    }
    return out.count > 0;
}

bool collideCapsuleCircle(const CapsuleShape2D& cap, const Transform2& xfCap, Vec2 c, f32 r, f32 speculative,
                          Manifold2& out) noexcept {
    const Vec2 a = xfCap.apply({0.f, -cap.halfHeight()});
    const Vec2 b = xfCap.apply({0.f, cap.halfHeight()});
    const Vec2 closest = closestPointOnSegment(c, a, b);
    return collideCircleCircle(closest, cap.radius(), c, r, speculative, out);
}

bool collideCapsuleCapsule(const CapsuleShape2D& capA, const Transform2& xfA, const CapsuleShape2D& capB,
                           const Transform2& xfB, f32 speculative, Manifold2& out) noexcept {
    const Vec2 a0 = xfA.apply({0.f, -capA.halfHeight()});
    const Vec2 a1 = xfA.apply({0.f, capA.halfHeight()});
    const Vec2 b0 = xfB.apply({0.f, -capB.halfHeight()});
    const Vec2 b1 = xfB.apply({0.f, capB.halfHeight()});
    Vec2 c1{}, c2{};
    closestSegmentSegment2D(a0, a1, b0, b1, c1, c2);
    return collideCircleCircle(c1, capA.radius(), c2, capB.radius(), speculative, out);
}

bool collideCapsulePoly(const CapsuleShape2D& cap, const Transform2& xfCap, const Poly2View& poly, f32 speculative,
                        Manifold2& out) noexcept {
    const Vec2 p0 = xfCap.apply({0.f, -cap.halfHeight()});
    const Vec2 p1 = xfCap.apply({0.f, cap.halfHeight()});
    // 두 끝점 중 다각형에 더 가까운 점 + 변에 대한 최근접점 비교
    const Vec2 mid = (p0 + p1) * 0.5f;
    // 선분과 다각형의 최근접점 근사: 끝점 2개 및 각 다각형 변에 대한 선분-선분 최근접점 검사
    Vec2 bestOnCap = p0;
    f32 bestDistSq = kMaxFloat;
    auto evalPoint = [&](Vec2 pt) {
        // 다각형 최근접점
        bool inside = true;
        f32 minEdgeSq = kMaxFloat;
        for (u32 i = 0; i < poly.count; ++i) {
            if (dot(poly.normals[i], pt - poly.verts[i]) > 0.f) {
                inside = false;
            }
            const Vec2 cp = closestPointOnSegment(pt, poly.verts[i], poly.verts[(i + 1) % poly.count]);
            const f32 d2 = lengthSquared(pt - cp);
            if (d2 < minEdgeSq) {
                minEdgeSq = d2;
            }
        }
        const f32 score = inside ? -minEdgeSq : minEdgeSq;
        if (score < bestDistSq) {
            bestDistSq = score;
            bestOnCap = pt;
        }
    };
    evalPoint(p0);
    evalPoint(p1);
    evalPoint(mid);
    for (u32 i = 0; i < poly.count; ++i) {
        Vec2 c1{}, c2{};
        closestSegmentSegment2D(p0, p1, poly.verts[i], poly.verts[(i + 1) % poly.count], c1, c2);
        evalPoint(c1);
    }
    return collideCirclePoly(bestOnCap, cap.radius(), poly, speculative, out);
}

bool collideSegmentCircle(const SegmentShape2D& seg, const Transform2& xfSeg, Vec2 c, f32 r, f32 speculative,
                          Manifold2& out) noexcept {
    const Vec2 a = xfSeg.apply(seg.a());
    const Vec2 b = xfSeg.apply(seg.b());
    const Vec2 closest = closestPointOnSegment(c, a, b);
    return collideCircleCircle(closest, 0.f, c, r, speculative, out);
}

bool collideSegmentPoly(const SegmentShape2D& seg, const Transform2& xfSeg, const Poly2View& poly, f32 speculative,
                        Manifold2& out) noexcept {
    // 얇은 박스로 근사하지 않고 선분 방향 및 다각형 법선 SAT 수행
    const Vec2 s0 = xfSeg.apply(seg.a());
    const Vec2 s1 = xfSeg.apply(seg.b());
    Vec2 segN = normalize(perpLeft(s1 - s0));
    // 다각형 중심 쪽으로 법선 정렬
    Vec2 polyCenter{};
    for (u32 i = 0; i < poly.count; ++i) {
        polyCenter = polyCenter + poly.verts[i];
    }
    polyCenter = polyCenter / static_cast<f32>(poly.count);
    if (dot(segN, polyCenter - s0) < 0.f) {
        segN = -segN;
    }
    // 선분을 2정점 폴리곤처럼 취급
    Poly2View segPoly{};
    segPoly.count = 2;
    segPoly.verts[0] = s0;
    segPoly.verts[1] = s1;
    segPoly.normals[0] = segN;
    segPoly.normals[1] = -segN;

    // 선분 법선 축 검사
    f32 minProj = kMaxFloat;
    u32 bestV = 0;
    for (u32 i = 0; i < poly.count; ++i) {
        const f32 p = dot(segN, poly.verts[i] - s0);
        if (p < minProj) {
            minProj = p;
            bestV = i;
        }
    }
    if (minProj > speculative) {
        return false;
    }
    // 다각형 법선 축 검사
    u32 edgeP = 0;
    const f32 sepP = findMaxSeparationPoly(poly, segPoly, edgeP);
    if (sepP > speculative) {
        return false;
    }
    if (sepP > minProj) {
        // 다각형 변이 분리축
        const Vec2 n = -poly.normals[edgeP]; // Segment → Poly
        out.normal = n;
        out.count = 0;
        const Vec2 pv = poly.verts[edgeP];
        for (int i = 0; i < 2; ++i) {
            const Vec2 sv = (i == 0) ? s0 : s1;
            const f32 sep = dot(poly.normals[edgeP], sv - pv);
            if (sep <= speculative) {
                ContactPoint2Local& cp = out.points[out.count++];
                cp.pointA = sv;
                cp.pointB = sv - poly.normals[edgeP] * sep;
                cp.separation = sep;
                cp.feature = static_cast<u32>(i);
            }
        }
        return out.count > 0;
    }

    // 선분 법선이 분리축
    out.normal = segN;
    out.count = 1;
    out.points[0].pointB = poly.verts[bestV];
    out.points[0].pointA = closestPointOnSegment(poly.verts[bestV], s0, s1);
    out.points[0].separation = minProj;
    out.points[0].feature = bestV;
    return true;
}

void flipManifold2(Manifold2& m) noexcept {
    m.normal = -m.normal;
    for (u32 i = 0; i < m.count; ++i) {
        std::swap(m.points[i].pointA, m.points[i].pointB);
    }
}

bool toPolyWorld(const Shape2D& shape, const Transform2& xf, Poly2View& out) noexcept {
    if (shape.type() == ShapeType2D::Box) {
        buildBoxPolyWorld(static_cast<const BoxShape2D&>(shape), xf, out);
        return true;
    }
    if (shape.type() == ShapeType2D::ConvexPolygon) {
        buildConvexPolyWorld(static_cast<const ConvexPolygonShape2D&>(shape), xf, out);
        return true;
    }
    return false;
}

} // namespace

bool collideShapes2D(const Shape2D& a, const Transform2& xfA, const Shape2D& b, const Transform2& xfB,
                     f32 speculative, Manifold2& out) noexcept {
    out.count = 0;
    const ShapeType2D ta = a.type();
    const ShapeType2D tb = b.type();

    // Circle - Circle
    if (ta == ShapeType2D::Circle && tb == ShapeType2D::Circle) {
        return collideCircleCircle(xfA.position, static_cast<const CircleShape2D&>(a).radius(), xfB.position,
                                   static_cast<const CircleShape2D&>(b).radius(), speculative, out);
    }

    // Poly - Poly (Box / ConvexPolygon 조합)
    Poly2View pa{}, pb{};
    const bool isPolyA = toPolyWorld(a, xfA, pa);
    const bool isPolyB = toPolyWorld(b, xfB, pb);
    if (isPolyA && isPolyB) {
        return collidePolyPoly(pa, pb, speculative, out);
    }

    // Circle - Poly
    if (ta == ShapeType2D::Circle && isPolyB) {
        return collideCirclePoly(xfA.position, static_cast<const CircleShape2D&>(a).radius(), pb, speculative, out);
    }
    if (isPolyA && tb == ShapeType2D::Circle) {
        if (!collideCirclePoly(xfB.position, static_cast<const CircleShape2D&>(b).radius(), pa, speculative, out)) {
            return false;
        }
        flipManifold2(out);
        return true;
    }

    // Capsule 조합
    if (ta == ShapeType2D::Capsule && tb == ShapeType2D::Circle) {
        return collideCapsuleCircle(static_cast<const CapsuleShape2D&>(a), xfA, xfB.position,
                                    static_cast<const CircleShape2D&>(b).radius(), speculative, out);
    }
    if (ta == ShapeType2D::Circle && tb == ShapeType2D::Capsule) {
        if (!collideCapsuleCircle(static_cast<const CapsuleShape2D&>(b), xfB, xfA.position,
                                  static_cast<const CircleShape2D&>(a).radius(), speculative, out)) {
            return false;
        }
        flipManifold2(out);
        return true;
    }
    if (ta == ShapeType2D::Capsule && tb == ShapeType2D::Capsule) {
        return collideCapsuleCapsule(static_cast<const CapsuleShape2D&>(a), xfA,
                                     static_cast<const CapsuleShape2D&>(b), xfB, speculative, out);
    }
    if (ta == ShapeType2D::Capsule && isPolyB) {
        return collideCapsulePoly(static_cast<const CapsuleShape2D&>(a), xfA, pb, speculative, out);
    }
    if (isPolyA && tb == ShapeType2D::Capsule) {
        if (!collideCapsulePoly(static_cast<const CapsuleShape2D&>(b), xfB, pa, speculative, out)) {
            return false;
        }
        flipManifold2(out);
        return true;
    }

    // Segment 조합
    if (ta == ShapeType2D::Segment && tb == ShapeType2D::Circle) {
        return collideSegmentCircle(static_cast<const SegmentShape2D&>(a), xfA, xfB.position,
                                    static_cast<const CircleShape2D&>(b).radius(), speculative, out);
    }
    if (ta == ShapeType2D::Circle && tb == ShapeType2D::Segment) {
        if (!collideSegmentCircle(static_cast<const SegmentShape2D&>(b), xfB, xfA.position,
                                  static_cast<const CircleShape2D&>(a).radius(), speculative, out)) {
            return false;
        }
        flipManifold2(out);
        return true;
    }
    if (ta == ShapeType2D::Segment && isPolyB) {
        return collideSegmentPoly(static_cast<const SegmentShape2D&>(a), xfA, pb, speculative, out);
    }
    if (isPolyA && tb == ShapeType2D::Segment) {
        if (!collideSegmentPoly(static_cast<const SegmentShape2D&>(b), xfB, pa, speculative, out)) {
            return false;
        }
        flipManifold2(out);
        return true;
    }
    if (ta == ShapeType2D::Segment && tb == ShapeType2D::Capsule) {
        const auto& seg = static_cast<const SegmentShape2D&>(a);
        const auto& cap = static_cast<const CapsuleShape2D&>(b);
        Vec2 c1{}, c2{};
        closestSegmentSegment2D(xfA.apply(seg.a()), xfA.apply(seg.b()), xfB.apply({0.f, -cap.halfHeight()}),
                                xfB.apply({0.f, cap.halfHeight()}), c1, c2);
        return collideCircleCircle(c1, 0.f, c2, cap.radius(), speculative, out);
    }
    if (ta == ShapeType2D::Capsule && tb == ShapeType2D::Segment) {
        const auto& cap = static_cast<const CapsuleShape2D&>(a);
        const auto& seg = static_cast<const SegmentShape2D&>(b);
        Vec2 c1{}, c2{};
        closestSegmentSegment2D(xfA.apply({0.f, -cap.halfHeight()}), xfA.apply({0.f, cap.halfHeight()}),
                                xfB.apply(seg.a()), xfB.apply(seg.b()), c1, c2);
        return collideCircleCircle(c1, cap.radius(), c2, 0.f, speculative, out);
    }

    return false;
}

RayHit2Local raycastShape2D(const Shape2D& shape, const Transform2& xf, Vec2 origin, Vec2 dir, f32 maxT) noexcept {
    RayHit2Local res{};
    const Vec2 o = xf.applyInverse(origin);
    const Vec2 d = xf.rotation.applyInverse(dir);
    const f32 dLenSq = lengthSquared(d);
    if (dLenSq <= 1.0e-12f || maxT < 0.f) {
        return res;
    }

    switch (shape.type()) {
    case ShapeType2D::Circle: {
        const f32 r = static_cast<const CircleShape2D&>(shape).radius();
        const f32 b = dot(o, d);
        const f32 c = dot(o, o) - r * r;
        if (c <= 0.f) {
            res.hit = true;
            res.t = 0.f;
            res.point = origin;
            res.normal = lengthSquared(o) > 1.0e-12f ? xf.rotation.apply(normalize(o)) : -normalize(dir);
            return res;
        }
        const f32 disc = b * b - dLenSq * c;
        if (disc < 0.f) {
            return res;
        }
        const f32 t = (-b - std::sqrt(disc)) / dLenSq;
        if (t >= 0.f && t <= maxT) {
            res.hit = true;
            res.t = t;
            const Vec2 localP = o + d * t;
            res.point = xf.apply(localP);
            res.normal = xf.rotation.apply(normalize(localP));
        }
        return res;
    }
    case ShapeType2D::Box:
    case ShapeType2D::ConvexPolygon: {
        Poly2View poly{};
        if (shape.type() == ShapeType2D::Box) {
            buildBoxPolyWorld(static_cast<const BoxShape2D&>(shape), Transform2{}, poly);
        } else {
            buildConvexPolyWorld(static_cast<const ConvexPolygonShape2D&>(shape), Transform2{}, poly);
        }
        f32 tMin = 0.f;
        f32 tMax = maxT;
        i32 hitEdge = -1;
        for (u32 i = 0; i < poly.count; ++i) {
            const f32 num = dot(poly.normals[i], poly.verts[i] - o);
            const f32 den = dot(poly.normals[i], d);
            if (std::fabs(den) <= 1.0e-10f) {
                if (num < 0.f) {
                    return res;
                }
            } else {
                const f32 t = num / den;
                if (den < 0.f) {
                    if (t > tMin) {
                        tMin = t;
                        hitEdge = static_cast<i32>(i);
                    }
                } else {
                    if (t < tMax) {
                        tMax = t;
                    }
                }
                if (tMin > tMax) {
                    return res;
                }
            }
        }
        if (tMin >= 0.f && tMin <= maxT) {
            res.hit = true;
            res.t = tMin;
            res.point = xf.apply(o + d * tMin);
            res.normal = hitEdge >= 0 ? xf.rotation.apply(poly.normals[hitEdge]) : -normalize(dir);
        }
        return res;
    }
    case ShapeType2D::Capsule: {
        const auto& cap = static_cast<const CapsuleShape2D&>(shape);
        const f32 r = cap.radius();
        const f32 hh = cap.halfHeight();
        f32 bestT = maxT + 1.f;
        Vec2 bestN{};
        // 중간 직사각형 슬랩: x ∈ [-r, r], y ∈ [-hh, hh]
        auto testBox = [&]() {
            const Vec2 h{r, hh};
            f32 t0 = 0.f;
            f32 t1 = maxT;
            Vec2 n0{};
            const f32 oArr[2] = {o.x, o.y};
            const f32 dArr[2] = {d.x, d.y};
            const f32 hArr[2] = {h.x, h.y};
            for (int axis = 0; axis < 2; ++axis) {
                if (std::fabs(dArr[axis]) <= 1.0e-10f) {
                    if (std::fabs(oArr[axis]) > hArr[axis]) {
                        return;
                    }
                } else {
                    f32 ta = (-hArr[axis] - oArr[axis]) / dArr[axis];
                    f32 tb = (hArr[axis] - oArr[axis]) / dArr[axis];
                    f32 sign = -1.f;
                    if (ta > tb) {
                        std::swap(ta, tb);
                        sign = 1.f;
                    }
                    if (ta > t0) {
                        t0 = ta;
                        n0 = axis == 0 ? Vec2{sign, 0.f} : Vec2{0.f, sign};
                    }
                    t1 = std::min(t1, tb);
                    if (t0 > t1) {
                        return;
                    }
                }
            }
            if (t0 >= 0.f && t0 < bestT) {
                bestT = t0;
                bestN = lengthSquared(n0) > 0.f ? n0 : -normalize(d);
            }
        };
        auto testCap = [&](Vec2 center) {
            const Vec2 oc = o - center;
            const f32 b = dot(oc, d);
            const f32 c = dot(oc, oc) - r * r;
            if (c <= 0.f) {
                bestT = 0.f;
                bestN = lengthSquared(oc) > 1.0e-12f ? normalize(oc) : -normalize(d);
                return;
            }
            const f32 disc = b * b - dLenSq * c;
            if (disc < 0.f) {
                return;
            }
            const f32 t = (-b - std::sqrt(disc)) / dLenSq;
            if (t >= 0.f && t < bestT) {
                bestT = t;
                bestN = normalize((o + d * t) - center);
            }
        };
        testBox();
        testCap({0.f, -hh});
        testCap({0.f, hh});
        if (bestT <= maxT) {
            res.hit = true;
            res.t = bestT;
            res.point = xf.apply(o + d * bestT);
            res.normal = xf.rotation.apply(bestN);
        }
        return res;
    }
    case ShapeType2D::Segment: {
        const auto& seg = static_cast<const SegmentShape2D&>(shape);
        const Vec2 e = seg.b() - seg.a();
        const f32 denom = cross(d, e);
        if (std::fabs(denom) <= 1.0e-10f) {
            return res;
        }
        const Vec2 qp = seg.a() - o;
        const f32 t = cross(qp, e) / denom;
        const f32 u = cross(qp, d) / denom;
        if (t >= 0.f && t <= maxT && u >= 0.f && u <= 1.f) {
            res.hit = true;
            res.t = t;
            res.point = xf.apply(o + d * t);
            Vec2 n = normalize(perpLeft(e));
            if (dot(n, d) > 0.f) {
                n = -n;
            }
            res.normal = xf.rotation.apply(n);
        }
        return res;
    }
    case ShapeType2D::Compound: {
        const auto& comp = static_cast<const CompoundShape2D&>(shape);
        f32 bestT = maxT;
        for (const auto& child : comp.children()) {
            const RayHit2Local h = raycastShape2D(*child.shape, xf * child.localTransform, origin, dir, bestT);
            if (h.hit && (!res.hit || h.t < res.t)) {
                res = h;
                bestT = h.t;
            }
        }
        return res;
    }
    }
    return res;
}

ClosestPoint2Local closestPointShape2D(const Shape2D& shape, const Transform2& xf, Vec2 query) noexcept {
    const Vec2 q = xf.applyInverse(query);
    switch (shape.type()) {
    case ShapeType2D::Circle: {
        const f32 r = static_cast<const CircleShape2D&>(shape).radius();
        const f32 d = length(q);
        if (d <= r) {
            return {query, 0.f};
        }
        const Vec2 p = xf.apply(q * (r / d));
        return {p, d - r};
    }
    case ShapeType2D::Box: {
        const Vec2 h = static_cast<const BoxShape2D&>(shape).halfExtents();
        const Vec2 clamped{std::clamp(q.x, -h.x, h.x), std::clamp(q.y, -h.y, h.y)};
        const Vec2 p = xf.apply(clamped);
        return {p, length(query - p)};
    }
    case ShapeType2D::Capsule: {
        const auto& cap = static_cast<const CapsuleShape2D&>(shape);
        const Vec2 onSeg = closestPointOnSegment(q, {0.f, -cap.halfHeight()}, {0.f, cap.halfHeight()});
        const Vec2 diff = q - onSeg;
        const f32 d = length(diff);
        if (d <= cap.radius()) {
            return {query, 0.f};
        }
        const Vec2 p = xf.apply(onSeg + diff * (cap.radius() / d));
        return {p, d - cap.radius()};
    }
    case ShapeType2D::Segment: {
        const auto& seg = static_cast<const SegmentShape2D&>(shape);
        const Vec2 onSeg = closestPointOnSegment(q, seg.a(), seg.b());
        const Vec2 p = xf.apply(onSeg);
        return {p, length(query - p)};
    }
    case ShapeType2D::ConvexPolygon: {
        const auto& poly = static_cast<const ConvexPolygonShape2D&>(shape);
        const auto verts = poly.vertices();
        const auto normals = poly.normals();
        bool inside = true;
        Vec2 bestLocal = q;
        f32 bestDistSq = kMaxFloat;
        for (usize i = 0; i < verts.size(); ++i) {
            if (dot(normals[i], q - verts[i]) > 0.f) {
                inside = false;
            }
            const Vec2 cp = closestPointOnSegment(q, verts[i], verts[(i + 1) % verts.size()]);
            const f32 d2 = lengthSquared(q - cp);
            if (d2 < bestDistSq) {
                bestDistSq = d2;
                bestLocal = cp;
            }
        }
        if (inside) {
            return {query, 0.f};
        }
        const Vec2 p = xf.apply(bestLocal);
        return {p, std::sqrt(bestDistSq)};
    }
    case ShapeType2D::Compound: {
        const auto& comp = static_cast<const CompoundShape2D&>(shape);
        ClosestPoint2Local best{{}, kMaxFloat};
        for (const auto& child : comp.children()) {
            const ClosestPoint2Local c = closestPointShape2D(*child.shape, xf * child.localTransform, query);
            if (c.distance < best.distance) {
                best = c;
            }
        }
        return best;
    }
    }
    return {query, 0.f};
}

bool pointInShape2D(const Shape2D& shape, const Transform2& xf, Vec2 query) noexcept {
    return closestPointShape2D(shape, xf, query).distance <= 1.0e-6f;
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail
