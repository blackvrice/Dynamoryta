// 3D 접촉 다양체 생성. Contact3D.hpp 의 경로 표를 따른다.

#include "collision/Contact3D.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail {

void closestSegmentSegment(Vec3 p1, Vec3 q1, Vec3 p2, Vec3 q2, f32& s, f32& t, Vec3& c1, Vec3& c2) {
    const Vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
    const f32 a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
    constexpr f32 eps = 1.0e-12f;
    if (a <= eps && e <= eps) {
        s = t = 0.f;
        c1 = p1;
        c2 = p2;
        return;
    }
    if (a <= eps) {
        s = 0.f;
        t = std::clamp(f / e, 0.f, 1.f);
    } else {
        const f32 c = dot(d1, r);
        if (e <= eps) {
            t = 0.f;
            s = std::clamp(-c / a, 0.f, 1.f);
        } else {
            const f32 b = dot(d1, d2);
            const f32 denom = a * e - b * b;
            s = denom > eps ? std::clamp((b * f - c * e) / denom, 0.f, 1.f) : 0.f;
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

void flipManifold(Manifold3& m) {
    m.normal = -m.normal;
    for (int i = 0; i < m.count; ++i) {
        std::swap(m.points[i].pointA, m.points[i].pointB);
    }
}

int reduceManifold(const ContactPoint3* in, int count, Vec3 normal, ContactPoint3* out) {
    if (count <= kMaxManifoldPoints) {
        for (int i = 0; i < count; ++i) {
            out[i] = in[i];
        }
        return count;
    }
    int i0 = 0;
    for (int i = 1; i < count; ++i) {
        if (in[i].separation < in[i0].separation) {
            i0 = i;
        }
    }
    int i1 = -1;
    f32 best = -1.f;
    for (int i = 0; i < count; ++i) {
        const f32 d = lengthSquared(in[i].pointB - in[i0].pointB);
        if (i != i0 && d > best) {
            best = d;
            i1 = i;
        }
    }
    int i2 = -1;
    best = -1.f;
    for (int i = 0; i < count; ++i) {
        if (i == i0 || i == i1) {
            continue;
        }
        const f32 area = std::fabs(dot(cross(in[i1].pointB - in[i0].pointB, in[i].pointB - in[i0].pointB), normal));
        if (area > best) {
            best = area;
            i2 = i;
        }
    }
    // 넷째: 삼각형 (i0, i1, i2) 밖으로 가장 멀리 (세 변 중 가장 음의 넓이)
    const Vec3 a = in[i0].pointB, b = in[i1].pointB, c = in[i2].pointB;
    const f32 sign = dot(cross(b - a, c - a), normal) >= 0.f ? 1.f : -1.f;
    int i3 = -1;
    best = 0.f;
    for (int i = 0; i < count; ++i) {
        if (i == i0 || i == i1 || i == i2) {
            continue;
        }
        const Vec3 p = in[i].pointB;
        const f32 e0 = sign * dot(cross(b - a, p - a), normal);
        const f32 e1 = sign * dot(cross(c - b, p - b), normal);
        const f32 e2 = sign * dot(cross(a - c, p - c), normal);
        const f32 m = std::min({e0, e1, e2});
        if (m < best) {
            best = m;
            i3 = i;
        }
    }
    int n = 0;
    out[n++] = in[i0];
    out[n++] = in[i1];
    out[n++] = in[i2];
    if (i3 >= 0) {
        out[n++] = in[i3];
    }
    return n;
}

namespace {

// 임시 점 배열 → 다양체 (줄이기)
void finish(const std::vector<ContactPoint3>& pts, Vec3 normal, Manifold3& out) {
    out.normal = normal;
    out.count = reduceManifold(pts.data(), static_cast<int>(pts.size()), normal, out.points);
}

bool singlePoint(const ConvexDistance& cd, f32 speculative, Manifold3& out, bool incremental) {
    if (!cd.valid || cd.separation > speculative) {
        return false;
    }
    out.normal = cd.normal;
    out.points[0] = {cd.pointA, cd.pointB, cd.separation, 0u};
    out.count = 1;
    out.incremental = incremental;
    return true;
}

// ---------------------------------------------------------------- 해석식
bool spherePair(Vec3 ca, f32 ra, Vec3 cb, f32 rb, f32 spec, Manifold3& out) {
    const Vec3 d = cb - ca;
    const f32 dist2 = lengthSquared(d);
    const f32 rs = ra + rb;
    if (dist2 > (rs + spec) * (rs + spec)) {
        return false;
    }
    const f32 dist = std::sqrt(dist2);
    const Vec3 n = dist > 1.0e-6f ? d / dist : Vec3{0.f, 1.f, 0.f};
    out.normal = n;
    out.points[0] = {ca + n * ra, cb - n * rb, dist - rs, 0u};
    out.count = 1;
    return true;
}

bool sphereSegment(Vec3 c, f32 r, Vec3 p, Vec3 q, f32 rs, f32 spec, Manifold3& out) {
    const Vec3 d = q - p;
    const f32 dd = dot(d, d);
    const f32 t = dd > 0.f ? std::clamp(dot(c - p, d) / dd, 0.f, 1.f) : 0.f;
    return spherePair(c, r, p + d * t, rs, spec, out);
}

bool segmentPair(const Convex3& A, const Convex3& B, f32 spec, Manifold3& out) {
    const Vec3 p1 = A.xf.apply(A.v0), q1 = A.xf.apply(A.v1);
    const Vec3 p2 = B.xf.apply(B.v0), q2 = B.xf.apply(B.v1);
    f32 s, t;
    Vec3 c1, c2;
    closestSegmentSegment(p1, q1, p2, q2, s, t, c1, c2);
    const f32 rs = A.radius + B.radius;
    const Vec3 d = c2 - c1;
    const f32 dist2 = lengthSquared(d);
    if (dist2 > (rs + spec) * (rs + spec)) {
        return false;
    }
    const f32 dist = std::sqrt(dist2);
    Vec3 n;
    const Vec3 da = q1 - p1;
    if (dist > 1.0e-6f) {
        n = d / dist;
    } else {
        Vec3 t1, t2;
        orthonormalBasis(lengthSquared(da) > 0.f ? normalize(da) : Vec3{0.f, 1.f, 0.f}, t1, t2);
        n = t1;
    }
    out.normal = n;
    out.count = 0;
    // 나란하면 겹치는 구간의 두 끝에서 점 두 개
    const Vec3 db = q2 - p2;
    const f32 la = length(da), lb = length(db);
    if (la > 1.0e-5f && lb > 1.0e-5f && std::fabs(dot(da / la, db / lb)) > 0.995f) {
        const Vec3 ua = da / la;
        f32 t0 = dot(p2 - p1, ua) / la;
        f32 t1 = dot(q2 - p1, ua) / la;
        if (t0 > t1) {
            std::swap(t0, t1);
        }
        t0 = std::max(t0, 0.f);
        t1 = std::min(t1, 1.f);
        if (t1 - t0 > 1.0e-3f) {
            for (f32 ta : {t0, t1}) {
                const Vec3 pa = p1 + da * ta;
                const f32 dd = dot(db, db);
                const f32 tb = std::clamp(dot(pa - p2, db) / dd, 0.f, 1.f);
                const Vec3 pb = p2 + db * tb;
                const f32 sep = dot(pb - pa, n) - rs;
                out.points[out.count++] = {pa + n * A.radius, pb - n * B.radius, sep, static_cast<u32>(out.count)};
            }
            return true;
        }
    }
    out.points[0] = {c1 + n * A.radius, c2 - n * B.radius, dist - rs, 0u};
    out.count = 1;
    return true;
}

// 구 (A) – 상자 (B)
bool sphereBox(Vec3 c, f32 r, const Convex3& box, f32 spec, Manifold3& out) {
    const Vec3 h = box.v0;
    const Vec3 local = box.xf.applyInverse(c);
    const Vec3 clamped{std::clamp(local.x, -h.x, h.x), std::clamp(local.y, -h.y, h.y), std::clamp(local.z, -h.z, h.z)};
    const Vec3 diff = clamped - local;
    const f32 d2 = lengthSquared(diff);
    if (d2 > 1.0e-12f) {
        const f32 dist = std::sqrt(d2);
        if (dist - r > spec) {
            return false;
        }
        const Vec3 n = box.xf.rotateVec(diff / dist); // 구 → 상자
        out.normal = n;
        out.points[0] = {c + n * r, box.xf.apply(clamped), dist - r, 0u};
        out.count = 1;
        return true;
    }
    // 중심이 상자 안: 가장 가까운 면
    int axis = 0;
    f32 best = kMaxFloat;
    f32 sgn = 1.f;
    for (int i = 0; i < 3; ++i) {
        const f32 dpos = comp(h, i) - comp(local, i);
        const f32 dneg = comp(local, i) + comp(h, i);
        if (dpos < best) {
            best = dpos;
            axis = i;
            sgn = 1.f;
        }
        if (dneg < best) {
            best = dneg;
            axis = i;
            sgn = -1.f;
        }
    }
    Vec3 fLocal{};
    setComp(fLocal, axis, sgn);
    Vec3 surface = local;
    setComp(surface, axis, sgn * comp(h, axis));
    const Vec3 f = box.xf.rotateVec(fLocal);
    const Vec3 n = -f;
    out.normal = n;
    out.points[0] = {c + n * r, box.xf.apply(surface), -best - r, 0u};
    out.count = 1;
    return true;
}

// ---------------------------------------------------------------- 다면체 SAT
struct PolyWorld {
    const ConvexPolyhedron* p = nullptr;
    Transform3 xf{};
    std::vector<Vec3> verts; // 월드
};

thread_local ConvexPolyhedron t_triPoly[2];
thread_local PolyWorld t_world[2];

const ConvexPolyhedron* trianglePoly(const Convex3& c, int slot) {
    ConvexPolyhedron& p = t_triPoly[slot];
    p.vertices.assign({c.v0, c.v1, c.v2});
    const Vec3 n = normalize(cross(c.v1 - c.v0, c.v2 - c.v0));
    p.faceIndices.assign({0u, 1u, 2u, 0u, 2u, 1u});
    p.faces.resize(2);
    p.faces[0] = {n, dot(n, c.v0), 0u, 3u};
    p.faces[1] = {-n, -dot(n, c.v0), 3u, 3u};
    p.edges.assign({0u, 1u, 1u, 2u, 0u, 2u});
    p.edgeDirections.assign({normalize(c.v1 - c.v0), normalize(c.v2 - c.v1), normalize(c.v2 - c.v0)});
    p.centroid = (c.v0 + c.v1 + c.v2) / 3.f;
    return &p;
}

const ConvexPolyhedron* polyOf(const Convex3& c, int slot) {
    return c.kind == Convex3::Kind::Triangle ? trianglePoly(c, slot) : c.poly;
}

void toWorld(PolyWorld& w, const ConvexPolyhedron* p, const Transform3& xf) {
    w.p = p;
    w.xf = xf;
    w.verts.resize(p->vertices.size());
    const Mat3 r = Mat3::fromQuat(xf.rotation);
    for (usize i = 0; i < p->vertices.size(); ++i) {
        w.verts[i] = r * p->vertices[i] + xf.position;
    }
}

void projectRange(const std::vector<Vec3>& vs, Vec3 axis, f32& lo, f32& hi) {
    lo = kMaxFloat;
    hi = -kMaxFloat;
    for (const Vec3& v : vs) {
        const f32 d = dot(v, axis);
        lo = std::min(lo, d);
        hi = std::max(hi, d);
    }
}

struct FaceQuery {
    f32 separation = -kMaxFloat;
    int face = -1;
};

FaceQuery queryFaces(const PolyWorld& r, const PolyWorld& o) {
    FaceQuery q;
    for (usize f = 0; f < r.p->faces.size(); ++f) {
        const auto& face = r.p->faces[f];
        const Vec3 n = r.xf.rotateVec(face.normal);
        const f32 off = face.offset + dot(n, r.xf.position);
        f32 mn = kMaxFloat;
        for (const Vec3& v : o.verts) {
            mn = std::min(mn, dot(n, v));
        }
        const f32 sep = mn - off;
        if (sep > q.separation) {
            q.separation = sep;
            q.face = static_cast<int>(f);
        }
    }
    return q;
}

thread_local std::vector<Vec3> t_clipA;
thread_local std::vector<Vec3> t_clipB;
thread_local std::vector<ContactPoint3> t_points;

// 기준 면 (ref 의 face) 에 incident 다면체의 가장 반대 방향 면을 잘라 접촉점
void faceContact(const PolyWorld& ref, int refFace, const PolyWorld& inc, bool refIsA, f32 spec, Manifold3& out) {
    const auto& rf = ref.p->faces[static_cast<usize>(refFace)];
    const Vec3 n = ref.xf.rotateVec(rf.normal);
    const f32 off = rf.offset + dot(n, ref.xf.position);
    int incFace = 0;
    f32 minDot = kMaxFloat;
    for (usize f = 0; f < inc.p->faces.size(); ++f) {
        const f32 d = dot(inc.xf.rotateVec(inc.p->faces[f].normal), n);
        if (d < minDot) {
            minDot = d;
            incFace = static_cast<int>(f);
        }
    }
    const auto& inf = inc.p->faces[static_cast<usize>(incFace)];
    std::vector<Vec3>& poly = t_clipA;
    std::vector<Vec3>& tmp = t_clipB;
    poly.clear();
    for (u32 k = 0; k < inf.indexCount; ++k) {
        poly.push_back(inc.verts[inc.p->faceIndices[inf.firstIndex + k]]);
    }
    for (u32 k = 0; k < rf.indexCount && !poly.empty(); ++k) {
        const Vec3 v1 = ref.verts[ref.p->faceIndices[rf.firstIndex + k]];
        const Vec3 v2 = ref.verts[ref.p->faceIndices[rf.firstIndex + (k + 1) % rf.indexCount]];
        const Vec3 sideN = cross(v2 - v1, n);
        const f32 sd = dot(sideN, v1);
        tmp.clear();
        for (usize i = 0; i < poly.size(); ++i) {
            const Vec3 a = poly[i];
            const Vec3 b = poly[(i + 1) % poly.size()];
            const f32 da = dot(sideN, a) - sd;
            const f32 db = dot(sideN, b) - sd;
            if (da <= 0.f) {
                tmp.push_back(a);
            }
            if ((da < 0.f && db > 0.f) || (da > 0.f && db < 0.f)) {
                tmp.push_back(a + (b - a) * (da / (da - db)));
            }
        }
        std::swap(poly, tmp);
    }
    t_points.clear();
    for (usize i = 0; i < poly.size(); ++i) {
        const Vec3 p = poly[i];
        const f32 sep = dot(n, p) - off;
        if (sep > spec) {
            continue;
        }
        const Vec3 onRef = p - n * sep;
        const u32 feature = (static_cast<u32>(refFace) << 16) | (static_cast<u32>(incFace) << 8) | static_cast<u32>(i);
        if (refIsA) {
            t_points.push_back({onRef, p, sep, feature});
        } else {
            t_points.push_back({p, onRef, sep, feature | 0x8000'0000u});
        }
    }
    finish(t_points, refIsA ? n : -n, out);
}

bool polyhedra(const Convex3& A, const Convex3& B, f32 spec, Manifold3& out) {
    PolyWorld& wa = t_world[0];
    PolyWorld& wb = t_world[1];
    toWorld(wa, polyOf(A, 0), A.xf);
    toWorld(wb, polyOf(B, 1), B.xf);

    const FaceQuery fa = queryFaces(wa, wb);
    if (fa.separation > spec) {
        return false;
    }
    const FaceQuery fb = queryFaces(wb, wa);
    if (fb.separation > spec) {
        return false;
    }
    f32 edgeSep = -kMaxFloat;
    Vec3 edgeAxis{};
    int edgeDirA = -1, edgeDirB = -1;
    for (usize i = 0; i < wa.p->edgeDirections.size(); ++i) {
        const Vec3 da = wa.xf.rotateVec(wa.p->edgeDirections[i]);
        for (usize j = 0; j < wb.p->edgeDirections.size(); ++j) {
            const Vec3 db = wb.xf.rotateVec(wb.p->edgeDirections[j]);
            Vec3 axis = cross(da, db);
            const f32 len = length(axis);
            if (len < 1.0e-4f) {
                continue;
            }
            axis = axis / len;
            f32 aLo, aHi, bLo, bHi;
            projectRange(wa.verts, axis, aLo, aHi);
            projectRange(wb.verts, axis, bLo, bHi);
            const f32 s1 = bLo - aHi; // axis: A → B
            const f32 s2 = aLo - bHi; // −axis
            const f32 sep = std::max(s1, s2);
            if (sep > spec) {
                return false;
            }
            if (sep > edgeSep) {
                edgeSep = sep;
                edgeAxis = s1 >= s2 ? axis : -axis;
                edgeDirA = static_cast<int>(i);
                edgeDirB = static_cast<int>(j);
            }
        }
    }
    constexpr f32 kRelFace = 0.98f, kRelEdge = 0.90f, kAbs = 0.0025f;
    const bool useB = fb.separation > kRelFace * fa.separation + kAbs;
    const f32 faceSep = useB ? fb.separation : fa.separation;
    // 삼각형의 모서리 축은 내부 모서리 충돌을 만들기 쉽다 — 면이 거의 같으면 면을 쓴다
    if (edgeDirA >= 0 && edgeSep > kRelEdge * faceSep + kAbs) {
        // 모서리 접촉: 축에 가장 앞선 A 의 모서리, 가장 뒤처진 B 의 모서리
        const Vec3 dA = wa.xf.rotateVec(wa.p->edgeDirections[static_cast<usize>(edgeDirA)]);
        const Vec3 dB = wb.xf.rotateVec(wb.p->edgeDirections[static_cast<usize>(edgeDirB)]);
        f32 bestA = -kMaxFloat, bestB = kMaxFloat;
        Vec3 a0{}, a1{}, b0{}, b1{};
        for (usize e = 0; e < wa.p->edges.size(); e += 2) {
            const Vec3 p = wa.verts[wa.p->edges[e]], q = wa.verts[wa.p->edges[e + 1]];
            const Vec3 dir = q - p;
            const f32 l = length(dir);
            if (l < 1.0e-9f || std::fabs(dot(dir / l, dA)) < 0.999f) {
                continue;
            }
            const f32 s = dot(edgeAxis, p + q);
            if (s > bestA) {
                bestA = s;
                a0 = p;
                a1 = q;
            }
        }
        for (usize e = 0; e < wb.p->edges.size(); e += 2) {
            const Vec3 p = wb.verts[wb.p->edges[e]], q = wb.verts[wb.p->edges[e + 1]];
            const Vec3 dir = q - p;
            const f32 l = length(dir);
            if (l < 1.0e-9f || std::fabs(dot(dir / l, dB)) < 0.999f) {
                continue;
            }
            const f32 s = dot(edgeAxis, p + q);
            if (s < bestB) {
                bestB = s;
                b0 = p;
                b1 = q;
            }
        }
        f32 s, t;
        Vec3 c1, c2;
        closestSegmentSegment(a0, a1, b0, b1, s, t, c1, c2);
        out.normal = edgeAxis;
        out.points[0] = {c1, c2, dot(edgeAxis, c2 - c1), 0x4000'0000u | (static_cast<u32>(edgeDirA) << 8) |
                                                             static_cast<u32>(edgeDirB)};
        out.count = 1;
        return true;
    }
    if (useB) {
        faceContact(wb, fb.face, wa, false, spec, out);
    } else {
        faceContact(wa, fa.face, wb, true, spec, out);
    }
    return out.count > 0;
}

// 캡슐 (A, 선분) – 다면체 (B)
bool segmentPoly(const Convex3& A, const Convex3& B, f32 spec, Manifold3& out) {
    const ConvexDistance cd = convexDistance(A, B);
    if (!cd.valid || cd.separation > spec) {
        return false;
    }
    const ConvexPolyhedron* p = polyOf(B, 1);
    // B 의 면 중 A 를 바라보는 (−n 과 가장 나란한) 면
    int face = -1;
    f32 best = -kMaxFloat;
    for (usize f = 0; f < p->faces.size(); ++f) {
        const f32 d = dot(B.xf.rotateVec(p->faces[f].normal), -cd.normal);
        if (d > best) {
            best = d;
            face = static_cast<int>(f);
        }
    }
    const Vec3 s0 = A.xf.apply(A.v0), s1 = A.xf.apply(A.v1);
    const Vec3 segDir = s1 - s0;
    const f32 segLen = length(segDir);
    if (face >= 0 && best > 0.98f && segLen > 1.0e-5f) {
        const auto& f = p->faces[static_cast<usize>(face)];
        const Vec3 fn = B.xf.rotateVec(f.normal);
        if (std::fabs(dot(segDir / segLen, fn)) < 0.2f) {
            // 선분을 면의 옆 평면들로 자른다
            Vec3 c0 = s0, c1 = s1;
            bool alive = true;
            for (u32 k = 0; k < f.indexCount && alive; ++k) {
                const Vec3 v1 = B.xf.apply(p->vertices[p->faceIndices[f.firstIndex + k]]);
                const Vec3 v2 = B.xf.apply(p->vertices[p->faceIndices[f.firstIndex + (k + 1) % f.indexCount]]);
                const Vec3 sideN = cross(v2 - v1, fn);
                const f32 sd = dot(sideN, v1);
                const f32 d0 = dot(sideN, c0) - sd;
                const f32 d1 = dot(sideN, c1) - sd;
                if (d0 > 0.f && d1 > 0.f) {
                    alive = false;
                } else if (d0 > 0.f) {
                    c0 = c0 + (c1 - c0) * (d0 / (d0 - d1));
                } else if (d1 > 0.f) {
                    c1 = c1 + (c0 - c1) * (d1 / (d1 - d0));
                }
            }
            if (alive && lengthSquared(c1 - c0) > 1.0e-8f) {
                const f32 off = f.offset + dot(fn, B.xf.position);
                const Vec3 n = -fn;
                out.normal = n;
                out.count = 0;
                for (const Vec3& c : {c0, c1}) {
                    const f32 sep = dot(fn, c) - off - A.radius;
                    if (sep <= spec) {
                        const Vec3 onB = c - fn * (dot(fn, c) - off);
                        out.points[out.count] = {c + n * A.radius, onB, sep, static_cast<u32>(out.count)};
                        ++out.count;
                    }
                }
                if (out.count > 0) {
                    return true;
                }
            }
        }
    }
    return singlePoint(cd, spec, out, false);
}

bool isPolyhedral(Convex3::Kind k) {
    return k == Convex3::Kind::Box || k == Convex3::Kind::Polyhedron || k == Convex3::Kind::Triangle;
}

} // namespace

bool collideConvex(const Convex3& A, const Convex3& B, f32 spec, Manifold3& out) {
    out.count = 0;
    out.incremental = false;
    using K = Convex3::Kind;
    const K ka = A.kind, kb = B.kind;
    if (ka == K::Point && kb == K::Point) {
        return spherePair(A.xf.apply(A.v0), A.radius, B.xf.apply(B.v0), B.radius, spec, out);
    }
    if (ka == K::Point && kb == K::Segment) {
        return sphereSegment(A.xf.apply(A.v0), A.radius, B.xf.apply(B.v0), B.xf.apply(B.v1), B.radius, spec, out);
    }
    if (ka == K::Segment && kb == K::Point) {
        if (!sphereSegment(B.xf.apply(B.v0), B.radius, A.xf.apply(A.v0), A.xf.apply(A.v1), A.radius, spec, out)) {
            return false;
        }
        flipManifold(out);
        return true;
    }
    if (ka == K::Segment && kb == K::Segment) {
        return segmentPair(A, B, spec, out);
    }
    if (ka == K::Point && kb == K::Box) {
        return sphereBox(A.xf.apply(A.v0), A.radius, B, spec, out);
    }
    if (ka == K::Box && kb == K::Point) {
        if (!sphereBox(B.xf.apply(B.v0), B.radius, A, spec, out)) {
            return false;
        }
        flipManifold(out);
        return true;
    }
    if (isPolyhedral(ka) && isPolyhedral(kb)) {
        return polyhedra(A, B, spec, out);
    }
    if (ka == K::Segment && isPolyhedral(kb)) {
        return segmentPoly(A, B, spec, out);
    }
    if (isPolyhedral(ka) && kb == K::Segment) {
        if (!segmentPoly(B, A, spec, out)) {
            return false;
        }
        flipManifold(out);
        return true;
    }
    // 점 – 다면체 · 원기둥, 원기둥이 낀 모든 쌍: GJK/EPA 한 점
    const bool incremental = ka == K::Cylinder || kb == K::Cylinder;
    return singlePoint(convexDistance(A, B), spec, out, incremental);
}

bool collidePlane(Vec3 n, f32 d, const Convex3& B, f32 spec, Manifold3& out) {
    out.count = 0;
    out.incremental = false;
    t_points.clear();
    const auto consider = [&](Vec3 p, u32 feature) {
        const f32 sep = dot(n, p) - d - B.radius;
        if (sep <= spec) {
            const Vec3 onB = p - n * B.radius;
            t_points.push_back({onB - n * sep, onB, sep, feature});
        }
    };
    using K = Convex3::Kind;
    switch (B.kind) {
    case K::Point:
        consider(B.xf.apply(B.v0), 0);
        break;
    case K::Segment:
        consider(B.xf.apply(B.v0), 0);
        consider(B.xf.apply(B.v1), 1);
        break;
    case K::Triangle:
        consider(B.xf.apply(B.v0), 0);
        consider(B.xf.apply(B.v1), 1);
        consider(B.xf.apply(B.v2), 2);
        break;
    case K::Box:
    case K::Polyhedron:
        for (usize i = 0; i < B.poly->vertices.size(); ++i) {
            consider(B.xf.apply(B.poly->vertices[i]), static_cast<u32>(i));
        }
        break;
    case K::Cylinder: {
        // 두 원 테두리를 8 방향으로 + 평면 쪽 지지점
        for (int ring = 0; ring < 2; ++ring) {
            const f32 y = ring == 0 ? -B.halfHeight : B.halfHeight;
            for (int k = 0; k < 8; ++k) {
                const f32 ang = static_cast<f32>(k) * (kPi / 4.f);
                consider(B.xf.apply({B.cylRadius * std::cos(ang), y, B.cylRadius * std::sin(ang)}),
                         static_cast<u32>(ring * 8 + k));
            }
        }
        consider(B.support(-n), 100);
        break;
    }
    }
    if (t_points.empty()) {
        return false;
    }
    finish(t_points, n, out);
    return true;
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail
