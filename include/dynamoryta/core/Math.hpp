#pragma once
// 수학 (core 모듈). Vec2 · Vec3 · Quat 는 Axiontela Math 를 그대로 쓰고 (중복 구현하지 않는다), 물리에 필요한
// Mat3 · Mat2 · Transform · AABB · 2D 회전만 여기서 더한다. 모두 값 타입이고 스레드 안전하다.
//
// 좌표계: 오른손, 3D 중력 기본 −Y. 쿼터니언 규약은 Axiontela (x, y, z 벡터부, w 스칼라부, 해밀턴 곱).
// Mat3 은 열 우선 (c0, c1, c2 가 열). M * v = c0 v.x + c1 v.y + c2 v.z.

#include <algorithm>
#include <cmath>
#include <limits>

#include <dynamoryta/core/Config.hpp>

#include <axiontela/math/Quat.hpp>
#include <axiontela/math/Vec2.hpp>
#include <axiontela/math/Vec3.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

using axiontela::Quat;
using axiontela::Vec2;
using axiontela::Vec3;

using axiontela::conjugate;
using axiontela::cross;
using axiontela::dot;
using axiontela::length;
using axiontela::lengthSquared;
using axiontela::normalize;
using axiontela::rotate;

inline constexpr f32 kPi = 3.14159265358979323846f;
inline constexpr f32 kMaxFloat = std::numeric_limits<f32>::max();
inline constexpr f32 kEpsilon = 1.0e-6f;

// ---------------------------------------------------------------- 스칼라 · Vec3 도우미
[[nodiscard]] inline bool isFinite(f32 v) noexcept {
    return std::isfinite(v);
}
[[nodiscard]] inline bool isFinite(Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
[[nodiscard]] inline bool isFinite(Quat q) noexcept {
    return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}
[[nodiscard]] inline bool isFinite(Vec2 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y);
}
[[nodiscard]] constexpr f32 comp(Vec3 v, int i) noexcept {
    return i == 0 ? v.x : (i == 1 ? v.y : v.z);
}
constexpr void setComp(Vec3& v, int i, f32 s) noexcept {
    (i == 0 ? v.x : (i == 1 ? v.y : v.z)) = s;
}
[[nodiscard]] constexpr Vec3 mulPerElem(Vec3 a, Vec3 b) noexcept {
    return {a.x * b.x, a.y * b.y, a.z * b.z};
}
[[nodiscard]] inline Vec3 minPerElem(Vec3 a, Vec3 b) noexcept {
    return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}
[[nodiscard]] inline Vec3 maxPerElem(Vec3 a, Vec3 b) noexcept {
    return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}
[[nodiscard]] inline Vec3 absPerElem(Vec3 a) noexcept {
    return {std::fabs(a.x), std::fabs(a.y), std::fabs(a.z)};
}
// 단위 벡터 n 에 수직인 단위 벡터 두 개 (n, t1, t2 가 오른손 정규직교)
inline void orthonormalBasis(Vec3 n, Vec3& t1, Vec3& t2) noexcept {
    if (std::fabs(n.x) >= 0.57735f) {
        t1 = normalize(Vec3{n.y, -n.x, 0.f});
    } else {
        t1 = normalize(Vec3{0.f, n.z, -n.y});
    }
    t2 = cross(n, t1);
}

// ---------------------------------------------------------------- Mat3
struct Mat3 {
    Vec3 c0{1.f, 0.f, 0.f};
    Vec3 c1{0.f, 1.f, 0.f};
    Vec3 c2{0.f, 0.f, 1.f};

    friend constexpr bool operator==(const Mat3&, const Mat3&) noexcept = default;

    [[nodiscard]] static constexpr Mat3 identity() noexcept { return {}; }
    [[nodiscard]] static constexpr Mat3 zero() noexcept { return {{}, {}, {}}; }
    [[nodiscard]] static constexpr Mat3 diagonal(Vec3 d) noexcept {
        return {{d.x, 0.f, 0.f}, {0.f, d.y, 0.f}, {0.f, 0.f, d.z}};
    }
    [[nodiscard]] static constexpr Mat3 fromRows(Vec3 r0, Vec3 r1, Vec3 r2) noexcept {
        return {{r0.x, r1.x, r2.x}, {r0.y, r1.y, r2.y}, {r0.z, r1.z, r2.z}};
    }
    // 회전 행렬 (단위 쿼터니언)
    [[nodiscard]] static constexpr Mat3 fromQuat(Quat q) noexcept {
        const f32 xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
        const f32 xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
        const f32 wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
        return {{1.f - 2.f * (yy + zz), 2.f * (xy + wz), 2.f * (xz - wy)},
                {2.f * (xy - wz), 1.f - 2.f * (xx + zz), 2.f * (yz + wx)},
                {2.f * (xz + wy), 2.f * (yz - wx), 1.f - 2.f * (xx + yy)}};
    }
    // a 의 외적 행렬: skew(a) * b == cross(a, b)
    [[nodiscard]] static constexpr Mat3 skew(Vec3 a) noexcept {
        return {{0.f, a.z, -a.y}, {-a.z, 0.f, a.x}, {a.y, -a.x, 0.f}};
    }
    [[nodiscard]] static constexpr Mat3 outer(Vec3 a, Vec3 b) noexcept { return {a * b.x, a * b.y, a * b.z}; }

    [[nodiscard]] constexpr Vec3 row(int i) const noexcept { return {comp(c0, i), comp(c1, i), comp(c2, i)}; }
    [[nodiscard]] constexpr Vec3 col(int i) const noexcept { return i == 0 ? c0 : (i == 1 ? c1 : c2); }

    constexpr Vec3 operator*(Vec3 v) const noexcept { return c0 * v.x + c1 * v.y + c2 * v.z; }
    constexpr Mat3 operator*(const Mat3& b) const noexcept { return {*this * b.c0, *this * b.c1, *this * b.c2}; }
    constexpr Mat3 operator*(f32 s) const noexcept { return {c0 * s, c1 * s, c2 * s}; }
    constexpr Mat3 operator+(const Mat3& b) const noexcept { return {c0 + b.c0, c1 + b.c1, c2 + b.c2}; }
    constexpr Mat3 operator-(const Mat3& b) const noexcept { return {c0 - b.c0, c1 - b.c1, c2 - b.c2}; }
};

[[nodiscard]] constexpr Mat3 transpose(const Mat3& m) noexcept {
    return Mat3::fromRows(m.c0, m.c1, m.c2);
}
[[nodiscard]] constexpr f32 determinant(const Mat3& m) noexcept {
    return dot(m.c0, cross(m.c1, m.c2));
}
[[nodiscard]] constexpr f32 trace(const Mat3& m) noexcept {
    return m.c0.x + m.c1.y + m.c2.z;
}
// 역행렬. 특이 (|det| ≤ 1e-30) 이면 영행렬 — 호출자가 질량 0 축 (고정된 축) 으로 해석한다
[[nodiscard]] inline Mat3 inverse(const Mat3& m) noexcept {
    const Vec3 r0 = cross(m.c1, m.c2);
    const Vec3 r1 = cross(m.c2, m.c0);
    const Vec3 r2 = cross(m.c0, m.c1);
    const f32 det = dot(m.c0, r0);
    if (std::fabs(det) <= 1.0e-30f) {
        return Mat3::zero();
    }
    return Mat3::fromRows(r0, r1, r2) * (1.f / det);
}

// 대칭 3×3 의 고유 분해 (야코비 회전). 관성 텐서를 주축으로 돌릴 때 쓴다.
// 반환: 고윳값, axes 의 열 = 고유벡터 (오른손 정규직교 — det = +1)
inline Vec3 eigenSymmetric(const Mat3& input, Mat3& axes) noexcept {
    f32 a[3][3];
    for (int c = 0; c < 3; ++c) {
        for (int r = 0; r < 3; ++r) {
            a[r][c] = comp(input.col(c), r);
        }
    }
    f32 v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int sweep = 0; sweep < 32; ++sweep) {
        const f32 off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        if (off < 1.0e-20f) {
            break;
        }
        for (int p = 0; p < 2; ++p) {
            for (int q = p + 1; q < 3; ++q) {
                if (std::fabs(a[p][q]) < 1.0e-30f) {
                    continue;
                }
                const f32 theta = (a[q][q] - a[p][p]) / (2.f * a[p][q]);
                const f32 t = (theta >= 0.f ? 1.f : -1.f) / (std::fabs(theta) + std::sqrt(theta * theta + 1.f));
                const f32 c = 1.f / std::sqrt(t * t + 1.f);
                const f32 s = t * c;
                for (int k = 0; k < 3; ++k) {
                    const f32 akp = a[k][p];
                    const f32 akq = a[k][q];
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < 3; ++k) {
                    const f32 apk = a[p][k];
                    const f32 aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for (int k = 0; k < 3; ++k) {
                    const f32 vkp = v[k][p];
                    const f32 vkq = v[k][q];
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    axes = Mat3{{v[0][0], v[1][0], v[2][0]}, {v[0][1], v[1][1], v[2][1]}, {v[0][2], v[1][2], v[2][2]}};
    if (determinant(axes) < 0.f) {
        axes.c2 = -axes.c2;
    }
    return {a[0][0], a[1][1], a[2][2]};
}

// 회전 행렬 → 쿼터니언 (정규직교 행렬)
[[nodiscard]] inline Quat quatFromMat3(const Mat3& m) noexcept {
    const f32 tr = trace(m);
    Quat q;
    if (tr > 0.f) {
        const f32 s = std::sqrt(tr + 1.f) * 2.f;
        q = {(m.c1.z - m.c2.y) / s, (m.c2.x - m.c0.z) / s, (m.c0.y - m.c1.x) / s, 0.25f * s};
    } else if (m.c0.x > m.c1.y && m.c0.x > m.c2.z) {
        const f32 s = std::sqrt(1.f + m.c0.x - m.c1.y - m.c2.z) * 2.f;
        q = {0.25f * s, (m.c1.x + m.c0.y) / s, (m.c2.x + m.c0.z) / s, (m.c1.z - m.c2.y) / s};
    } else if (m.c1.y > m.c2.z) {
        const f32 s = std::sqrt(1.f + m.c1.y - m.c0.x - m.c2.z) * 2.f;
        q = {(m.c1.x + m.c0.y) / s, 0.25f * s, (m.c2.y + m.c1.z) / s, (m.c2.x - m.c0.z) / s};
    } else {
        const f32 s = std::sqrt(1.f + m.c2.z - m.c0.x - m.c1.y) * 2.f;
        q = {(m.c2.x + m.c0.z) / s, (m.c2.y + m.c1.z) / s, 0.25f * s, (m.c0.y - m.c1.x) / s};
    }
    return normalize(q);
}

// 각속도 w 로 dt 동안 회전한 쿼터니언 (1차 적분 후 정규화)
[[nodiscard]] inline Quat integrateRotation(Quat q, Vec3 w, f32 dt) noexcept {
    const Quat dq{w.x * dt * 0.5f, w.y * dt * 0.5f, w.z * dt * 0.5f, 0.f};
    const Quat d = dq * q;
    return normalize(Quat{q.x + d.x, q.y + d.y, q.z + d.z, q.w + d.w});
}

// ---------------------------------------------------------------- Transform3
struct Transform3 {
    Vec3 position{};
    Quat rotation{};

    friend constexpr bool operator==(const Transform3&, const Transform3&) noexcept = default;

    [[nodiscard]] static constexpr Transform3 identity() noexcept { return {}; }
    [[nodiscard]] constexpr Vec3 apply(Vec3 p) const noexcept { return rotate(rotation, p) + position; }
    [[nodiscard]] constexpr Vec3 applyInverse(Vec3 p) const noexcept { return rotate(conjugate(rotation), p - position); }
    [[nodiscard]] constexpr Vec3 rotateVec(Vec3 v) const noexcept { return rotate(rotation, v); }
    [[nodiscard]] constexpr Vec3 rotateVecInverse(Vec3 v) const noexcept { return rotate(conjugate(rotation), v); }
};
// a * b: b 를 먼저 (자식 → 부모)
[[nodiscard]] constexpr Transform3 operator*(const Transform3& a, const Transform3& b) noexcept {
    return {a.apply(b.position), a.rotation * b.rotation};
}
[[nodiscard]] constexpr Transform3 inverse(const Transform3& t) noexcept {
    const Quat qi = conjugate(t.rotation);
    return {rotate(qi, -t.position), qi};
}

// ---------------------------------------------------------------- Aabb3
struct Aabb3 {
    Vec3 min{kMaxFloat, kMaxFloat, kMaxFloat};
    Vec3 max{-kMaxFloat, -kMaxFloat, -kMaxFloat};

    friend constexpr bool operator==(const Aabb3&, const Aabb3&) noexcept = default;

    [[nodiscard]] static Aabb3 fromPoint(Vec3 p) noexcept { return {p, p}; }
    [[nodiscard]] static Aabb3 fromCenterExtents(Vec3 c, Vec3 e) noexcept { return {c - e, c + e}; }
    [[nodiscard]] bool valid() const noexcept { return min.x <= max.x && min.y <= max.y && min.z <= max.z; }
    [[nodiscard]] Vec3 center() const noexcept { return (min + max) * 0.5f; }
    [[nodiscard]] Vec3 extents() const noexcept { return (max - min) * 0.5f; }
    [[nodiscard]] f32 surfaceArea() const noexcept {
        const Vec3 d = max - min;
        return 2.f * (d.x * d.y + d.y * d.z + d.z * d.x);
    }
    void include(Vec3 p) noexcept {
        min = minPerElem(min, p);
        max = maxPerElem(max, p);
    }
    void include(const Aabb3& b) noexcept {
        min = minPerElem(min, b.min);
        max = maxPerElem(max, b.max);
    }
    [[nodiscard]] Aabb3 expanded(f32 margin) const noexcept {
        return {min - Vec3{margin, margin, margin}, max + Vec3{margin, margin, margin}};
    }
    [[nodiscard]] bool overlaps(const Aabb3& b) const noexcept {
        return min.x <= b.max.x && max.x >= b.min.x && min.y <= b.max.y && max.y >= b.min.y && min.z <= b.max.z &&
               max.z >= b.min.z;
    }
    [[nodiscard]] bool contains(const Aabb3& b) const noexcept {
        return min.x <= b.min.x && min.y <= b.min.y && min.z <= b.min.z && max.x >= b.max.x && max.y >= b.max.y &&
               max.z >= b.max.z;
    }
    [[nodiscard]] bool contains(Vec3 p) const noexcept {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y && p.z >= min.z && p.z <= max.z;
    }
};
[[nodiscard]] inline Aabb3 unionOf(const Aabb3& a, const Aabb3& b) noexcept {
    return {minPerElem(a.min, b.min), maxPerElem(a.max, b.max)};
}
// 변환된 상자 (local AABB 를 t 로 돌린 뒤의 AABB)
[[nodiscard]] inline Aabb3 transformAabb(const Aabb3& local, const Transform3& t) noexcept {
    const Mat3 r = Mat3::fromQuat(t.rotation);
    const Vec3 c = t.apply(local.center());
    const Vec3 e = local.extents();
    const Vec3 ext{std::fabs(r.c0.x) * e.x + std::fabs(r.c1.x) * e.y + std::fabs(r.c2.x) * e.z,
                   std::fabs(r.c0.y) * e.x + std::fabs(r.c1.y) * e.y + std::fabs(r.c2.y) * e.z,
                   std::fabs(r.c0.z) * e.x + std::fabs(r.c1.z) * e.y + std::fabs(r.c2.z) * e.z};
    return {c - ext, c + ext};
}
// 반직선 [origin, origin + dir * maxT] 과 상자의 교차 (슬랩). 맞으면 진입 t
[[nodiscard]] inline bool rayAabb(Vec3 origin, Vec3 invDir, f32 maxT, const Aabb3& b, f32& tOut) noexcept {
    f32 t0 = 0.f;
    f32 t1 = maxT;
    for (int i = 0; i < 3; ++i) {
        const f32 inv = comp(invDir, i);
        f32 ta = (comp(b.min, i) - comp(origin, i)) * inv;
        f32 tb = (comp(b.max, i) - comp(origin, i)) * inv;
        if (ta > tb) {
            std::swap(ta, tb);
        }
        // NaN (0 × ∞) 은 비교에서 빠진다 — 축에 평행하고 슬랩 경계에 있는 경우
        if (ta > t0) {
            t0 = ta;
        }
        if (tb < t1) {
            t1 = tb;
        }
        if (t0 > t1) {
            return false;
        }
    }
    tOut = t0;
    return true;
}
[[nodiscard]] inline Vec3 safeInverse(Vec3 d) noexcept {
    return {d.x != 0.f ? 1.f / d.x : kMaxFloat, d.y != 0.f ? 1.f / d.y : kMaxFloat, d.z != 0.f ? 1.f / d.z : kMaxFloat};
}

// ---------------------------------------------------------------- 2D
[[nodiscard]] constexpr f32 dot(Vec2 a, Vec2 b) noexcept {
    return a.x * b.x + a.y * b.y;
}
// 2D 외적 (스칼라 z 성분)
[[nodiscard]] constexpr f32 cross(Vec2 a, Vec2 b) noexcept {
    return a.x * b.y - a.y * b.x;
}
// cross(v, s) = (s v.y, −s v.x),  cross(s, v) = (−s v.y, s v.x)
[[nodiscard]] constexpr Vec2 cross(Vec2 v, f32 s) noexcept {
    return {s * v.y, -s * v.x};
}
[[nodiscard]] constexpr Vec2 cross(f32 s, Vec2 v) noexcept {
    return {-s * v.y, s * v.x};
}
[[nodiscard]] constexpr f32 lengthSquared(Vec2 v) noexcept {
    return v.x * v.x + v.y * v.y;
}
[[nodiscard]] inline f32 length(Vec2 v) noexcept {
    return std::sqrt(lengthSquared(v));
}
[[nodiscard]] inline Vec2 normalize(Vec2 v) noexcept {
    const f32 l = length(v);
    return l > 0.f ? v / l : Vec2{};
}
[[nodiscard]] constexpr Vec2 perpLeft(Vec2 v) noexcept {
    return {-v.y, v.x};
}
[[nodiscard]] constexpr Vec2 perpRight(Vec2 v) noexcept {
    return {v.y, -v.x};
}
[[nodiscard]] inline Vec2 minPerElem(Vec2 a, Vec2 b) noexcept {
    return {std::min(a.x, b.x), std::min(a.y, b.y)};
}
[[nodiscard]] inline Vec2 maxPerElem(Vec2 a, Vec2 b) noexcept {
    return {std::max(a.x, b.x), std::max(a.y, b.y)};
}

// 2D 회전 (cos, sin)
struct Rot2 {
    f32 c = 1.f;
    f32 s = 0.f;

    friend constexpr bool operator==(const Rot2&, const Rot2&) noexcept = default;

    [[nodiscard]] static Rot2 fromAngle(f32 radians) noexcept { return {std::cos(radians), std::sin(radians)}; }
    [[nodiscard]] f32 angle() const noexcept { return std::atan2(s, c); }
    [[nodiscard]] constexpr Vec2 apply(Vec2 v) const noexcept { return {c * v.x - s * v.y, s * v.x + c * v.y}; }
    [[nodiscard]] constexpr Vec2 applyInverse(Vec2 v) const noexcept { return {c * v.x + s * v.y, -s * v.x + c * v.y}; }
};
[[nodiscard]] constexpr Rot2 operator*(Rot2 a, Rot2 b) noexcept {
    return {a.c * b.c - a.s * b.s, a.s * b.c + a.c * b.s};
}
[[nodiscard]] constexpr Rot2 inverse(Rot2 r) noexcept {
    return {r.c, -r.s};
}
// 각속도 w 로 dt 회전 후 정규화
[[nodiscard]] inline Rot2 integrateRotation(Rot2 q, f32 w, f32 dt) noexcept {
    const f32 a = w * dt;
    Rot2 r{q.c - a * q.s, q.s + a * q.c};
    const f32 m = std::sqrt(r.c * r.c + r.s * r.s);
    return m > 0.f ? Rot2{r.c / m, r.s / m} : Rot2{};
}

struct Transform2 {
    Vec2 position{};
    Rot2 rotation{};

    friend constexpr bool operator==(const Transform2&, const Transform2&) noexcept = default;

    [[nodiscard]] constexpr Vec2 apply(Vec2 p) const noexcept { return rotation.apply(p) + position; }
    [[nodiscard]] constexpr Vec2 applyInverse(Vec2 p) const noexcept { return rotation.applyInverse(p - position); }
};
[[nodiscard]] constexpr Transform2 operator*(const Transform2& a, const Transform2& b) noexcept {
    return {a.apply(b.position), a.rotation * b.rotation};
}
[[nodiscard]] constexpr Transform2 inverse(const Transform2& t) noexcept {
    const Rot2 ri = inverse(t.rotation);
    return {ri.apply(-t.position), ri};
}

struct Aabb2 {
    Vec2 min{kMaxFloat, kMaxFloat};
    Vec2 max{-kMaxFloat, -kMaxFloat};

    friend constexpr bool operator==(const Aabb2&, const Aabb2&) noexcept = default;

    [[nodiscard]] bool valid() const noexcept { return min.x <= max.x && min.y <= max.y; }
    [[nodiscard]] Vec2 center() const noexcept { return (min + max) * 0.5f; }
    [[nodiscard]] Vec2 extents() const noexcept { return (max - min) * 0.5f; }
    [[nodiscard]] f32 surfaceArea() const noexcept { return 2.f * ((max.x - min.x) + (max.y - min.y)); }
    void include(Vec2 p) noexcept {
        min = minPerElem(min, p);
        max = maxPerElem(max, p);
    }
    void include(const Aabb2& b) noexcept {
        min = minPerElem(min, b.min);
        max = maxPerElem(max, b.max);
    }
    [[nodiscard]] Aabb2 expanded(f32 m) const noexcept { return {min - Vec2{m, m}, max + Vec2{m, m}}; }
    [[nodiscard]] bool overlaps(const Aabb2& b) const noexcept {
        return min.x <= b.max.x && max.x >= b.min.x && min.y <= b.max.y && max.y >= b.min.y;
    }
    [[nodiscard]] bool contains(const Aabb2& b) const noexcept {
        return min.x <= b.min.x && min.y <= b.min.y && max.x >= b.max.x && max.y >= b.max.y;
    }
    [[nodiscard]] bool contains(Vec2 p) const noexcept {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y;
    }
};
[[nodiscard]] inline Aabb2 unionOf(const Aabb2& a, const Aabb2& b) noexcept {
    return {minPerElem(a.min, b.min), maxPerElem(a.max, b.max)};
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
