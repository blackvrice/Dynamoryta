#pragma once
// 내부 전용: 3D 볼록 지지 함수 · GJK 거리 · EPA 침투 · 보수적 전진 (선형 쓸기).
//
// 둥근 모양은 "핵심 (core) 모양 + 반지름" 으로 다룬다: 구 = 점 + r, 캡슐 = 선분 + r. GJK 는 핵심끼리 거리를 구하고
// 반지름을 뺀다 → 둥근 모양끼리의 거리가 정확하다 (얕은 접촉에서 EPA 가 필요 없다).
// 법선 규약: normal 은 A 에서 B 쪽. separation < 0 이면 침투.

#include <dynamoryta/collision/Shape3D.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail {

struct Convex3 {
    enum class Kind : u8 { Point, Segment, Box, Cylinder, Polyhedron, Triangle };
    Kind kind = Kind::Point;
    Transform3 xf{};                         // 월드 (또는 공통 기준 좌표)
    Vec3 v0{}, v1{}, v2{};                   // 선분 끝점 · 삼각형 정점 · 상자 반 길이 (v0) — 로컬
    f32 halfHeight = 0.f;                    // 원기둥
    f32 cylRadius = 0.f;                     // 원기둥
    const ConvexPolyhedron* poly = nullptr;  // Box · Polyhedron
    f32 radius = 0.f;                        // 둥근 반지름

    [[nodiscard]] Vec3 supportLocal(Vec3 d) const noexcept;
    [[nodiscard]] Vec3 support(Vec3 dWorld) const noexcept { return xf.apply(supportLocal(xf.rotateVecInverse(dWorld))); }
    [[nodiscard]] Vec3 centerWorld() const noexcept;
};

// 볼록 모양 (Sphere · Box · Capsule · Cylinder · ConvexHull) 을 Convex3 로
[[nodiscard]] Convex3 makeConvex(const Shape3D& shape, const Transform3& xf) noexcept;
[[nodiscard]] Convex3 makeTriangle(Vec3 a, Vec3 b, Vec3 c, const Transform3& xf) noexcept;
[[nodiscard]] Convex3 makePoint(Vec3 p) noexcept;

struct GjkResult {
    bool overlap = false;   // 핵심 모양이 겹친다 (거리 0)
    f32 distance = 0.f;     // 핵심 사이 거리 (overlap 이면 0)
    Vec3 pointA{};          // 핵심 위의 가장 가까운 점
    Vec3 pointB{};
    // 내부: 마지막 단체 (EPA 시작용)
    Vec3 simplexA[4]{};
    Vec3 simplexB[4]{};
    int simplexCount = 0;
};

[[nodiscard]] GjkResult gjkDistance(const Convex3& a, const Convex3& b) noexcept;

struct PenetrationResult {
    bool valid = false;
    Vec3 normal{};   // A → B
    f32 depth = 0.f; // 핵심 침투 깊이 (≥ 0)
    Vec3 pointA{};
    Vec3 pointB{};
};
// 핵심이 겹칠 때 (gjk.overlap) 최소 침투 방향 · 깊이
[[nodiscard]] PenetrationResult epaPenetration(const Convex3& a, const Convex3& b, const GjkResult& gjk) noexcept;

// 반지름까지 포함한 거리 질의: separation (음수 = 침투), 법선 A → B, 표면 위의 점
struct ConvexDistance {
    bool valid = false;
    f32 separation = 0.f;
    Vec3 normal{};
    Vec3 pointA{};
    Vec3 pointB{};
};
[[nodiscard]] ConvexDistance convexDistance(const Convex3& a, const Convex3& b) noexcept;

// A 를 delta 만큼 평행 이동할 때 B 와 처음 닿는 비율 t ∈ [0, 1]. 시작에 겹치면 t = 0 (initialOverlap).
struct CastResult {
    bool hit = false;
    bool initialOverlap = false;
    f32 t = 1.f;
    Vec3 normal{}; // A → B (닿는 순간)
    Vec3 point{};  // B 표면 위
};
[[nodiscard]] CastResult castConvex(const Convex3& a, Vec3 delta, const Convex3& b, f32 tolerance = 1.0e-3f) noexcept;

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail
