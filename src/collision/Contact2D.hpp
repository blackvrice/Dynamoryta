#pragma once
// 내부 전용: 2D 협역 충돌 검출(Narrow Phase) 및 질의 기하 함수.
// 법선 규약: normal 은 A → B 단위 벡터. separation < 0 이면 침투.

#include <dynamoryta/collision/Contact.hpp>
#include <dynamoryta/collision/Shape2D.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail {

struct ContactPoint2Local {
    Vec2 pointA{};
    Vec2 pointB{};
    f32 separation = 0.f;
    u32 feature = 0;
};

struct Manifold2 {
    Vec2 normal{};
    ContactPoint2Local points[kMaxContactPoints2D]{};
    u32 count = 0;
};

// 두 2D 단일 도형 충돌 검출 (Compound 는 호출자가 분해)
bool collideShapes2D(const Shape2D& a, const Transform2& xfA, const Shape2D& b, const Transform2& xfB,
                     f32 speculative, Manifold2& out) noexcept;

// 2D 도형 광선 교차 (t ∈ [0, maxT])
struct RayHit2Local {
    bool hit = false;
    f32 t = 0.f;
    Vec2 point{};
    Vec2 normal{};
};
[[nodiscard]] RayHit2Local raycastShape2D(const Shape2D& shape, const Transform2& xf, Vec2 origin, Vec2 dir,
                                          f32 maxT) noexcept;

// 2D 도형과 점 사이의 최근접점
struct ClosestPoint2Local {
    Vec2 point{};
    f32 distance = 0.f;
};
[[nodiscard]] ClosestPoint2Local closestPointShape2D(const Shape2D& shape, const Transform2& xf, Vec2 query) noexcept;

// 2D 점 포함 검사
[[nodiscard]] bool pointInShape2D(const Shape2D& shape, const Transform2& xf, Vec2 query) noexcept;

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail
