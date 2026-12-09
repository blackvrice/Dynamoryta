#pragma once
// 내부 전용: 볼록 껍질 계산 · 다면체 마무리 (모서리 목록 · 방향 · 중심).

#include <span>

#include <dynamoryta/collision/Shape3D.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail {

[[nodiscard]] Result<ConvexPolyhedron> buildConvexHull(std::span<const Vec3> points);
// faces · faceIndices · vertices 가 채워진 다면체에 edges · edgeDirections · centroid 를 채운다
void finalizePolyhedron(ConvexPolyhedron& poly);

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail
