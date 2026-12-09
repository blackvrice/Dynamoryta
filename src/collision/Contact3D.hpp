#pragma once
// 내부 전용: 3D 접촉 다양체 생성 (좁은 단계의 잎 쌍).
//
// 경로
//   구 · 캡슐끼리          해석식 (캡슐이 나란하면 두 점)
//   구 – 상자              해석식
//   상자 · 볼록 껍질 · 삼각형끼리   SAT (면 · 모서리 축) + 기준 면 자르기 (최대 4 점으로 줄임)
//   캡슐 – 다면체          GJK 법선 + 면이 나란하면 선분을 면에 잘라 두 점
//   평면 – 모든 볼록       평면 아래 정점
//   원기둥이 낀 그 밖      GJK/EPA 한 점 (incremental — 세계가 프레임마다 점을 쌓아 다양체를 만든다)
// 법선은 A → B, separation < 0 이면 침투. speculative 이하의 분리면 접촉으로 낸다 (투기적 접촉).

#include "collision/Gjk3D.hpp"

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail {

inline constexpr int kMaxManifoldPoints = 4;

struct ContactPoint3 {
    Vec3 pointA{}; // 월드, A 표면
    Vec3 pointB{}; // 월드, B 표면
    f32 separation = 0.f;
    u32 feature = 0;
};

struct Manifold3 {
    Vec3 normal{};
    ContactPoint3 points[kMaxManifoldPoints];
    int count = 0;
    bool incremental = false; // 한 점 경로 — 이전 점과 합쳐 다양체를 만든다
};

// 볼록 잎끼리. 접촉이 있으면 true
bool collideConvex(const Convex3& a, const Convex3& b, f32 speculative, Manifold3& out);
// A = 평면 (월드 법선 n, dot(n, p) = d), B = 볼록
bool collidePlane(Vec3 n, f32 d, const Convex3& b, f32 speculative, Manifold3& out);
// 점 배열을 4 개로 줄인다 (가장 깊은 점 · 가장 먼 점 · 가장 큰 삼각형 · 넓이를 가장 늘리는 점)
int reduceManifold(const ContactPoint3* in, int count, Vec3 normal, ContactPoint3* out);
void flipManifold(Manifold3& m);

// 선분 두 개의 최근접점 (Ericson 5.1.9)
void closestSegmentSegment(Vec3 p1, Vec3 q1, Vec3 p2, Vec3 q2, f32& s, f32& t, Vec3& c1, Vec3& c2);

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail
