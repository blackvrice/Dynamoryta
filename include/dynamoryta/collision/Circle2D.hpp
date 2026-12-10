#pragma once
// 2D 원 충돌 커널 (collision 모듈). Sandbox (Genesyra) 의 단계 16 CollisionSystem · ctx.raycast · ctx.shapeCast ·
// ctx.overlap 에서 추출했다 — 같은 입력에 비트 단위로 같은 결과를 낸다 (Sandbox 골든 WorldHash 가 바뀌지 않는다).
// 계산 식 · 연산 순서 · 정밀도 (f32 / f64) 를 바꾸면 그 호환이 깨진다: 새 동작은 새 함수로 더한다.
//
// 스레드 안전: 상태 없는 함수. 여러 스레드에서 동시에 불러도 된다.
//
//   Vec2 push{};
//   for (const auto& other : neighbours)          // 순서가 결과에 들어간다 (f32 덧셈) — 호출자가 결정적 순서로
//       if (shouldCollide(selfFilter, other.filter))
//           push = push + circleOverlapPush(self.pos, self.r, self.key, other.pos, other.r, other.key).push;

#include <optional>

#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Types.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

struct CircleOverlap {
    bool overlapping = false; // 중심 거리² < (ra + rb)² (닿기만 하면 겹침이 아니다)
    Vec2 push{};              // self 를 밀어낼 양 = 바깥 방향 × 겹친 깊이의 반 (상대도 같은 식으로 반대 방향)
};

// self (중심 selfPos, 반지름 selfRadius) 와 other 의 겹침. 두 중심이 거의 같으면 (거리 ≤ 1e−6) 키가 작은 쪽이 −x,
// 큰 쪽이 +x 로 (결정적). 키는 같은 월드에서 몸체마다 달라야 한다 (Sandbox 는 saveId).
[[nodiscard]] DYNAMORYTA_API CircleOverlap circleOverlapPush(Vec2 selfPos, f32 selfRadius, u64 selfKey, Vec2 otherPos,
                                                            f32 otherRadius, u64 otherKey) noexcept;

// 타일 격자 지형: isSolid(user, x, y) 가 true 인 타일 [x, x+1) × [y, y+1) 은 들어갈 수 없다.
using SolidTileFn = bool (*)(void* user, i32 tileX, i32 tileY);

// 원 (pos, radius) 을 막힌 타일 밖으로 민다. 원의 상자에 걸친 타일을 (y, x) 오름차순으로 한 번씩 본다.
// 중심이 타일 안이면 가장 가까운 변으로 (동점은 왼 · 오른 · 아래 · 위 순). 결과 위치를 돌려준다.
[[nodiscard]] DYNAMORYTA_API Vec2 resolveCircleTiles(Vec2 pos, f32 radius, SolidTileFn isSolid, void* user) noexcept;

// 선분 p0 → p0 + d (f64) 가 원 (center, radius) 에 처음 닿는 t ∈ [0, 1]. 시작점이 원 안 (경계 제외) 이면 0.
// 닿지 않거나 d = 0 이고 밖이면 nullopt. 반지름 R 의 원 쓸기 = radius 에 R 을 더한 호출 (민코프스키 합).
[[nodiscard]] DYNAMORYTA_API std::optional<f64> sweepCircle(f64 x0, f64 y0, f64 dx, f64 dy, f64 centerX, f64 centerY,
                                                           f64 radius) noexcept;

// 원 (x, y, r) 과 원 (cx, cy, cr) 이 겹치거나 닿는가 (f64, 경계 포함)
[[nodiscard]] DYNAMORYTA_API bool circlesTouch(f64 x, f64 y, f64 r, f64 cx, f64 cy, f64 cr) noexcept;

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
