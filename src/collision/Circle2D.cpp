// 2D 원 충돌 커널. Sandbox (Genesyra) core/systems/CollisionSystem.cpp · core/script/ScriptHost.cpp 에서 추출 —
// 식과 연산 순서를 그대로 둔다 (Circle2D.hpp 머리말).

#include <dynamoryta/collision/Circle2D.hpp>

#include <algorithm>
#include <cmath>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

CircleOverlap circleOverlapPush(Vec2 selfPos, f32 selfRadius, u64 selfKey, Vec2 otherPos, f32 otherRadius,
                                u64 otherKey) noexcept {
    CircleOverlap out;
    const Vec2 d = selfPos - otherPos;
    const f32 rsum = selfRadius + otherRadius;
    const f32 d2 = d.lengthSquared();
    if (d2 >= rsum * rsum) {
        return out;
    }
    out.overlapping = true;
    const f32 dist = std::sqrt(d2);
    const Vec2 n = dist > 1.0e-6f ? d / dist : Vec2{selfKey < otherKey ? -1.f : 1.f, 0.f};
    out.push = n * ((rsum - dist) * 0.5f);
    return out;
}

Vec2 resolveCircleTiles(Vec2 pos, f32 r, SolidTileFn isSolid, void* user) noexcept {
    const i32 tx0 = static_cast<i32>(std::floor(pos.x - r));
    const i32 ty0 = static_cast<i32>(std::floor(pos.y - r));
    const i32 tx1 = static_cast<i32>(std::floor(pos.x + r));
    const i32 ty1 = static_cast<i32>(std::floor(pos.y + r));
    for (i32 y = ty0; y <= ty1; ++y) {
        for (i32 x = tx0; x <= tx1; ++x) {
            if (!isSolid(user, x, y)) {
                continue;
            }
            const f32 x0 = static_cast<f32>(x);
            const f32 y0 = static_cast<f32>(y);
            const Vec2 closest{std::clamp(pos.x, x0, x0 + 1.f), std::clamp(pos.y, y0, y0 + 1.f)};
            const Vec2 d = pos - closest;
            const f32 d2 = d.lengthSquared();
            if (d2 >= r * r) {
                continue;
            }
            if (d2 > 1.0e-12f) {
                const f32 dist = std::sqrt(d2);
                pos = pos + d / dist * (r - dist);
            } else {
                // 중심이 타일 안: 가장 가까운 변으로 (동점은 왼 · 오른 · 아래 · 위 순)
                const f32 left = pos.x - x0;
                const f32 right = x0 + 1.f - pos.x;
                const f32 down = pos.y - y0;
                const f32 up = y0 + 1.f - pos.y;
                const f32 m = std::min({left, right, down, up});
                if (m == left) {
                    pos.x = x0 - r;
                } else if (m == right) {
                    pos.x = x0 + 1.f + r;
                } else if (m == down) {
                    pos.y = y0 - r;
                } else {
                    pos.y = y0 + 1.f + r;
                }
            }
        }
    }
    return pos;
}

std::optional<f64> sweepCircle(f64 x0, f64 y0, f64 dx, f64 dy, f64 centerX, f64 centerY, f64 r) noexcept {
    // |p0 + t·d − c|² = r² 의 작은 근 (시작점이 원 안이면 t = 0)
    const f64 fx = x0 - centerX;
    const f64 fy = y0 - centerY;
    const f64 cc = fx * fx + fy * fy - r * r;
    f64 t = 0.0;
    if (cc > 0.0) {
        const f64 a = dx * dx + dy * dy;
        const f64 b = 2.0 * (fx * dx + fy * dy);
        const f64 disc = b * b - 4.0 * a * cc;
        if (a == 0.0 || disc < 0.0) {
            return std::nullopt;
        }
        t = (-b - std::sqrt(disc)) / (2.0 * a);
        if (t < 0.0 || t > 1.0) {
            return std::nullopt;
        }
    }
    return t;
}

bool circlesTouch(f64 x, f64 y, f64 r, f64 cx, f64 cy, f64 cr) noexcept {
    const f64 dx = cx - x;
    const f64 dy = cy - y;
    const f64 rr = r + cr;
    return !(dx * dx + dy * dy > rr * rr);
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
