// Sandbox (Genesyra) 호환: 추출 전 원본 식 (아래 oracle — Sandbox 7c81b5e 의 CollisionSystem.cpp · ScriptHost.cpp ·
// SimulationWorld.cpp 에서 그대로 옮김) 과 Dynamoryta 함수가 같은 입력에 비트 단위로 같은 값을 내는지 본다.

#include <doctest/doctest.h>

#include <algorithm>
#include <bit>
#include <cmath>
#include <random>
#include <vector>

#include <dynamoryta/collision/Circle2D.hpp>
#include <dynamoryta/dynamics/VelocityCommand2D.hpp>

using namespace dynamoryta;

namespace oracle {

// CollisionSystem.cpp readPass 의 한 이웃 처리
bool overlapPush(Vec2 itPos, f32 itR, u64 itId, Vec2 oPos, f32 oR, u64 oId, Vec2& push) {
    const Vec2 d = itPos - oPos;
    const f32 rsum = itR + oR;
    const f32 d2 = d.lengthSquared();
    if (d2 >= rsum * rsum) {
        return false;
    }
    const f32 dist = std::sqrt(d2);
    const Vec2 n = dist > 1.0e-6f ? d / dist : Vec2{itId < oId ? -1.f : 1.f, 0.f};
    push = push + n * ((rsum - dist) * 0.5f);
    return true;
}

struct Grid {
    i32 w, h;
    std::vector<u8> cost;
    bool containsTile(i32 x, i32 y) const { return x >= 0 && y >= 0 && x < w && y < h; }
    u8 moveCostAt(i32 x, i32 y) const { return cost[static_cast<usize>(y * w + x)]; }
};

// CollisionSystem.cpp resolveTerrain
Vec2 resolveTerrain(const Grid& grid, Vec2 pos, f32 r) {
    const Vec2 a{pos.x - r, pos.y - r};
    const Vec2 b{pos.x + r, pos.y + r};
    const i32 t0x = static_cast<i32>(std::floor(a.x)), t0y = static_cast<i32>(std::floor(a.y));
    const i32 t1x = static_cast<i32>(std::floor(b.x)), t1y = static_cast<i32>(std::floor(b.y));
    for (i32 y = t0y; y <= t1y; ++y) {
        for (i32 x = t0x; x <= t1x; ++x) {
            if (!grid.containsTile(x, y) || grid.moveCostAt(x, y) != 0) {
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

// ScriptHost::sweep 의 후보 하나 (t, 맞았는가)
bool sweep(f64 x0, f64 y0, f64 dx, f64 dy, Vec2 pos, f64 r, f64& tOut) {
    const f64 fx = x0 - static_cast<f64>(pos.x);
    const f64 fy = y0 - static_cast<f64>(pos.y);
    const f64 cc = fx * fx + fy * fy - r * r;
    f64 t = 0.0;
    if (cc > 0.0) {
        const f64 a = dx * dx + dy * dy;
        const f64 b = 2.0 * (fx * dx + fy * dy);
        const f64 disc = b * b - 4.0 * a * cc;
        if (a == 0.0 || disc < 0.0) {
            return false;
        }
        t = (-b - std::sqrt(disc)) / (2.0 * a);
        if (t < 0.0 || t > 1.0) {
            return false;
        }
    }
    tOut = t;
    return true;
}

// ScriptHost::overlap 의 후보 하나
bool overlap(f64 x, f64 y, f64 r, Vec2 pos, f32 cr) {
    const f64 dx = static_cast<f64>(pos.x) - x;
    const f64 dy = static_cast<f64>(pos.y) - y;
    const f64 rr = r + static_cast<f64>(cr);
    return !(dx * dx + dy * dy > rr * rr);
}

} // namespace oracle

namespace {

bool same(f32 a, f32 b) {
    return std::bit_cast<u32>(a) == std::bit_cast<u32>(b);
}
bool same(Vec2 a, Vec2 b) {
    return same(a.x, b.x) && same(a.y, b.y);
}

} // namespace

TEST_CASE("compat: circle overlap push is bit-identical to Sandbox CollisionSystem") {
    std::mt19937 rng(12345);
    std::uniform_real_distribution<f32> pos(-4.f, 4.f);
    std::uniform_real_distribution<f32> rad(0.01f, 2.f);
    int overlaps = 0;
    for (int i = 0; i < 200000; ++i) {
        const Vec2 a{pos(rng), pos(rng)};
        Vec2 b{pos(rng), pos(rng)};
        if (i % 50 == 0) {
            b = a; // 같은 위치 (결정적 방향)
        }
        const f32 ra = rad(rng), rb = rad(rng);
        const u64 ka = rng(), kb = rng();
        Vec2 expected{0.25f, -0.5f};
        const bool hit = oracle::overlapPush(a, ra, ka, b, rb, kb, expected);
        const CircleOverlap got = circleOverlapPush(a, ra, ka, b, rb, kb);
        REQUIRE(hit == got.overlapping);
        if (hit) {
            ++overlaps;
            REQUIRE(same(Vec2{0.25f, -0.5f} + got.push, expected));
        }
    }
    CHECK(overlaps > 1000);
}

TEST_CASE("compat: same-position circles push apart by key order") {
    const CircleOverlap lo = circleOverlapPush({1.f, 1.f}, 0.5f, 3, {1.f, 1.f}, 0.5f, 7);
    const CircleOverlap hi = circleOverlapPush({1.f, 1.f}, 0.5f, 7, {1.f, 1.f}, 0.5f, 3);
    CHECK(lo.push.x == doctest::Approx(-0.5f));
    CHECK(hi.push.x == doctest::Approx(0.5f));
    CHECK_FALSE(circleOverlapPush({0.f, 0.f}, 0.5f, 1, {1.f, 0.f}, 0.5f, 2).overlapping); // 닿기만
}

TEST_CASE("compat: tile push-out is bit-identical to Sandbox resolveTerrain") {
    oracle::Grid grid{16, 16, std::vector<u8>(256, 1)};
    std::mt19937 rng(777);
    for (auto& c : grid.cost) {
        c = (rng() % 4 == 0) ? 0 : 1;
    }
    struct Ctx {
        const oracle::Grid* g;
    } ctx{&grid};
    const SolidTileFn solid = [](void* user, i32 x, i32 y) {
        const auto* g = static_cast<Ctx*>(user)->g;
        return g->containsTile(x, y) && g->moveCostAt(x, y) == 0;
    };
    std::uniform_real_distribution<f32> pos(-1.f, 17.f);
    std::uniform_real_distribution<f32> rad(0.01f, 2.f);
    int moved = 0;
    for (int i = 0; i < 100000; ++i) {
        Vec2 p{pos(rng), pos(rng)};
        if (i % 97 == 0) {
            p = {std::floor(p.x) + 0.5f, std::floor(p.y) + 0.5f}; // 타일 중심 (안쪽 경로)
        }
        const f32 r = rad(rng);
        const Vec2 expected = oracle::resolveTerrain(grid, p, r);
        const Vec2 got = resolveCircleTiles(p, r, solid, &ctx);
        REQUIRE(same(expected, got));
        moved += expected == p ? 0 : 1;
    }
    CHECK(moved > 1000);
}

TEST_CASE("compat: sweep and overlap are bit-identical to Sandbox raycast / shapeCast / overlap") {
    std::mt19937 rng(4242);
    std::uniform_real_distribution<f64> coord(-20.0, 20.0);
    std::uniform_real_distribution<f32> cpos(-20.f, 20.f);
    std::uniform_real_distribution<f64> rad(0.0, 5.0);
    int hits = 0;
    for (int i = 0; i < 200000; ++i) {
        const f64 x0 = coord(rng), y0 = coord(rng);
        f64 x1 = coord(rng), y1 = coord(rng);
        if (i % 101 == 0) {
            x1 = x0, y1 = y0; // 길이 0
        }
        const Vec2 c{cpos(rng), cpos(rng)};
        const f64 r = rad(rng);
        f64 tExpected = -1.0;
        const bool hit = oracle::sweep(x0, y0, x1 - x0, y1 - y0, c, r, tExpected);
        const auto got = sweepCircle(x0, y0, x1 - x0, y1 - y0, static_cast<f64>(c.x), static_cast<f64>(c.y), r);
        REQUIRE(hit == got.has_value());
        if (hit) {
            ++hits;
            REQUIRE(std::bit_cast<u64>(tExpected) == std::bit_cast<u64>(*got));
        }
        const f32 cr = static_cast<f32>(rad(rng));
        REQUIRE(oracle::overlap(x0, y0, r, c, cr) ==
                circlesTouch(x0, y0, r, static_cast<f64>(c.x), static_cast<f64>(c.y), static_cast<f64>(cr)));
    }
    CHECK(hits > 1000);
}

TEST_CASE("compat: velocity commands match Sandbox applyPhysicsCommands") {
    const f32 dt = 1.0f / 30.0f;
    const Vec2 v{1.25f, -3.5f};
    const Vec2 value{0.3f, 7.1f};
    CHECK(same(applyVelocityCommand(v, VelocityCommandKind::Force, value, dt), v + value * dt));
    CHECK(same(applyVelocityCommand(v, VelocityCommandKind::Impulse, value, dt), v + value));
    CHECK(same(applyVelocityCommand(v, VelocityCommandKind::SetVelocity, value, dt), value));
}
