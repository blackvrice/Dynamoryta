// Broad Phase (DynamicTree2D / DynamicTree3D) 단위 및 Brute Force 완전성 검증 테스트.

#include <doctest/doctest.h>

#include <algorithm>
#include <set>
#include <vector>

#include <dynamoryta/spatial/BroadPhase.hpp>

using namespace dynamoryta;

namespace {
// 결정론적 선형 합동 난수기 (테스트 전용)
struct Lcg {
    u32 state = 123456789u;
    f32 nextFloat(f32 lo, f32 hi) noexcept {
        state = state * 1664525u + 1013904223u;
        const f32 u = static_cast<f32>((state >> 8) & 0x00FF'FFFFu) / static_cast<f32>(0x0100'0000u);
        return lo + (hi - lo) * u;
    }
};
} // namespace

TEST_CASE("broadphase2d: DynamicTree2D matches brute force with zero missed pairs and no duplicates") {
    DynamicTree2D tree(64);
    Lcg rng{42u};
    constexpr u32 kCount = 200;
    std::vector<Aabb2> tight(kCount);
    std::vector<i32> proxies(kCount);

    for (u32 i = 0; i < kCount; ++i) {
        const Vec2 c{rng.nextFloat(-20.f, 20.f), rng.nextFloat(-20.f, 20.f)};
        const Vec2 e{rng.nextFloat(0.2f, 2.0f), rng.nextFloat(0.2f, 2.0f)};
        tight[i] = {c - e, c + e};
        proxies[i] = tree.insertProxy(tight[i], i, 0.1f);
    }
    CHECK(tree.proxyCount() == kCount);

    // 일부 프록시 이동 및 제거 후 재검증
    for (u32 i = 0; i < 40; ++i) {
        const Vec2 delta{rng.nextFloat(-3.f, 3.f), rng.nextFloat(-3.f, 3.f)};
        tight[i] = {tight[i].min + delta, tight[i].max + delta};
        tree.updateProxy(proxies[i], tight[i], delta, 0.1f);
    }

    std::vector<BroadPhasePair> pairs;
    tree.computeAllPairs(pairs);

    // 중복 검사
    std::set<std::pair<u32, u32>> pairSet;
    for (const auto& p : pairs) {
        CHECK(p.proxyA < p.proxyB);
        const u32 a = std::min(p.userDataA, p.userDataB);
        const u32 b = std::max(p.userDataA, p.userDataB);
        CHECK(pairSet.insert({a, b}).second);
    }

    // Brute Force 기준과 비교: 실제 겹치는 모든 쌍이 후보에 포함되어야 함
    u32 bruteCount = 0;
    for (u32 i = 0; i < kCount; ++i) {
        for (u32 j = i + 1; j < kCount; ++j) {
            if (tight[i].overlaps(tight[j])) {
                ++bruteCount;
                CHECK(pairSet.contains({i, j}));
            }
        }
    }
    CHECK(bruteCount > 0);

    // Rebuild 후에도 동일한 완전성 유지
    tree.rebuild();
    tree.computeAllPairs(pairs);
    pairSet.clear();
    for (const auto& p : pairs) {
        pairSet.insert({std::min(p.userDataA, p.userDataB), std::max(p.userDataA, p.userDataB)});
    }
    for (u32 i = 0; i < kCount; ++i) {
        for (u32 j = i + 1; j < kCount; ++j) {
            if (tight[i].overlaps(tight[j])) {
                CHECK(pairSet.contains({i, j}));
            }
        }
    }
}

TEST_CASE("broadphase3d: DynamicTree3D matches brute force with zero missed pairs and supports raycast") {
    DynamicTree3D tree(64);
    Lcg rng{99u};
    constexpr u32 kCount = 200;
    std::vector<Aabb3> tight(kCount);
    std::vector<i32> proxies(kCount);

    for (u32 i = 0; i < kCount; ++i) {
        const Vec3 c{rng.nextFloat(-15.f, 15.f), rng.nextFloat(-15.f, 15.f), rng.nextFloat(-15.f, 15.f)};
        const Vec3 e{rng.nextFloat(0.3f, 2.0f), rng.nextFloat(0.3f, 2.0f), rng.nextFloat(0.3f, 2.0f)};
        tight[i] = Aabb3::fromCenterExtents(c, e);
        proxies[i] = tree.insertProxy(tight[i], i, 0.1f);
    }
    CHECK(tree.proxyCount() == kCount);

    std::vector<BroadPhasePair> pairs;
    tree.computeAllPairs(pairs);
    std::set<std::pair<u32, u32>> pairSet;
    for (const auto& p : pairs) {
        CHECK(p.proxyA < p.proxyB);
        CHECK(pairSet.insert({std::min(p.userDataA, p.userDataB), std::max(p.userDataA, p.userDataB)}).second);
    }

    u32 bruteCount = 0;
    for (u32 i = 0; i < kCount; ++i) {
        for (u32 j = i + 1; j < kCount; ++j) {
            if (tight[i].overlaps(tight[j])) {
                ++bruteCount;
                CHECK(pairSet.contains({i, j}));
            }
        }
    }
    CHECK(bruteCount > 0);

    // 원점 통과 광선 질의 검증
    const i32 target = tree.insertProxy(Aabb3::fromCenterExtents({5.f, 0.f, 0.f}, {1.f, 1.f, 1.f}), 999u, 0.05f);
    bool hitTarget = false;
    tree.raycast({0.f, 0.f, 0.f}, {1.f, 0.f, 0.f}, 20.f, [&](i32 pid, u32 ud, f32&) {
        if (pid == target && ud == 999u) {
            hitTarget = true;
        }
        return true;
    });
    CHECK(hitTarget);
    tree.removeProxy(target);
    CHECK(tree.proxyCount() == kCount);
}
