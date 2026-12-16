#pragma once
// 내부 전용: Physics Island 구축 및 Small Island Batching (island 모듈).
//
// 핵심 불변식:
//   1. 서로 다른 Island 는 공유하는 Dynamic Body 가 0 개이므로, 병렬 Island Solver 에서
//      데이터 경합(Data Race) 없이 동시에 풀 수 있다.
//   2. Static / Kinematic Body 를 공유한다는 이유만으로 무관한 Dynamic Body 들이 합쳐지지 않는다.
//   3. 각 Island 내부 제약조건은 입력 제약조건(정규화된 Pair 순서)의 상대 순서를 유지하여,
//      워커 수와 무관하게 100% 결정론적 결과를 보장한다.

#include <algorithm>
#include <vector>

#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Types.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail {

struct IslandRange {
    u32 bodyOffset = 0;
    u32 bodyCount = 0;
    u32 constraintOffset = 0;
    u32 constraintCount = 0;
};

struct IslandBatch {
    u32 firstIsland = 0;
    u32 islandCount = 0;
    u32 totalConstraints = 0;
};

struct IslandBuildResult {
    std::vector<u32> islandBodies;      // dense body indices
    std::vector<u32> islandConstraints; // constraint indices
    std::vector<IslandRange> islands;
    std::vector<IslandBatch> batches;
    std::vector<u32> parent;
    std::vector<u32> rootToIsland;
    std::vector<u32> bodyCounts;
    std::vector<u32> constraintCounts;
    std::vector<u32> bodyCursors;
    std::vector<u32> constraintCursors;

    // constraintEndpoints(ci) -> {denseA, denseB, isDynA, isDynB}
    template <class IsDynamicFn, class ConstraintEndpointsFn>
    void build(u32 bodyCount, u32 constraintCount, IsDynamicFn&& isDynamic,
               ConstraintEndpointsFn&& constraintEndpoints, u32 batchTargetConstraints = 32) {
        islands.clear();
        batches.clear();
        islandBodies.clear();
        islandConstraints.clear();
        if (bodyCount == 0) {
            return;
        }

        // 1) Union-Find 초기화 (Dynamic Body 만 병합 대상)
        parent.resize(bodyCount);
        for (u32 i = 0; i < bodyCount; ++i) {
            parent[i] = i;
        }
        auto findRoot = [&](u32 x) noexcept -> u32 {
            while (parent[x] != x) {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        };

        for (u32 ci = 0; ci < constraintCount; ++ci) {
            const auto ep = constraintEndpoints(ci);
            if (ep.isDynA && ep.isDynB) {
                u32 ra = findRoot(ep.idxA);
                u32 rb = findRoot(ep.idxB);
                if (ra != rb) {
                    // 항상 더 작은 인덱스를 루트로 삼아 결정론적 구조 유지
                    if (ra < rb) {
                        parent[rb] = ra;
                    } else {
                        parent[ra] = rb;
                    }
                }
            }
        }

        // 2) 루트 → Island ID 매핑 (Body 인덱스 오름차순으로 결정론적 할당)
        constexpr u32 kInvalid = 0xFFFF'FFFFu;
        rootToIsland.assign(bodyCount, kInvalid);
        bodyCounts.clear();
        constraintCounts.clear();

        for (u32 i = 0; i < bodyCount; ++i) {
            if (!isDynamic(i)) {
                continue;
            }
            const u32 r = findRoot(i);
            u32 isl = rootToIsland[r];
            if (isl == kInvalid) {
                isl = static_cast<u32>(bodyCounts.size());
                rootToIsland[r] = isl;
                bodyCounts.push_back(0);
                constraintCounts.push_back(0);
            }
            ++bodyCounts[isl];
        }

        const u32 islandCount = static_cast<u32>(bodyCounts.size());
        if (islandCount == 0) {
            return;
        }

        // 3) 각 제약조건이 속할 Island 집계
        for (u32 ci = 0; ci < constraintCount; ++ci) {
            const auto ep = constraintEndpoints(ci);
            u32 dynIdx = kInvalid;
            if (ep.isDynA) {
                dynIdx = ep.idxA;
            } else if (ep.isDynB) {
                dynIdx = ep.idxB;
            }
            if (dynIdx == kInvalid) {
                continue;
            }
            const u32 isl = rootToIsland[findRoot(dynIdx)];
            if (isl != kInvalid) {
                ++constraintCounts[isl];
            }
        }

        // 4) Prefix Sum 으로 밀집 배열 오프셋 확정
        islands.resize(islandCount);
        bodyCursors.resize(islandCount);
        constraintCursors.resize(islandCount);
        u32 bOff = 0;
        u32 cOff = 0;
        for (u32 isl = 0; isl < islandCount; ++isl) {
            islands[isl] = {bOff, bodyCounts[isl], cOff, constraintCounts[isl]};
            bodyCursors[isl] = bOff;
            constraintCursors[isl] = cOff;
            bOff += bodyCounts[isl];
            cOff += constraintCounts[isl];
        }
        islandBodies.resize(bOff);
        islandConstraints.resize(cOff);

        for (u32 i = 0; i < bodyCount; ++i) {
            if (!isDynamic(i)) {
                continue;
            }
            const u32 isl = rootToIsland[findRoot(i)];
            islandBodies[bodyCursors[isl]++] = i;
        }
        for (u32 ci = 0; ci < constraintCount; ++ci) {
            const auto ep = constraintEndpoints(ci);
            u32 dynIdx = kInvalid;
            if (ep.isDynA) {
                dynIdx = ep.idxA;
            } else if (ep.isDynB) {
                dynIdx = ep.idxB;
            }
            if (dynIdx == kInvalid) {
                continue;
            }
            const u32 isl = rootToIsland[findRoot(dynIdx)];
            if (isl != kInvalid) {
                islandConstraints[constraintCursors[isl]++] = ci;
            }
        }

        // 5) Small Island Batching (제약조건이 있는 Island 들을 작업 단위로 묶어 JobSystem 오버헤드 최소화)
        u32 i = 0;
        while (i < islandCount) {
            IslandBatch batch{i, 0, 0};
            while (i < islandCount) {
                const u32 cCnt = islands[i].constraintCount;
                if (batch.islandCount > 0 && batch.totalConstraints + cCnt > batchTargetConstraints) {
                    break;
                }
                ++batch.islandCount;
                batch.totalConstraints += cCnt;
                ++i;
                if (batch.totalConstraints >= batchTargetConstraints) {
                    break;
                }
            }
            if (batch.totalConstraints > 0) {
                batches.push_back(batch);
            }
        }
    }
};

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail
