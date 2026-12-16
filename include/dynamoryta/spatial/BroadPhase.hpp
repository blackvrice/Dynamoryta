#pragma once
// 광역 충돌 검출 (spatial 모듈): Dynamic AABB Tree 2D / 3D.
//
// 특징:
//   - SAH(Surface Area Heuristic) 기반 삽입 및 AVL 스타일 트리 회전 밸런싱
//   - Fat AABB (여유 확장 + 속도 변위 예측)로 매 틱 불필요한 트리 재삽입 최소화
//   - 정적 / 동적 프록시 모두 지원, Overlap / Raycast / Pair Generation 제공
//   - 스레드 안전: 트리 구조 변경(insert/remove/update)은 단일 스레드, 읽기 질의(query/raycast)는 동시 읽기 안전

#include <cstdint>
#include <functional>
#include <span>
#include <vector>

#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Math.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

inline constexpr i32 kNullProxy = -1;

struct BroadPhasePair {
    u32 proxyA = 0; // 항상 proxyA < proxyB 로 정규화
    u32 proxyB = 0;
    u32 userDataA = 0;
    u32 userDataB = 0;

    friend constexpr bool operator==(const BroadPhasePair&, const BroadPhasePair&) noexcept = default;
};

struct BroadPhaseStatistics {
    u32 proxyCount = 0;
    u32 nodeCount = 0;
    u32 treeHeight = 0;
    f32 surfaceAreaSum = 0.f;
    u32 movedCount = 0;
    u32 pairCount = 0;
};

// ---------------------------------------------------------------- DynamicTree2D
class DYNAMORYTA_API DynamicTree2D {
public:
    explicit DynamicTree2D(u32 initialCapacity = 64);
    ~DynamicTree2D();
    DynamicTree2D(const DynamicTree2D&) = delete;
    DynamicTree2D& operator=(const DynamicTree2D&) = delete;
    DynamicTree2D(DynamicTree2D&&) noexcept;
    DynamicTree2D& operator=(DynamicTree2D&&) noexcept;

    // 프록시 삽입 (tightAabb 에 fatMargin 을 더해 Fat AABB 생성)
    [[nodiscard]] i32 insertProxy(const Aabb2& tightAabb, u32 userData, f32 fatMargin = 0.1f);
    void removeProxy(i32 proxyId);
    // 프록시 이동: 새 tightAabb 가 기존 Fat AABB 안에 있으면 재삽입하지 않고 false 반환
    bool updateProxy(i32 proxyId, const Aabb2& tightAabb, Vec2 displacement, f32 fatMargin = 0.1f,
                     f32 velocityMultiplier = 2.f);

    [[nodiscard]] const Aabb2& fatBounds(i32 proxyId) const noexcept;
    [[nodiscard]] u32 userData(i32 proxyId) const noexcept;
    [[nodiscard]] u32 proxyCount() const noexcept { return m_proxyCount; }
    [[nodiscard]] u32 treeHeight() const noexcept;
    [[nodiscard]] BroadPhaseStatistics statistics() const noexcept;

    // 트리 재구축 (하향식 중앙값 분할)
    void rebuild();
    void clear();

    // AABB 겹침 질의 (callback 이 false 를 반환하면 중단)
    void query(const Aabb2& aabb, const std::function<bool(i32 proxyId, u32 userData)>& callback) const;
    // 선분/광선 질의 (origin + dir * [0, maxT])
    void raycast(Vec2 origin, Vec2 dir, f32 maxT,
                 const std::function<bool(i32 proxyId, u32 userData, f32& maxTInOut)>& callback) const;
    // 전체 겹침 쌍 생성 (중복 제거 및 (proxyA < proxyB) 정규화)
    void computeAllPairs(std::vector<BroadPhasePair>& outPairs) const;
    // 이동한 프록시 목록 기반 증분 쌍 생성 (또는 전체 생성)
    void computePairsForProxies(std::span<const i32> movedProxies, std::vector<BroadPhasePair>& outPairs) const;
    // 병렬 광역 질의 지원: 활성 잎 프록시 목록 수집 및 지정 잎 범위에 대한 읽기 전용 겹침 쌍 수집
    void collectLeaves(std::vector<i32>& outLeaves) const;
    void computePairsForLeafRange(std::span<const i32> leaves, std::vector<BroadPhasePair>& outPairs) const;

private:
    struct Node {
        Aabb2 aabb{};
        u32 userData = 0;
        i32 parentOrNext = kNullProxy;
        i32 left = kNullProxy;
        i32 right = kNullProxy;
        i32 height = -1; // -1 = free, 0 = leaf
        bool isLeaf() const noexcept { return left == kNullProxy; }
    };

    i32 allocateNode();
    void freeNode(i32 nodeId);
    void insertLeaf(i32 leaf);
    void removeLeaf(i32 leaf);
    i32 balance(i32 nodeId);

    std::vector<Node> m_nodes;
    i32 m_root = kNullProxy;
    i32 m_freeList = kNullProxy;
    u32 m_nodeCount = 0;
    u32 m_proxyCount = 0;
};

// ---------------------------------------------------------------- DynamicTree3D
class DYNAMORYTA_API DynamicTree3D {
public:
    explicit DynamicTree3D(u32 initialCapacity = 64);
    ~DynamicTree3D();
    DynamicTree3D(const DynamicTree3D&) = delete;
    DynamicTree3D& operator=(const DynamicTree3D&) = delete;
    DynamicTree3D(DynamicTree3D&&) noexcept;
    DynamicTree3D& operator=(DynamicTree3D&&) noexcept;

    [[nodiscard]] i32 insertProxy(const Aabb3& tightAabb, u32 userData, f32 fatMargin = 0.1f);
    void removeProxy(i32 proxyId);
    bool updateProxy(i32 proxyId, const Aabb3& tightAabb, Vec3 displacement, f32 fatMargin = 0.1f,
                     f32 velocityMultiplier = 2.f);

    [[nodiscard]] const Aabb3& fatBounds(i32 proxyId) const noexcept;
    [[nodiscard]] u32 userData(i32 proxyId) const noexcept;
    [[nodiscard]] u32 proxyCount() const noexcept { return m_proxyCount; }
    [[nodiscard]] u32 treeHeight() const noexcept;
    [[nodiscard]] BroadPhaseStatistics statistics() const noexcept;

    void rebuild();
    void clear();

    void query(const Aabb3& aabb, const std::function<bool(i32 proxyId, u32 userData)>& callback) const;
    void raycast(Vec3 origin, Vec3 dir, f32 maxT,
                 const std::function<bool(i32 proxyId, u32 userData, f32& maxTInOut)>& callback) const;
    void computeAllPairs(std::vector<BroadPhasePair>& outPairs) const;
    void computePairsForProxies(std::span<const i32> movedProxies, std::vector<BroadPhasePair>& outPairs) const;
    void collectLeaves(std::vector<i32>& outLeaves) const;
    void computePairsForLeafRange(std::span<const i32> leaves, std::vector<BroadPhasePair>& outPairs) const;

private:
    struct Node {
        Aabb3 aabb{};
        u32 userData = 0;
        i32 parentOrNext = kNullProxy;
        i32 left = kNullProxy;
        i32 right = kNullProxy;
        i32 height = -1;
        bool isLeaf() const noexcept { return left == kNullProxy; }
    };

    i32 allocateNode();
    void freeNode(i32 nodeId);
    void insertLeaf(i32 leaf);
    void removeLeaf(i32 leaf);
    i32 balance(i32 nodeId);

    std::vector<Node> m_nodes;
    i32 m_root = kNullProxy;
    i32 m_freeList = kNullProxy;
    u32 m_nodeCount = 0;
    u32 m_proxyCount = 0;
};

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
