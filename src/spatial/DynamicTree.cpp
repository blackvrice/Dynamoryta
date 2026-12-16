// 광역 충돌 검출 (spatial 모듈): Dynamic AABB Tree 2D / 3D 구현.
// Axiontela SmallVector 를 스택 버퍼로 활용하여 질의 시 불필요한 힙 할당을 최소화한다.

#include <dynamoryta/spatial/BroadPhase.hpp>

#include <algorithm>
#include <cmath>
#include <numeric>

#include <axiontela/collections/SmallVector.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

namespace {

[[nodiscard]] bool rayAabb2(Vec2 origin, Vec2 invDir, f32 maxT, const Aabb2& b, f32& tOut) noexcept {
    f32 t0 = 0.f;
    f32 t1 = maxT;
    const f32 o[2] = {origin.x, origin.y};
    const f32 inv[2] = {invDir.x, invDir.y};
    const f32 bmin[2] = {b.min.x, b.min.y};
    const f32 bmax[2] = {b.max.x, b.max.y};
    for (int i = 0; i < 2; ++i) {
        f32 ta = (bmin[i] - o[i]) * inv[i];
        f32 tb = (bmax[i] - o[i]) * inv[i];
        if (ta > tb) {
            std::swap(ta, tb);
        }
        if (ta > t0) {
            t0 = ta;
        }
        if (tb < t1) {
            t1 = tb;
        }
        if (t0 > t1) {
            return false;
        }
    }
    tOut = t0;
    return true;
}

[[nodiscard]] Vec2 safeInverse2(Vec2 d) noexcept {
    return {d.x != 0.f ? 1.f / d.x : kMaxFloat, d.y != 0.f ? 1.f / d.y : kMaxFloat};
}

template <class AabbT, class NodeT>
void fixUpwards(std::vector<NodeT>& nodes, i32& root, i32 index,
                i32 (*balanceFn)(std::vector<NodeT>&, i32&, i32)) noexcept {
    while (index != kNullProxy) {
        index = balanceFn(nodes, root, index);
        const i32 left = nodes[index].left;
        const i32 right = nodes[index].right;
        nodes[index].height = 1 + std::max(nodes[left].height, nodes[right].height);
        nodes[index].aabb = unionOf(nodes[left].aabb, nodes[right].aabb);
        index = nodes[index].parentOrNext;
    }
}

template <class AabbT, class NodeT>
i32 balanceNode(std::vector<NodeT>& nodes, i32& root, i32 iA) noexcept {
    NodeT& A = nodes[iA];
    if (A.isLeaf() || A.height < 2) {
        return iA;
    }
    const i32 iB = A.left;
    const i32 iC = A.right;
    NodeT& B = nodes[iB];
    NodeT& C = nodes[iC];
    const i32 balance = C.height - B.height;

    if (balance > 1) {
        const i32 iF = C.left;
        const i32 iG = C.right;
        NodeT& F = nodes[iF];
        NodeT& G = nodes[iG];
        C.left = iA;
        C.parentOrNext = A.parentOrNext;
        A.parentOrNext = iC;
        if (C.parentOrNext != kNullProxy) {
            if (nodes[C.parentOrNext].left == iA) {
                nodes[C.parentOrNext].left = iC;
            } else {
                nodes[C.parentOrNext].right = iC;
            }
        } else {
            root = iC;
        }
        if (F.height > G.height) {
            C.right = iF;
            A.right = iG;
            G.parentOrNext = iA;
            A.aabb = unionOf(B.aabb, G.aabb);
            C.aabb = unionOf(A.aabb, F.aabb);
            A.height = 1 + std::max(B.height, G.height);
            C.height = 1 + std::max(A.height, F.height);
        } else {
            C.right = iG;
            A.right = iF;
            F.parentOrNext = iA;
            A.aabb = unionOf(B.aabb, F.aabb);
            C.aabb = unionOf(A.aabb, G.aabb);
            A.height = 1 + std::max(B.height, F.height);
            C.height = 1 + std::max(A.height, G.height);
        }
        return iC;
    }

    if (balance < -1) {
        const i32 iD = B.left;
        const i32 iE = B.right;
        NodeT& D = nodes[iD];
        NodeT& E = nodes[iE];
        B.left = iA;
        B.parentOrNext = A.parentOrNext;
        A.parentOrNext = iB;
        if (B.parentOrNext != kNullProxy) {
            if (nodes[B.parentOrNext].left == iA) {
                nodes[B.parentOrNext].left = iB;
            } else {
                nodes[B.parentOrNext].right = iB;
            }
        } else {
            root = iB;
        }
        if (D.height > E.height) {
            B.right = iD;
            A.left = iE;
            E.parentOrNext = iA;
            A.aabb = unionOf(C.aabb, E.aabb);
            B.aabb = unionOf(A.aabb, D.aabb);
            A.height = 1 + std::max(C.height, E.height);
            B.height = 1 + std::max(A.height, D.height);
        } else {
            B.right = iE;
            A.left = iD;
            D.parentOrNext = iA;
            A.aabb = unionOf(C.aabb, D.aabb);
            B.aabb = unionOf(A.aabb, E.aabb);
            A.height = 1 + std::max(C.height, D.height);
            B.height = 1 + std::max(A.height, E.height);
        }
        return iB;
    }
    return iA;
}

template <class AabbT, class NodeT>
i32 findBestSibling(const std::vector<NodeT>& nodes, i32 root, const AabbT& leafAabb) noexcept {
    i32 index = root;
    while (!nodes[index].isLeaf()) {
        const i32 left = nodes[index].left;
        const i32 right = nodes[index].right;
        const f32 area = nodes[index].aabb.surfaceArea();
        const AabbT combined = unionOf(nodes[index].aabb, leafAabb);
        const f32 combinedArea = combined.surfaceArea();
        const f32 cost = 2.f * combinedArea;
        const f32 inheritanceCost = 2.f * (combinedArea - area);

        f32 costLeft = 0.f;
        if (nodes[left].isLeaf()) {
            costLeft = unionOf(leafAabb, nodes[left].aabb).surfaceArea() + inheritanceCost;
        } else {
            const f32 oldArea = nodes[left].aabb.surfaceArea();
            const f32 newArea = unionOf(leafAabb, nodes[left].aabb).surfaceArea();
            costLeft = (newArea - oldArea) + inheritanceCost;
        }

        f32 costRight = 0.f;
        if (nodes[right].isLeaf()) {
            costRight = unionOf(leafAabb, nodes[right].aabb).surfaceArea() + inheritanceCost;
        } else {
            const f32 oldArea = nodes[right].aabb.surfaceArea();
            const f32 newArea = unionOf(leafAabb, nodes[right].aabb).surfaceArea();
            costRight = (newArea - oldArea) + inheritanceCost;
        }

        if (cost < costLeft && cost < costRight) {
            break;
        }
        index = costLeft < costRight ? left : right;
    }
    return index;
}

void deduplicatePairs(std::vector<BroadPhasePair>& pairs) {
    if (pairs.size() <= 1) {
        return;
    }
    std::sort(pairs.begin(), pairs.end(), [](const BroadPhasePair& a, const BroadPhasePair& b) {
        return a.proxyA < b.proxyA || (a.proxyA == b.proxyA && a.proxyB < b.proxyB);
    });
    pairs.erase(std::unique(pairs.begin(), pairs.end(), [](const BroadPhasePair& a, const BroadPhasePair& b) {
                    return a.proxyA == b.proxyA && a.proxyB == b.proxyB;
                }),
                pairs.end());
}

} // namespace

// ================================================================ DynamicTree2D
DynamicTree2D::DynamicTree2D(u32 initialCapacity) {
    const u32 cap = std::max(initialCapacity, 16u);
    m_nodes.resize(cap);
    for (u32 i = 0; i + 1 < cap; ++i) {
        m_nodes[i].parentOrNext = static_cast<i32>(i + 1);
        m_nodes[i].height = -1;
    }
    m_nodes[cap - 1].parentOrNext = kNullProxy;
    m_nodes[cap - 1].height = -1;
    m_freeList = 0;
}

DynamicTree2D::~DynamicTree2D() = default;
DynamicTree2D::DynamicTree2D(DynamicTree2D&&) noexcept = default;
DynamicTree2D& DynamicTree2D::operator=(DynamicTree2D&&) noexcept = default;

i32 DynamicTree2D::allocateNode() {
    if (m_freeList == kNullProxy) {
        const u32 oldCap = static_cast<u32>(m_nodes.size());
        const u32 newCap = std::max(oldCap * 2u, 16u);
        m_nodes.resize(newCap);
        for (u32 i = oldCap; i + 1 < newCap; ++i) {
            m_nodes[i].parentOrNext = static_cast<i32>(i + 1);
            m_nodes[i].height = -1;
        }
        m_nodes[newCap - 1].parentOrNext = kNullProxy;
        m_nodes[newCap - 1].height = -1;
        m_freeList = static_cast<i32>(oldCap);
    }
    const i32 id = m_freeList;
    m_freeList = m_nodes[id].parentOrNext;
    m_nodes[id].parentOrNext = kNullProxy;
    m_nodes[id].left = kNullProxy;
    m_nodes[id].right = kNullProxy;
    m_nodes[id].height = 0;
    ++m_nodeCount;
    return id;
}

void DynamicTree2D::freeNode(i32 nodeId) {
    m_nodes[nodeId].parentOrNext = m_freeList;
    m_nodes[nodeId].left = kNullProxy;
    m_nodes[nodeId].right = kNullProxy;
    m_nodes[nodeId].height = -1;
    m_freeList = nodeId;
    --m_nodeCount;
}

i32 DynamicTree2D::insertProxy(const Aabb2& tightAabb, u32 userData, f32 fatMargin) {
    const i32 proxyId = allocateNode();
    m_nodes[proxyId].aabb = tightAabb.expanded(fatMargin);
    m_nodes[proxyId].userData = userData;
    m_nodes[proxyId].height = 0;
    insertLeaf(proxyId);
    ++m_proxyCount;
    return proxyId;
}

void DynamicTree2D::removeProxy(i32 proxyId) {
    if (proxyId < 0 || static_cast<usize>(proxyId) >= m_nodes.size() || m_nodes[proxyId].height < 0) {
        return;
    }
    removeLeaf(proxyId);
    freeNode(proxyId);
    --m_proxyCount;
}

bool DynamicTree2D::updateProxy(i32 proxyId, const Aabb2& tightAabb, Vec2 displacement, f32 fatMargin,
                                f32 velocityMultiplier) {
    if (proxyId < 0 || static_cast<usize>(proxyId) >= m_nodes.size() || m_nodes[proxyId].height < 0) {
        return false;
    }
    const Aabb2 fat = tightAabb.expanded(fatMargin);
    const Aabb2 huge = fat.expanded(fatMargin * 4.f);
    if (m_nodes[proxyId].aabb.contains(tightAabb) && huge.contains(m_nodes[proxyId].aabb)) {
        return false;
    }
    removeLeaf(proxyId);
    Aabb2 nextFat = fat;
    const Vec2 d = displacement * velocityMultiplier;
    if (d.x < 0.f) {
        nextFat.min.x += d.x;
    } else {
        nextFat.max.x += d.x;
    }
    if (d.y < 0.f) {
        nextFat.min.y += d.y;
    } else {
        nextFat.max.y += d.y;
    }
    m_nodes[proxyId].aabb = nextFat;
    insertLeaf(proxyId);
    return true;
}

const Aabb2& DynamicTree2D::fatBounds(i32 proxyId) const noexcept {
    return m_nodes[proxyId].aabb;
}

u32 DynamicTree2D::userData(i32 proxyId) const noexcept {
    return m_nodes[proxyId].userData;
}

u32 DynamicTree2D::treeHeight() const noexcept {
    return m_root == kNullProxy ? 0u : static_cast<u32>(m_nodes[m_root].height);
}

BroadPhaseStatistics DynamicTree2D::statistics() const noexcept {
    BroadPhaseStatistics st{};
    st.proxyCount = m_proxyCount;
    st.nodeCount = m_nodeCount;
    st.treeHeight = treeHeight();
    for (const auto& n : m_nodes) {
        if (n.height >= 0) {
            st.surfaceAreaSum += n.aabb.surfaceArea();
        }
    }
    return st;
}

void DynamicTree2D::insertLeaf(i32 leaf) {
    if (m_root == kNullProxy) {
        m_root = leaf;
        m_nodes[m_root].parentOrNext = kNullProxy;
        return;
    }
    const Aabb2 leafAabb = m_nodes[leaf].aabb;
    const i32 sibling = findBestSibling(m_nodes, m_root, leafAabb);
    const i32 oldParent = m_nodes[sibling].parentOrNext;
    const i32 newParent = allocateNode();
    m_nodes[newParent].parentOrNext = oldParent;
    m_nodes[newParent].aabb = unionOf(leafAabb, m_nodes[sibling].aabb);
    m_nodes[newParent].height = m_nodes[sibling].height + 1;

    if (oldParent != kNullProxy) {
        if (m_nodes[oldParent].left == sibling) {
            m_nodes[oldParent].left = newParent;
        } else {
            m_nodes[oldParent].right = newParent;
        }
    } else {
        m_root = newParent;
    }
    m_nodes[newParent].left = sibling;
    m_nodes[newParent].right = leaf;
    m_nodes[sibling].parentOrNext = newParent;
    m_nodes[leaf].parentOrNext = newParent;
    fixUpwards<Aabb2, Node>(m_nodes, m_root, m_nodes[leaf].parentOrNext, &balanceNode<Aabb2, Node>);
}

void DynamicTree2D::removeLeaf(i32 leaf) {
    if (leaf == m_root) {
        m_root = kNullProxy;
        return;
    }
    const i32 parent = m_nodes[leaf].parentOrNext;
    const i32 grandParent = m_nodes[parent].parentOrNext;
    const i32 sibling = (m_nodes[parent].left == leaf) ? m_nodes[parent].right : m_nodes[parent].left;
    if (grandParent != kNullProxy) {
        if (m_nodes[grandParent].left == parent) {
            m_nodes[grandParent].left = sibling;
        } else {
            m_nodes[grandParent].right = sibling;
        }
        m_nodes[sibling].parentOrNext = grandParent;
        freeNode(parent);
        fixUpwards<Aabb2, Node>(m_nodes, m_root, grandParent, &balanceNode<Aabb2, Node>);
    } else {
        m_root = sibling;
        m_nodes[sibling].parentOrNext = kNullProxy;
        freeNode(parent);
    }
}

i32 DynamicTree2D::balance(i32 nodeId) {
    return balanceNode<Aabb2, Node>(m_nodes, m_root, nodeId);
}

void DynamicTree2D::rebuild() {
    if (m_proxyCount <= 2) {
        return;
    }
    std::vector<i32> leaves;
    leaves.reserve(m_proxyCount);
    for (usize i = 0; i < m_nodes.size(); ++i) {
        if (m_nodes[i].height == 0) {
            leaves.push_back(static_cast<i32>(i));
        } else if (m_nodes[i].height > 0) {
            freeNode(static_cast<i32>(i));
        }
    }
    m_root = kNullProxy;
    for (const i32 leaf : leaves) {
        m_nodes[leaf].parentOrNext = kNullProxy;
        m_nodes[leaf].left = kNullProxy;
        m_nodes[leaf].right = kNullProxy;
        m_nodes[leaf].height = 0;
        insertLeaf(leaf);
    }
}

void DynamicTree2D::clear() {
    m_root = kNullProxy;
    m_nodeCount = 0;
    m_proxyCount = 0;
    const u32 cap = static_cast<u32>(m_nodes.size());
    for (u32 i = 0; i + 1 < cap; ++i) {
        m_nodes[i].parentOrNext = static_cast<i32>(i + 1);
        m_nodes[i].height = -1;
    }
    if (cap > 0) {
        m_nodes[cap - 1].parentOrNext = kNullProxy;
        m_nodes[cap - 1].height = -1;
        m_freeList = 0;
    } else {
        m_freeList = kNullProxy;
    }
}

void DynamicTree2D::query(const Aabb2& aabb, const std::function<bool(i32, u32)>& callback) const {
    if (m_root == kNullProxy || !callback) {
        return;
    }
    axiontela::SmallVector<i32, 64> stack;
    stack.push_back(m_root);
    while (!stack.empty()) {
        const i32 id = stack.back();
        stack.pop_back();
        if (id == kNullProxy) {
            continue;
        }
        const Node& node = m_nodes[id];
        if (node.aabb.overlaps(aabb)) {
            if (node.isLeaf()) {
                if (!callback(id, node.userData)) {
                    return;
                }
            } else {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
    }
}

void DynamicTree2D::raycast(Vec2 origin, Vec2 dir, f32 maxT,
                            const std::function<bool(i32, u32, f32&)>& callback) const {
    if (m_root == kNullProxy || !callback || maxT < 0.f) {
        return;
    }
    const Vec2 invDir = safeInverse2(dir);
    f32 curMaxT = maxT;
    axiontela::SmallVector<i32, 64> stack;
    stack.push_back(m_root);
    while (!stack.empty()) {
        const i32 id = stack.back();
        stack.pop_back();
        if (id == kNullProxy) {
            continue;
        }
        const Node& node = m_nodes[id];
        f32 tHit = 0.f;
        if (!rayAabb2(origin, invDir, curMaxT, node.aabb, tHit)) {
            continue;
        }
        if (node.isLeaf()) {
            if (!callback(id, node.userData, curMaxT)) {
                return;
            }
        } else {
            stack.push_back(node.left);
            stack.push_back(node.right);
        }
    }
}

void DynamicTree2D::computeAllPairs(std::vector<BroadPhasePair>& outPairs) const {
    outPairs.clear();
    if (m_root == kNullProxy || m_proxyCount < 2) {
        return;
    }
    axiontela::SmallVector<i32, 64> stack;
    for (usize i = 0; i < m_nodes.size(); ++i) {
        const Node& leaf = m_nodes[i];
        if (leaf.height != 0) {
            continue;
        }
        const i32 proxyA = static_cast<i32>(i);
        stack.clear();
        stack.push_back(m_root);
        while (!stack.empty()) {
            const i32 id = stack.back();
            stack.pop_back();
            const Node& node = m_nodes[id];
            if (!node.aabb.overlaps(leaf.aabb)) {
                continue;
            }
            if (node.isLeaf()) {
                if (proxyA < id) {
                    outPairs.push_back({static_cast<u32>(proxyA), static_cast<u32>(id), leaf.userData, node.userData});
                }
            } else {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
    }
}

void DynamicTree2D::computePairsForProxies(std::span<const i32> movedProxies,
                                           std::vector<BroadPhasePair>& outPairs) const {
    outPairs.clear();
    if (m_root == kNullProxy || movedProxies.empty()) {
        return;
    }
    axiontela::SmallVector<i32, 64> stack;
    for (const i32 proxyA : movedProxies) {
        if (proxyA < 0 || static_cast<usize>(proxyA) >= m_nodes.size() || m_nodes[proxyA].height != 0) {
            continue;
        }
        const Node& leaf = m_nodes[proxyA];
        stack.clear();
        stack.push_back(m_root);
        while (!stack.empty()) {
            const i32 id = stack.back();
            stack.pop_back();
            const Node& node = m_nodes[id];
            if (!node.aabb.overlaps(leaf.aabb)) {
                continue;
            }
            if (node.isLeaf()) {
                if (id != proxyA) {
                    if (proxyA < id) {
                        outPairs.push_back(
                            {static_cast<u32>(proxyA), static_cast<u32>(id), leaf.userData, node.userData});
                    } else {
                        outPairs.push_back(
                            {static_cast<u32>(id), static_cast<u32>(proxyA), node.userData, leaf.userData});
                    }
                }
            } else {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
    }
    deduplicatePairs(outPairs);
}

void DynamicTree2D::collectLeaves(std::vector<i32>& outLeaves) const {
    outLeaves.clear();
    outLeaves.reserve(m_proxyCount);
    for (usize i = 0; i < m_nodes.size(); ++i) {
        if (m_nodes[i].height == 0) {
            outLeaves.push_back(static_cast<i32>(i));
        }
    }
}

void DynamicTree2D::computePairsForLeafRange(std::span<const i32> leaves, std::vector<BroadPhasePair>& outPairs) const {
    outPairs.clear();
    if (m_root == kNullProxy || leaves.empty()) {
        return;
    }
    axiontela::SmallVector<i32, 64> stack;
    for (const i32 proxyA : leaves) {
        const Node& leaf = m_nodes[proxyA];
        stack.clear();
        stack.push_back(m_root);
        while (!stack.empty()) {
            const i32 id = stack.back();
            stack.pop_back();
            const Node& node = m_nodes[id];
            if (!node.aabb.overlaps(leaf.aabb)) {
                continue;
            }
            if (node.isLeaf()) {
                if (proxyA < id) {
                    outPairs.push_back({static_cast<u32>(proxyA), static_cast<u32>(id), leaf.userData, node.userData});
                }
            } else {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
    }
}

// ================================================================ DynamicTree3D
DynamicTree3D::DynamicTree3D(u32 initialCapacity) {
    const u32 cap = std::max(initialCapacity, 16u);
    m_nodes.resize(cap);
    for (u32 i = 0; i + 1 < cap; ++i) {
        m_nodes[i].parentOrNext = static_cast<i32>(i + 1);
        m_nodes[i].height = -1;
    }
    m_nodes[cap - 1].parentOrNext = kNullProxy;
    m_nodes[cap - 1].height = -1;
    m_freeList = 0;
}

DynamicTree3D::~DynamicTree3D() = default;
DynamicTree3D::DynamicTree3D(DynamicTree3D&&) noexcept = default;
DynamicTree3D& DynamicTree3D::operator=(DynamicTree3D&&) noexcept = default;

i32 DynamicTree3D::allocateNode() {
    if (m_freeList == kNullProxy) {
        const u32 oldCap = static_cast<u32>(m_nodes.size());
        const u32 newCap = std::max(oldCap * 2u, 16u);
        m_nodes.resize(newCap);
        for (u32 i = oldCap; i + 1 < newCap; ++i) {
            m_nodes[i].parentOrNext = static_cast<i32>(i + 1);
            m_nodes[i].height = -1;
        }
        m_nodes[newCap - 1].parentOrNext = kNullProxy;
        m_nodes[newCap - 1].height = -1;
        m_freeList = static_cast<i32>(oldCap);
    }
    const i32 id = m_freeList;
    m_freeList = m_nodes[id].parentOrNext;
    m_nodes[id].parentOrNext = kNullProxy;
    m_nodes[id].left = kNullProxy;
    m_nodes[id].right = kNullProxy;
    m_nodes[id].height = 0;
    ++m_nodeCount;
    return id;
}

void DynamicTree3D::freeNode(i32 nodeId) {
    m_nodes[nodeId].parentOrNext = m_freeList;
    m_nodes[nodeId].left = kNullProxy;
    m_nodes[nodeId].right = kNullProxy;
    m_nodes[nodeId].height = -1;
    m_freeList = nodeId;
    --m_nodeCount;
}

i32 DynamicTree3D::insertProxy(const Aabb3& tightAabb, u32 userData, f32 fatMargin) {
    const i32 proxyId = allocateNode();
    m_nodes[proxyId].aabb = tightAabb.expanded(fatMargin);
    m_nodes[proxyId].userData = userData;
    m_nodes[proxyId].height = 0;
    insertLeaf(proxyId);
    ++m_proxyCount;
    return proxyId;
}

void DynamicTree3D::removeProxy(i32 proxyId) {
    if (proxyId < 0 || static_cast<usize>(proxyId) >= m_nodes.size() || m_nodes[proxyId].height < 0) {
        return;
    }
    removeLeaf(proxyId);
    freeNode(proxyId);
    --m_proxyCount;
}

bool DynamicTree3D::updateProxy(i32 proxyId, const Aabb3& tightAabb, Vec3 displacement, f32 fatMargin,
                                f32 velocityMultiplier) {
    if (proxyId < 0 || static_cast<usize>(proxyId) >= m_nodes.size() || m_nodes[proxyId].height < 0) {
        return false;
    }
    const Aabb3 fat = tightAabb.expanded(fatMargin);
    const Aabb3 huge = fat.expanded(fatMargin * 4.f);
    if (m_nodes[proxyId].aabb.contains(tightAabb) && huge.contains(m_nodes[proxyId].aabb)) {
        return false;
    }
    removeLeaf(proxyId);
    Aabb3 nextFat = fat;
    const Vec3 d = displacement * velocityMultiplier;
    if (d.x < 0.f) {
        nextFat.min.x += d.x;
    } else {
        nextFat.max.x += d.x;
    }
    if (d.y < 0.f) {
        nextFat.min.y += d.y;
    } else {
        nextFat.max.y += d.y;
    }
    if (d.z < 0.f) {
        nextFat.min.z += d.z;
    } else {
        nextFat.max.z += d.z;
    }
    m_nodes[proxyId].aabb = nextFat;
    insertLeaf(proxyId);
    return true;
}

const Aabb3& DynamicTree3D::fatBounds(i32 proxyId) const noexcept {
    return m_nodes[proxyId].aabb;
}

u32 DynamicTree3D::userData(i32 proxyId) const noexcept {
    return m_nodes[proxyId].userData;
}

u32 DynamicTree3D::treeHeight() const noexcept {
    return m_root == kNullProxy ? 0u : static_cast<u32>(m_nodes[m_root].height);
}

BroadPhaseStatistics DynamicTree3D::statistics() const noexcept {
    BroadPhaseStatistics st{};
    st.proxyCount = m_proxyCount;
    st.nodeCount = m_nodeCount;
    st.treeHeight = treeHeight();
    for (const auto& n : m_nodes) {
        if (n.height >= 0) {
            st.surfaceAreaSum += n.aabb.surfaceArea();
        }
    }
    return st;
}

void DynamicTree3D::insertLeaf(i32 leaf) {
    if (m_root == kNullProxy) {
        m_root = leaf;
        m_nodes[m_root].parentOrNext = kNullProxy;
        return;
    }
    const Aabb3 leafAabb = m_nodes[leaf].aabb;
    const i32 sibling = findBestSibling(m_nodes, m_root, leafAabb);
    const i32 oldParent = m_nodes[sibling].parentOrNext;
    const i32 newParent = allocateNode();
    m_nodes[newParent].parentOrNext = oldParent;
    m_nodes[newParent].aabb = unionOf(leafAabb, m_nodes[sibling].aabb);
    m_nodes[newParent].height = m_nodes[sibling].height + 1;

    if (oldParent != kNullProxy) {
        if (m_nodes[oldParent].left == sibling) {
            m_nodes[oldParent].left = newParent;
        } else {
            m_nodes[oldParent].right = newParent;
        }
    } else {
        m_root = newParent;
    }
    m_nodes[newParent].left = sibling;
    m_nodes[newParent].right = leaf;
    m_nodes[sibling].parentOrNext = newParent;
    m_nodes[leaf].parentOrNext = newParent;
    fixUpwards<Aabb3, Node>(m_nodes, m_root, m_nodes[leaf].parentOrNext, &balanceNode<Aabb3, Node>);
}

void DynamicTree3D::removeLeaf(i32 leaf) {
    if (leaf == m_root) {
        m_root = kNullProxy;
        return;
    }
    const i32 parent = m_nodes[leaf].parentOrNext;
    const i32 grandParent = m_nodes[parent].parentOrNext;
    const i32 sibling = (m_nodes[parent].left == leaf) ? m_nodes[parent].right : m_nodes[parent].left;
    if (grandParent != kNullProxy) {
        if (m_nodes[grandParent].left == parent) {
            m_nodes[grandParent].left = sibling;
        } else {
            m_nodes[grandParent].right = sibling;
        }
        m_nodes[sibling].parentOrNext = grandParent;
        freeNode(parent);
        fixUpwards<Aabb3, Node>(m_nodes, m_root, grandParent, &balanceNode<Aabb3, Node>);
    } else {
        m_root = sibling;
        m_nodes[sibling].parentOrNext = kNullProxy;
        freeNode(parent);
    }
}

i32 DynamicTree3D::balance(i32 nodeId) {
    return balanceNode<Aabb3, Node>(m_nodes, m_root, nodeId);
}

void DynamicTree3D::rebuild() {
    if (m_proxyCount <= 2) {
        return;
    }
    std::vector<i32> leaves;
    leaves.reserve(m_proxyCount);
    for (usize i = 0; i < m_nodes.size(); ++i) {
        if (m_nodes[i].height == 0) {
            leaves.push_back(static_cast<i32>(i));
        } else if (m_nodes[i].height > 0) {
            freeNode(static_cast<i32>(i));
        }
    }
    m_root = kNullProxy;
    for (const i32 leaf : leaves) {
        m_nodes[leaf].parentOrNext = kNullProxy;
        m_nodes[leaf].left = kNullProxy;
        m_nodes[leaf].right = kNullProxy;
        m_nodes[leaf].height = 0;
        insertLeaf(leaf);
    }
}

void DynamicTree3D::clear() {
    m_root = kNullProxy;
    m_nodeCount = 0;
    m_proxyCount = 0;
    const u32 cap = static_cast<u32>(m_nodes.size());
    for (u32 i = 0; i + 1 < cap; ++i) {
        m_nodes[i].parentOrNext = static_cast<i32>(i + 1);
        m_nodes[i].height = -1;
    }
    if (cap > 0) {
        m_nodes[cap - 1].parentOrNext = kNullProxy;
        m_nodes[cap - 1].height = -1;
        m_freeList = 0;
    } else {
        m_freeList = kNullProxy;
    }
}

void DynamicTree3D::query(const Aabb3& aabb, const std::function<bool(i32, u32)>& callback) const {
    if (m_root == kNullProxy || !callback) {
        return;
    }
    axiontela::SmallVector<i32, 64> stack;
    stack.push_back(m_root);
    while (!stack.empty()) {
        const i32 id = stack.back();
        stack.pop_back();
        if (id == kNullProxy) {
            continue;
        }
        const Node& node = m_nodes[id];
        if (node.aabb.overlaps(aabb)) {
            if (node.isLeaf()) {
                if (!callback(id, node.userData)) {
                    return;
                }
            } else {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
    }
}

void DynamicTree3D::raycast(Vec3 origin, Vec3 dir, f32 maxT,
                            const std::function<bool(i32, u32, f32&)>& callback) const {
    if (m_root == kNullProxy || !callback || maxT < 0.f) {
        return;
    }
    const Vec3 invDir = safeInverse(dir);
    f32 curMaxT = maxT;
    axiontela::SmallVector<i32, 64> stack;
    stack.push_back(m_root);
    while (!stack.empty()) {
        const i32 id = stack.back();
        stack.pop_back();
        if (id == kNullProxy) {
            continue;
        }
        const Node& node = m_nodes[id];
        f32 tHit = 0.f;
        if (!rayAabb(origin, invDir, curMaxT, node.aabb, tHit)) {
            continue;
        }
        if (node.isLeaf()) {
            if (!callback(id, node.userData, curMaxT)) {
                return;
            }
        } else {
            stack.push_back(node.left);
            stack.push_back(node.right);
        }
    }
}

void DynamicTree3D::computeAllPairs(std::vector<BroadPhasePair>& outPairs) const {
    outPairs.clear();
    if (m_root == kNullProxy || m_proxyCount < 2) {
        return;
    }
    axiontela::SmallVector<i32, 64> stack;
    for (usize i = 0; i < m_nodes.size(); ++i) {
        const Node& leaf = m_nodes[i];
        if (leaf.height != 0) {
            continue;
        }
        const i32 proxyA = static_cast<i32>(i);
        stack.clear();
        stack.push_back(m_root);
        while (!stack.empty()) {
            const i32 id = stack.back();
            stack.pop_back();
            const Node& node = m_nodes[id];
            if (!node.aabb.overlaps(leaf.aabb)) {
                continue;
            }
            if (node.isLeaf()) {
                if (proxyA < id) {
                    outPairs.push_back({static_cast<u32>(proxyA), static_cast<u32>(id), leaf.userData, node.userData});
                }
            } else {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
    }
}

void DynamicTree3D::computePairsForProxies(std::span<const i32> movedProxies,
                                           std::vector<BroadPhasePair>& outPairs) const {
    outPairs.clear();
    if (m_root == kNullProxy || movedProxies.empty()) {
        return;
    }
    axiontela::SmallVector<i32, 64> stack;
    for (const i32 proxyA : movedProxies) {
        if (proxyA < 0 || static_cast<usize>(proxyA) >= m_nodes.size() || m_nodes[proxyA].height != 0) {
            continue;
        }
        const Node& leaf = m_nodes[proxyA];
        stack.clear();
        stack.push_back(m_root);
        while (!stack.empty()) {
            const i32 id = stack.back();
            stack.pop_back();
            const Node& node = m_nodes[id];
            if (!node.aabb.overlaps(leaf.aabb)) {
                continue;
            }
            if (node.isLeaf()) {
                if (id != proxyA) {
                    if (proxyA < id) {
                        outPairs.push_back(
                            {static_cast<u32>(proxyA), static_cast<u32>(id), leaf.userData, node.userData});
                    } else {
                        outPairs.push_back(
                            {static_cast<u32>(id), static_cast<u32>(proxyA), node.userData, leaf.userData});
                    }
                }
            } else {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
    }
    deduplicatePairs(outPairs);
}

void DynamicTree3D::collectLeaves(std::vector<i32>& outLeaves) const {
    outLeaves.clear();
    outLeaves.reserve(m_proxyCount);
    for (usize i = 0; i < m_nodes.size(); ++i) {
        if (m_nodes[i].height == 0) {
            outLeaves.push_back(static_cast<i32>(i));
        }
    }
}

void DynamicTree3D::computePairsForLeafRange(std::span<const i32> leaves, std::vector<BroadPhasePair>& outPairs) const {
    outPairs.clear();
    if (m_root == kNullProxy || leaves.empty()) {
        return;
    }
    axiontela::SmallVector<i32, 64> stack;
    for (const i32 proxyA : leaves) {
        const Node& leaf = m_nodes[proxyA];
        stack.clear();
        stack.push_back(m_root);
        while (!stack.empty()) {
            const i32 id = stack.back();
            stack.pop_back();
            const Node& node = m_nodes[id];
            if (!node.aabb.overlaps(leaf.aabb)) {
                continue;
            }
            if (node.isLeaf()) {
                if (proxyA < id) {
                    outPairs.push_back({static_cast<u32>(proxyA), static_cast<u32>(id), leaf.userData, node.userData});
                }
            } else {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
    }
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
