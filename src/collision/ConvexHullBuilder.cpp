// 3D 볼록 껍질 (점 증분 방식). 내부 전용 — Shape3D.cpp 의 ConvexHullShape() 가 쓴다.
//
// 1) 중복 점 제거 → 2) 부피가 있는 첫 사면체 → 3) 점마다 보이는 면을 지우고 지평선 모서리로 새 면을 붙인다 (O(n·F))
// 4) 같은 평면의 삼각형을 다각형 면으로 합치고 (SAT 접촉 다양체 품질), 일직선 위의 중간 정점을 뺀다.
// 결과 정점 순서는 입력 순서에서 정해진다 (결정적).

#include "collision/ConvexHullBuilder.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail {
namespace {

struct Tri {
    u32 v[3];
    Vec3 n;
    f32 d;
    bool alive;
};

Tri makeTri(const std::vector<Vec3>& p, u32 a, u32 b, u32 c) {
    const Vec3 n = normalize(cross(p[b] - p[a], p[c] - p[a]));
    return Tri{{a, b, c}, n, dot(n, p[a]), true};
}

} // namespace

Result<ConvexPolyhedron> buildConvexHull(std::span<const Vec3> input) {
    if (input.size() < 4) {
        return makeError(ErrorCode::InvalidArgument, "convex hull needs at least 4 points");
    }
    Aabb3 box;
    for (const Vec3& v : input) {
        if (!isFinite(v)) {
            return makeError(ErrorCode::InvalidArgument, "convex hull point is not finite");
        }
        box.include(v);
    }
    const f32 scale = std::max(length(box.max - box.min), 1.0e-6f);
    const f32 weld = 1.0e-5f * scale;
    const f32 eps = 1.0e-5f * scale;

    // 1) 중복 제거 (입력 순서 유지)
    std::vector<Vec3> pts;
    pts.reserve(input.size());
    for (const Vec3& v : input) {
        bool dup = false;
        for (const Vec3& u : pts) {
            if (lengthSquared(u - v) <= weld * weld) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            pts.push_back(v);
        }
    }
    if (pts.size() < 4) {
        return makeError(ErrorCode::InvalidArgument, "convex hull needs at least 4 distinct points");
    }

    // 2) 첫 사면체: x 최소 · 최대, 그 선에서 가장 먼 점, 그 평면에서 가장 먼 점
    u32 i0 = 0, i1 = 0;
    for (u32 i = 1; i < pts.size(); ++i) {
        if (pts[i].x < pts[i0].x) {
            i0 = i;
        }
        if (pts[i].x > pts[i1].x) {
            i1 = i;
        }
    }
    if (i0 == i1) {
        i1 = i0 == 0 ? 1 : 0;
    }
    // 가장 먼 두 점 쪽이 더 안정적이다 — x 축 폭이 0 이면 다른 축
    {
        f32 best = lengthSquared(pts[i1] - pts[i0]);
        for (int axis = 1; axis < 3; ++axis) {
            u32 a = 0, b = 0;
            for (u32 i = 1; i < pts.size(); ++i) {
                if (comp(pts[i], axis) < comp(pts[a], axis)) {
                    a = i;
                }
                if (comp(pts[i], axis) > comp(pts[b], axis)) {
                    b = i;
                }
            }
            const f32 d = lengthSquared(pts[b] - pts[a]);
            if (d > best) {
                best = d;
                i0 = a;
                i1 = b;
            }
        }
    }
    u32 i2 = 0;
    {
        f32 best = -1.f;
        const Vec3 dir = normalize(pts[i1] - pts[i0]);
        for (u32 i = 0; i < pts.size(); ++i) {
            const Vec3 w = pts[i] - pts[i0];
            const f32 d = lengthSquared(w - dir * dot(w, dir));
            if (d > best) {
                best = d;
                i2 = i;
            }
        }
        if (best <= eps * eps) {
            return makeError(ErrorCode::InvalidArgument, "convex hull points are collinear");
        }
    }
    u32 i3 = 0;
    {
        const Vec3 n = normalize(cross(pts[i1] - pts[i0], pts[i2] - pts[i0]));
        f32 best = 0.f;
        for (u32 i = 0; i < pts.size(); ++i) {
            const f32 d = std::fabs(dot(n, pts[i] - pts[i0]));
            if (d > best) {
                best = d;
                i3 = i;
            }
        }
        if (best <= eps) {
            return makeError(ErrorCode::InvalidArgument, "convex hull points are coplanar");
        }
    }

    std::vector<Tri> tris;
    const Vec3 inner = (pts[i0] + pts[i1] + pts[i2] + pts[i3]) * 0.25f;
    const auto addOriented = [&](u32 a, u32 b, u32 c) {
        Tri t = makeTri(pts, a, b, c);
        if (dot(t.n, inner) - t.d > 0.f) {
            t = makeTri(pts, a, c, b);
        }
        tris.push_back(t);
    };
    addOriented(i0, i1, i2);
    addOriented(i0, i1, i3);
    addOriented(i0, i2, i3);
    addOriented(i1, i2, i3);

    // 3) 점 추가
    std::vector<std::pair<u32, u32>> visibleEdges;
    std::vector<std::pair<u32, u32>> horizon;
    for (u32 pi = 0; pi < pts.size(); ++pi) {
        if (pi == i0 || pi == i1 || pi == i2 || pi == i3) {
            continue;
        }
        const Vec3 p = pts[pi];
        visibleEdges.clear();
        bool any = false;
        for (Tri& t : tris) {
            if (t.alive && dot(t.n, p) - t.d > eps) {
                any = true;
                t.alive = false;
                visibleEdges.emplace_back(t.v[0], t.v[1]);
                visibleEdges.emplace_back(t.v[1], t.v[2]);
                visibleEdges.emplace_back(t.v[2], t.v[0]);
            }
        }
        if (!any) {
            continue;
        }
        horizon.clear();
        for (const auto& e : visibleEdges) {
            const bool shared = std::find(visibleEdges.begin(), visibleEdges.end(), std::make_pair(e.second, e.first)) !=
                                visibleEdges.end();
            if (!shared) {
                horizon.push_back(e);
            }
        }
        for (const auto& e : horizon) {
            tris.push_back(makeTri(pts, e.first, e.second, pi));
        }
        // 죽은 면은 가끔 치운다
        if (tris.size() > 64) {
            std::erase_if(tris, [](const Tri& t) { return !t.alive; });
        }
    }
    std::erase_if(tris, [](const Tri& t) { return !t.alive; });

    // 4) 같은 평면끼리 묶기 (볼록이라 같은 평면 = 같은 면)
    const f32 normalTol = 1.0e-4f;
    std::vector<int> group(tris.size(), -1);
    std::vector<std::vector<usize>> groups;
    for (usize i = 0; i < tris.size(); ++i) {
        if (group[i] >= 0) {
            continue;
        }
        group[i] = static_cast<int>(groups.size());
        groups.push_back({i});
        for (usize j = i + 1; j < tris.size(); ++j) {
            if (group[j] < 0 && dot(tris[i].n, tris[j].n) > 1.f - normalTol && std::fabs(tris[i].d - tris[j].d) <= eps * 4.f) {
                group[j] = group[i];
                groups.back().push_back(j);
            }
        }
    }

    // 쓰인 정점만 (처음 나온 차례로) 번호를 다시 매긴다
    std::vector<i64> remap(pts.size(), -1);
    ConvexPolyhedron out;
    const auto vid = [&](u32 v) {
        if (remap[v] < 0) {
            remap[v] = static_cast<i64>(out.vertices.size());
            out.vertices.push_back(pts[v]);
        }
        return static_cast<u32>(remap[v]);
    };

    for (const auto& g : groups) {
        // 경계 모서리 (반대 방향이 그룹 안에 없는 것) 를 이어 고리로
        std::vector<std::pair<u32, u32>> edges;
        for (usize ti : g) {
            const Tri& t = tris[ti];
            for (int k = 0; k < 3; ++k) {
                edges.emplace_back(t.v[k], t.v[(k + 1) % 3]);
            }
        }
        std::map<u32, u32> next;
        for (const auto& e : edges) {
            if (std::find(edges.begin(), edges.end(), std::make_pair(e.second, e.first)) == edges.end()) {
                next[e.first] = e.second;
            }
        }
        if (next.size() < 3) {
            continue;
        }
        std::vector<u32> loop;
        const u32 start = next.begin()->first;
        u32 cur = start;
        for (usize guard = 0; guard <= next.size(); ++guard) {
            loop.push_back(cur);
            auto it = next.find(cur);
            if (it == next.end()) {
                break;
            }
            cur = it->second;
            if (cur == start) {
                break;
            }
        }
        // 일직선 위 중간 정점 빼기
        Vec3 n{};
        for (usize ti : g) {
            const Tri& t = tris[ti];
            n += cross(pts[t.v[1]] - pts[t.v[0]], pts[t.v[2]] - pts[t.v[0]]);
        }
        n = normalize(n);
        std::vector<u32> clean;
        for (usize k = 0; k < loop.size(); ++k) {
            const Vec3 a = pts[loop[(k + loop.size() - 1) % loop.size()]];
            const Vec3 b = pts[loop[k]];
            const Vec3 c = pts[loop[(k + 1) % loop.size()]];
            if (length(cross(b - a, c - b)) > 1.0e-6f * scale * scale) {
                clean.push_back(loop[k]);
            }
        }
        if (clean.size() < 3) {
            continue;
        }
        ConvexPolyhedron::Face f;
        f.normal = n;
        f32 off = -kMaxFloat;
        for (u32 v : clean) {
            off = std::max(off, dot(n, pts[v]));
        }
        f.offset = off;
        f.firstIndex = static_cast<u32>(out.faceIndices.size());
        f.indexCount = static_cast<u32>(clean.size());
        for (u32 v : clean) {
            out.faceIndices.push_back(vid(v));
        }
        out.faces.push_back(f);
    }
    finalizePolyhedron(out);
    if (out.faces.size() < 4) {
        return makeError(ErrorCode::InvalidArgument, "convex hull is degenerate");
    }
    return out;
}

void finalizePolyhedron(ConvexPolyhedron& poly) {
    poly.edges.clear();
    poly.edgeDirections.clear();
    for (const auto& f : poly.faces) {
        for (u32 k = 0; k < f.indexCount; ++k) {
            const u32 a = poly.faceIndices[f.firstIndex + k];
            const u32 b = poly.faceIndices[f.firstIndex + (k + 1) % f.indexCount];
            const u32 lo = std::min(a, b);
            const u32 hi = std::max(a, b);
            bool found = false;
            for (usize e = 0; e < poly.edges.size(); e += 2) {
                if (poly.edges[e] == lo && poly.edges[e + 1] == hi) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                poly.edges.push_back(lo);
                poly.edges.push_back(hi);
                const Vec3 dir = normalize(poly.vertices[hi] - poly.vertices[lo]);
                bool parallel = false;
                for (const Vec3& d : poly.edgeDirections) {
                    if (std::fabs(dot(d, dir)) > 0.9999f) {
                        parallel = true;
                        break;
                    }
                }
                if (!parallel) {
                    poly.edgeDirections.push_back(dir);
                }
            }
        }
    }
    Vec3 c{};
    for (const Vec3& v : poly.vertices) {
        c += v;
    }
    poly.centroid = poly.vertices.empty() ? Vec3{} : c / static_cast<f32>(poly.vertices.size());
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE::detail
