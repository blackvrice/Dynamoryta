#pragma once
// 물리 공간 질의 (query 모듈): Raycast · Overlap · ShapeCast · ClosestPoint.
//
// 순서 보장 정책:
//   - raycastClosest / shapeCastClosest / closestPoint: 가장 가까운 단일 결과 (결정론적 동점 규칙)
//   - raycastAll: 거리(fraction) 오름차순 정렬 보장
//   - overlap* / raycastAny: 결과 순서 미보장 (호출자가 필요 시 정렬; Deterministic 모드에서는 핸들 순 정렬 가능)

#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Types.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

struct QueryFilter2D {
    u32 layer = 0xFFFF'FFFFu;
    u32 mask = 0xFFFF'FFFFu;
    bool includeTriggers = false;
    bool includeStatic = true;
    bool includeKinematic = true;
    bool includeDynamic = true;
    BodyId2D ignoreBody{};

    [[nodiscard]] bool accepts(BodyId2D body, BodyType type, const CollisionFilter& cf, bool isTrigger) const noexcept {
        if (ignoreBody.valid() && body == ignoreBody) {
            return false;
        }
        if (isTrigger && !includeTriggers) {
            return false;
        }
        if (type == BodyType::Static && !includeStatic) {
            return false;
        }
        if (type == BodyType::Kinematic && !includeKinematic) {
            return false;
        }
        if (type == BodyType::Dynamic && !includeDynamic) {
            return false;
        }
        return (layer & cf.mask) != 0 && (cf.layer & mask) != 0;
    }
};

struct QueryFilter3D {
    u32 layer = 0xFFFF'FFFFu;
    u32 mask = 0xFFFF'FFFFu;
    bool includeTriggers = false;
    bool includeStatic = true;
    bool includeKinematic = true;
    bool includeDynamic = true;
    BodyId ignoreBody{};

    [[nodiscard]] bool accepts(BodyId body, BodyType type, const CollisionFilter& cf, bool isTrigger) const noexcept {
        if (ignoreBody.valid() && body == ignoreBody) {
            return false;
        }
        if (isTrigger && !includeTriggers) {
            return false;
        }
        if (type == BodyType::Static && !includeStatic) {
            return false;
        }
        if (type == BodyType::Kinematic && !includeKinematic) {
            return false;
        }
        if (type == BodyType::Dynamic && !includeDynamic) {
            return false;
        }
        return (layer & cf.mask) != 0 && (cf.layer & mask) != 0;
    }
};

// ---------------------------------------------------------------- 2D 질의 결과
struct RaycastHit2D {
    BodyId2D body{};
    ColliderId2D collider{};
    Vec2 point{};
    Vec2 normal{};
    f32 fraction = 0.f; // [0, 1]
    f32 distance = 0.f;
};

struct OverlapHit2D {
    BodyId2D body{};
    ColliderId2D collider{};
};

struct ShapeCastHit2D {
    BodyId2D body{};
    ColliderId2D collider{};
    Vec2 point{};
    Vec2 normal{};
    f32 fraction = 0.f;
    bool initialOverlap = false;
};

struct ClosestPointHit2D {
    BodyId2D body{};
    ColliderId2D collider{};
    Vec2 point{};
    f32 distance = 0.f;
};

// ---------------------------------------------------------------- 3D 질의 결과
struct RaycastHit3D {
    BodyId body{};
    ColliderId collider{};
    Vec3 point{};
    Vec3 normal{};
    f32 fraction = 0.f; // [0, 1]
    f32 distance = 0.f;
};

struct OverlapHit3D {
    BodyId body{};
    ColliderId collider{};
};

struct ShapeCastHit3D {
    BodyId body{};
    ColliderId collider{};
    Vec3 point{};
    Vec3 normal{};
    f32 fraction = 0.f;
    bool initialOverlap = false;
};

struct ClosestPointHit3D {
    BodyId body{};
    ColliderId collider{};
    Vec3 point{};
    f32 distance = 0.f;
};

// 병렬 배치 질의 입력 (v0.3.0 Parallel Query 지원)
struct Ray2D {
    Vec2 origin{};
    Vec2 direction{1.f, 0.f};
    f32 maxDistance = 1000.f;
};

struct Ray3D {
    Vec3 origin{};
    Vec3 direction{1.f, 0.f, 0.f};
    f32 maxDistance = 1000.f;
};

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
