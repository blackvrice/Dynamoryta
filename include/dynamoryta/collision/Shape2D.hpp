#pragma once
// 2D 충돌 모양 (collision 모듈).
//
// Shape3D 와 동일한 불변 공유 데이터 정책: ShapeRef2D (shared_ptr<const Shape2D>) 를 여러 몸체 · 콜라이더가 공유한다.
// 스레드 안전: 생성 후 읽기 전용이므로 여러 스레드 · 여러 월드에서 동시에 읽어도 안전하다.
//
// 지원 범위:
//   Circle         Dynamic 가능
//   Box            Dynamic 가능 (로컬 AABB, Transform2 와 결합 시 OBB)
//   Capsule        Dynamic 가능 (로컬 Y 축, halfHeight = 두 반원 중심 사이 거리의 반)
//   Segment        Static · Kinematic 전용 (두께 없는 선분)
//   ConvexPolygon  Dynamic 가능 (점 3 ~ kMaxPolygonVertices 개, 자동 반시계 볼록 껍질)
//   Compound       자식이 모두 Dynamic 지원일 때만 Dynamic 가능 (중첩 Compound 불가)

#include <memory>
#include <span>
#include <vector>

#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Types.hpp>
#include <dynamoryta/materials/Material.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

enum class ShapeType2D : u8 {
    Circle,
    Box,
    Capsule,
    Segment,
    ConvexPolygon,
    Compound,
};

// 2D 질량 특성 (로컬 좌표, inertia 는 질량 중심 기준 스칼라 관성 모멘트)
struct MassProperties2D {
    f32 mass = 0.f;
    Vec2 centerOfMass{};
    f32 inertia = 0.f;
};

class Shape2D;
using ShapeRef2D = std::shared_ptr<const Shape2D>;

class DYNAMORYTA_API Shape2D {
public:
    virtual ~Shape2D();
    Shape2D(const Shape2D&) = delete;
    Shape2D& operator=(const Shape2D&) = delete;

    [[nodiscard]] ShapeType2D type() const noexcept { return m_type; }
    [[nodiscard]] const Aabb2& localBounds() const noexcept { return m_localBounds; }
    [[nodiscard]] bool isConvex() const noexcept {
        return m_type == ShapeType2D::Circle || m_type == ShapeType2D::Box || m_type == ShapeType2D::Capsule ||
               m_type == ShapeType2D::ConvexPolygon;
    }
    [[nodiscard]] bool supportsDynamic() const noexcept;
    [[nodiscard]] MassProperties2D massProperties(f32 density) const;
    [[nodiscard]] Aabb2 computeBounds(const Transform2& xf) const noexcept;

protected:
    Shape2D(ShapeType2D type, const Aabb2& bounds) noexcept : m_type(type), m_localBounds(bounds) {}
    void setLocalBounds(const Aabb2& b) noexcept { m_localBounds = b; }

private:
    ShapeType2D m_type;
    Aabb2 m_localBounds;
};

class DYNAMORYTA_API CircleShape2D final : public Shape2D {
public:
    explicit CircleShape2D(f32 radius) noexcept;
    [[nodiscard]] f32 radius() const noexcept { return m_radius; }

private:
    f32 m_radius;
};

class DYNAMORYTA_API BoxShape2D final : public Shape2D {
public:
    explicit BoxShape2D(Vec2 halfExtents) noexcept;
    [[nodiscard]] Vec2 halfExtents() const noexcept { return m_halfExtents; }

private:
    Vec2 m_halfExtents;
};

class DYNAMORYTA_API CapsuleShape2D final : public Shape2D {
public:
    CapsuleShape2D(f32 halfHeight, f32 radius) noexcept;
    [[nodiscard]] f32 halfHeight() const noexcept { return m_halfHeight; }
    [[nodiscard]] f32 radius() const noexcept { return m_radius; }

private:
    f32 m_halfHeight;
    f32 m_radius;
};

class DYNAMORYTA_API SegmentShape2D final : public Shape2D {
public:
    SegmentShape2D(Vec2 a, Vec2 b) noexcept;
    [[nodiscard]] Vec2 a() const noexcept { return m_a; }
    [[nodiscard]] Vec2 b() const noexcept { return m_b; }

private:
    Vec2 m_a;
    Vec2 m_b;
};

class DYNAMORYTA_API ConvexPolygonShape2D final : public Shape2D {
public:
    static constexpr usize kMaxPolygonVertices = 64;

    ConvexPolygonShape2D(std::vector<Vec2> vertices, std::vector<Vec2> normals, Vec2 centroid);
    [[nodiscard]] std::span<const Vec2> vertices() const noexcept { return m_vertices; }
    [[nodiscard]] std::span<const Vec2> normals() const noexcept { return m_normals; }
    [[nodiscard]] Vec2 centroid() const noexcept { return m_centroid; }

private:
    std::vector<Vec2> m_vertices;
    std::vector<Vec2> m_normals;
    Vec2 m_centroid{};
};

struct CompoundChild2D {
    ShapeRef2D shape;
    Transform2 localTransform{};
    bool hasMaterial = false;
    Material material{};
};

class DYNAMORYTA_API CompoundShape2D final : public Shape2D {
public:
    explicit CompoundShape2D(std::vector<CompoundChild2D> children);
    [[nodiscard]] std::span<const CompoundChild2D> children() const noexcept { return m_children; }

private:
    std::vector<CompoundChild2D> m_children;
};

// ---------------------------------------------------------------- 팩토리 함수
[[nodiscard]] DYNAMORYTA_API ShapeRef2D CircleShape(f32 radius);
[[nodiscard]] DYNAMORYTA_API ShapeRef2D BoxShape2(Vec2 halfExtents);
[[nodiscard]] DYNAMORYTA_API ShapeRef2D CapsuleShape2(f32 halfHeight, f32 radius);
[[nodiscard]] DYNAMORYTA_API ShapeRef2D SegmentShape2(Vec2 a, Vec2 b);
[[nodiscard]] DYNAMORYTA_API Result<ShapeRef2D> ConvexPolygonShape(std::span<const Vec2> points);
[[nodiscard]] DYNAMORYTA_API Result<ShapeRef2D> CompoundShape2(std::span<const CompoundChild2D> children);

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
