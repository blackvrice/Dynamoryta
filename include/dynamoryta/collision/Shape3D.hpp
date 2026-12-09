#pragma once
// 3D 충돌 모양 (collision 모듈).
//
// 모양은 바꿀 수 없는 (immutable) 공유 데이터다: ShapeRef3D (shared_ptr<const Shape3D>) 하나를 여러 몸체가 같이 쓴다.
// 몸체는 모양 + 자기 변환 · 재질만 가진다 (모양 데이터와 몸체 인스턴스 분리).
// 스레드 안전: 만든 뒤에는 읽기 전용이라 여러 스레드 · 여러 월드에서 동시에 써도 된다.
//
// 지원 범위
//   모양          Dynamic 몸체   비고
//   Sphere        예
//   Box           예             halfExtents (반 길이)
//   Capsule       예             로컬 Y 축, halfHeight = 두 반구 중심 사이 거리의 반
//   Cylinder      예             로컬 Y 축. 다른 모양과의 접촉은 일반 볼록 경로 (GJK/EPA + 접촉 유지)
//   ConvexHull    예             점 4 ~ kMaxHullPoints 개, 같은 평면의 삼각형은 다각형 면으로 합친다
//   TriangleMesh  아니오         Static · Kinematic 전용 (오목 · 열린 메시는 질량 · 내부를 정의할 수 없다)
//   HeightField   아니오         Static · Kinematic 전용
//   Plane         아니오         Static 전용, 무한 반공간 (법선 반대쪽이 안)
//   Compound      자식이 모두 볼록일 때만  자식은 Compound 가 아니어야 한다 (한 단계)
//
// 단위: 미터 · 킬로그램 · 초. 밀도는 재질 (Material::density).

#include <memory>
#include <span>
#include <vector>

#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Types.hpp>
#include <dynamoryta/materials/Material.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

enum class ShapeType3D : u8 {
    Sphere,
    Box,
    Capsule,
    Cylinder,
    ConvexHull,
    TriangleMesh,
    HeightField,
    Plane,
    Compound,
};

// 질량 특성 (모양의 로컬 좌표). inertia 는 질량 중심 기준
struct MassProperties3D {
    f32 mass = 0.f;
    Vec3 centerOfMass{};
    Mat3 inertia = Mat3::zero();
};

class Shape3D;
using ShapeRef3D = std::shared_ptr<const Shape3D>;

class DYNAMORYTA_API Shape3D {
public:
    virtual ~Shape3D();
    Shape3D(const Shape3D&) = delete;
    Shape3D& operator=(const Shape3D&) = delete;

    [[nodiscard]] ShapeType3D type() const noexcept { return m_type; }
    [[nodiscard]] const Aabb3& localBounds() const noexcept { return m_localBounds; }
    // GJK 가 바로 다루는 볼록 모양인가 (Sphere · Box · Capsule · Cylinder · ConvexHull)
    [[nodiscard]] bool isConvex() const noexcept { return m_type <= ShapeType3D::ConvexHull; }
    // Dynamic 몸체에 쓸 수 있는가
    [[nodiscard]] bool supportsDynamic() const noexcept;
    // 밀도로 계산한 질량 특성. 질량이 정의되지 않는 모양 (메시 · 높이장 · 평면) 은 mass = 0
    [[nodiscard]] MassProperties3D massProperties(f32 density) const;

protected:
    Shape3D(ShapeType3D type, const Aabb3& bounds) noexcept : m_type(type), m_localBounds(bounds) {}
    void setLocalBounds(const Aabb3& b) noexcept { m_localBounds = b; }

private:
    ShapeType3D m_type;
    Aabb3 m_localBounds;
};

class DYNAMORYTA_API SphereShape3D final : public Shape3D {
public:
    explicit SphereShape3D(f32 radius) noexcept;
    [[nodiscard]] f32 radius() const noexcept { return m_radius; }

private:
    f32 m_radius;
};

// 볼록 다면체 표현 (Box · ConvexHull 공통). 면은 바깥 법선, 정점은 반시계 (바깥에서 볼 때)
struct ConvexPolyhedron {
    struct Face {
        Vec3 normal;
        f32 offset = 0.f; // dot(normal, p) = offset 인 평면
        u32 firstIndex = 0;
        u32 indexCount = 0;
    };
    std::vector<Vec3> vertices;
    std::vector<u32> faceIndices; // 면마다 firstIndex 부터 indexCount 개
    std::vector<Face> faces;
    std::vector<u32> edges;           // 모서리마다 정점 번호 두 개 (중복 없음)
    std::vector<Vec3> edgeDirections; // 서로 평행하지 않은 모서리 방향 (SAT 용, 단위 벡터)
    Vec3 centroid{};                  // 정점 평균 (안쪽 점)
};

class DYNAMORYTA_API BoxShape3D final : public Shape3D {
public:
    explicit BoxShape3D(Vec3 halfExtents);
    [[nodiscard]] Vec3 halfExtents() const noexcept { return m_halfExtents; }
    [[nodiscard]] const ConvexPolyhedron& polyhedron() const noexcept { return m_poly; }

private:
    Vec3 m_halfExtents;
    ConvexPolyhedron m_poly;
};

class DYNAMORYTA_API CapsuleShape3D final : public Shape3D {
public:
    CapsuleShape3D(f32 halfHeight, f32 radius) noexcept;
    [[nodiscard]] f32 halfHeight() const noexcept { return m_halfHeight; }
    [[nodiscard]] f32 radius() const noexcept { return m_radius; }

private:
    f32 m_halfHeight;
    f32 m_radius;
};

class DYNAMORYTA_API CylinderShape3D final : public Shape3D {
public:
    CylinderShape3D(f32 halfHeight, f32 radius) noexcept;
    [[nodiscard]] f32 halfHeight() const noexcept { return m_halfHeight; }
    [[nodiscard]] f32 radius() const noexcept { return m_radius; }

private:
    f32 m_halfHeight;
    f32 m_radius;
};

class DYNAMORYTA_API ConvexHullShape3D final : public Shape3D {
public:
    static constexpr usize kMaxHullPoints = 1024;
    // 직접 만들지 않는다 — ConvexHullShape() 를 쓴다 (입력 검증 · 볼록 껍질 계산)
    explicit ConvexHullShape3D(ConvexPolyhedron poly);
    [[nodiscard]] const ConvexPolyhedron& polyhedron() const noexcept { return m_poly; }

private:
    ConvexPolyhedron m_poly;
};

// 삼각형 메시 (정적). 삼각형마다 BVH 로 찾는다. 서브 모양 ID = 삼각형 번호
class DYNAMORYTA_API TriangleMeshShape3D final : public Shape3D {
public:
    struct Node {
        Aabb3 bounds;
        u32 left = 0;       // 내부 노드: 왼쪽 자식 (오른쪽 = left + 1 이 아니라 right)
        u32 right = 0;      //
        u32 firstTri = 0;   // 잎: 삼각형 순서 배열의 시작
        u32 triCount = 0;   // 잎이면 > 0
    };
    TriangleMeshShape3D(std::vector<Vec3> vertices, std::vector<u32> indices);
    [[nodiscard]] std::span<const Vec3> vertices() const noexcept { return m_vertices; }
    [[nodiscard]] std::span<const u32> indices() const noexcept { return m_indices; }
    [[nodiscard]] usize triangleCount() const noexcept { return m_indices.size() / 3; }
    [[nodiscard]] std::span<const Node> nodes() const noexcept { return m_nodes; }
    [[nodiscard]] std::span<const u32> triangleOrder() const noexcept { return m_triOrder; }
    void triangle(usize index, Vec3& a, Vec3& b, Vec3& c) const noexcept {
        a = m_vertices[m_indices[index * 3 + 0]];
        b = m_vertices[m_indices[index * 3 + 1]];
        c = m_vertices[m_indices[index * 3 + 2]];
    }

private:
    std::vector<Vec3> m_vertices;
    std::vector<u32> m_indices;
    std::vector<Node> m_nodes;
    std::vector<u32> m_triOrder;
};

// 높이장 (정적). 로컬 XZ 격자, 높이 = Y. 칸 (x, z) 은 삼각형 두 개 — 서브 모양 ID = (z × (columns−1) + x) × 2 + {0,1}
class DYNAMORYTA_API HeightFieldShape3D final : public Shape3D {
public:
    HeightFieldShape3D(u32 columns, u32 rows, std::vector<f32> heights, Vec3 scale);
    [[nodiscard]] u32 columns() const noexcept { return m_columns; }
    [[nodiscard]] u32 rows() const noexcept { return m_rows; }
    [[nodiscard]] Vec3 scale() const noexcept { return m_scale; }
    [[nodiscard]] f32 height(u32 x, u32 z) const noexcept { return m_heights[z * m_columns + x]; }
    [[nodiscard]] Vec3 vertex(u32 x, u32 z) const noexcept {
        return {static_cast<f32>(x) * m_scale.x, height(x, z) * m_scale.y, static_cast<f32>(z) * m_scale.z};
    }
    // 칸 (x, z) 의 삼각형 k (0, 1)
    void cellTriangle(u32 x, u32 z, u32 k, Vec3& a, Vec3& b, Vec3& c) const noexcept;
    // 칸마다 최소 · 최대 높이 (질의 가지치기용)
    [[nodiscard]] f32 cellMinHeight(u32 x, u32 z) const noexcept { return m_cellMin[z * (m_columns - 1) + x]; }
    [[nodiscard]] f32 cellMaxHeight(u32 x, u32 z) const noexcept { return m_cellMax[z * (m_columns - 1) + x]; }

private:
    u32 m_columns;
    u32 m_rows;
    std::vector<f32> m_heights;
    std::vector<f32> m_cellMin;
    std::vector<f32> m_cellMax;
    Vec3 m_scale;
};

// 무한 평면 (반공간 dot(n, p) ≤ d 가 안쪽). Static 전용
class DYNAMORYTA_API PlaneShape3D final : public Shape3D {
public:
    static constexpr f32 kHalfSize = 1.0e5f; // 광역 단계용 유한 상자의 반 크기
    PlaneShape3D(Vec3 normal, f32 offset) noexcept;
    [[nodiscard]] Vec3 normal() const noexcept { return m_normal; }
    [[nodiscard]] f32 offset() const noexcept { return m_offset; }

private:
    Vec3 m_normal;
    f32 m_offset;
};

struct CompoundChild3D {
    ShapeRef3D shape;
    Transform3 localTransform{};
    bool hasMaterial = false; // true 면 이 자식은 몸체 재질 대신 material 을 쓴다
    Material material{};
};

class DYNAMORYTA_API CompoundShape3D final : public Shape3D {
public:
    explicit CompoundShape3D(std::vector<CompoundChild3D> children);
    [[nodiscard]] std::span<const CompoundChild3D> children() const noexcept { return m_children; }

private:
    std::vector<CompoundChild3D> m_children;
};

// ---------------------------------------------------------------- 만들기
// 기본 모양: 인자가 잘못되면 (0 이하 · 무한 · NaN) nullptr — createBody 가 InvalidArgument 로 거른다.
[[nodiscard]] DYNAMORYTA_API ShapeRef3D SphereShape(f32 radius);
[[nodiscard]] DYNAMORYTA_API ShapeRef3D BoxShape(Vec3 halfExtents);
[[nodiscard]] DYNAMORYTA_API ShapeRef3D CapsuleShape(f32 halfHeight, f32 radius);
[[nodiscard]] DYNAMORYTA_API ShapeRef3D CylinderShape(f32 halfHeight, f32 radius);
[[nodiscard]] DYNAMORYTA_API ShapeRef3D PlaneShape(Vec3 normal, f32 offset);
// 점들의 볼록 껍질. 점이 4 개 미만 · 한 평면 위 · kMaxHullPoints 초과 · NaN 이면 InvalidArgument
[[nodiscard]] DYNAMORYTA_API Result<ShapeRef3D> ConvexHullShape(std::span<const Vec3> points);
// indices 는 삼각형마다 3 개 (반시계 = 앞면). 범위 밖 인덱스 · 퇴화만 있는 메시는 InvalidArgument
[[nodiscard]] DYNAMORYTA_API Result<ShapeRef3D> TriangleMeshShape(std::span<const Vec3> vertices,
                                                                 std::span<const u32> indices);
// heights 는 rows × columns (행 = z). columns · rows ≥ 2
[[nodiscard]] DYNAMORYTA_API Result<ShapeRef3D> HeightFieldShape(u32 columns, u32 rows, std::span<const f32> heights,
                                                                Vec3 scale);
// 자식 1 개 이상, 자식이 Compound · Plane 이면 InvalidArgument
[[nodiscard]] DYNAMORYTA_API Result<ShapeRef3D> CompoundShape(std::span<const CompoundChild3D> children);

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
