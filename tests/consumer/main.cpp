// Dynamoryta::Physics 만 링크한 외부 소비자: 2D 원 커널 · 3D 형상 · 2D/3D PhysicsWorld API 를 패키지 헤더 · 라이브러리로 호출한다.
#include <dynamoryta/physics.hpp>

#include <cmath>
#include <cstdio>

using namespace dynamoryta;

namespace {
bool solidRightOfTwo(void*, i32 tx, i32) {
    return tx >= 2;
}
} // namespace

int main() {
    if (linkedVersion().major != DYNAMORYTA_VERSION_MAJOR || linkedVersion().minor != DYNAMORYTA_VERSION_MINOR) {
        std::puts("header/library version mismatch");
        return 1;
    }
    // 1) v0.1.0 Sandbox 호환 커널
    const CircleOverlap o = circleOverlapPush({0.0f, 0.0f}, 0.5f, 1, {0.6f, 0.0f}, 0.5f, 2);
    if (!o.overlapping || std::fabs(o.push.x + 0.2f) > 1e-6f) {
        std::puts("circleOverlapPush failed");
        return 1;
    }
    const Vec2 p = resolveCircleTiles({1.8f, 0.5f}, 0.5f, &solidRightOfTwo, nullptr);
    if (std::fabs(p.x - 1.5f) > 1e-6f) {
        std::puts("resolveCircleTiles failed");
        return 1;
    }
    const auto t = sweepCircle(0.0, 0.0, 10.0, 0.0, 5.0, 0.0, 1.0);
    if (!t || std::fabs(*t - 0.4) > 1e-12) {
        std::puts("sweepCircle failed");
        return 1;
    }
    const Vec2 v = applyVelocityCommand({1.0f, 0.0f}, VelocityCommandKind::Impulse, {0.0f, 2.0f}, 1.0f / 30.0f);
    if (v.x != 1.0f || v.y != 2.0f) {
        std::puts("applyVelocityCommand failed");
        return 1;
    }
    const MassProperties3D m = SphereShape3D{0.5f}.massProperties(1000.0f);
    if (!(m.mass > 0.0f)) {
        std::puts("computeMass failed");
        return 1;
    }

    // 2) v0.2.0+ PhysicsWorld2D & PhysicsWorld3D
    {
        PhysicsWorld2D w2d;
        BodyDesc2D b{};
        b.position = {0.f, 5.f};
        b.shape = CircleShape(0.5f);
        auto id = w2d.createBody(b);
        if (!id || !w2d.stepFixed(1.f / 60.f)) {
            std::puts("PhysicsWorld2D consumer check failed");
            return 1;
        }
        if (!(w2d.position(*id)->y < 5.f)) {
            std::puts("PhysicsWorld2D gravity check failed");
            return 1;
        }
    }
    {
        PhysicsWorld3D w3d;
        BodyDesc3D b{};
        b.position = {0.f, 5.f, 0.f};
        b.shape = SphereShape(0.5f);
        auto id = w3d.createBody(b);
        if (!id || !w3d.stepFixed(1.f / 60.f)) {
            std::puts("PhysicsWorld3D consumer check failed");
            return 1;
        }
        if (!(w3d.position(*id)->y < 5.f)) {
            std::puts("PhysicsWorld3D gravity check failed");
            return 1;
        }
    }

    std::printf("Dynamoryta %d.%d.%d consumer OK (Axiontela %s, sphere mass %.3f)\n", linkedVersion().major,
                linkedVersion().minor, linkedVersion().patch, kAxiontelaVersionString, static_cast<double>(m.mass));
    return 0;
}
