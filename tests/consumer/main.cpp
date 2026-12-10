// Dynamoryta::Physics 만 링크한 외부 소비자: 2D 원 커널과 3D 형상 · 충돌 API 를 패키지 헤더 · 라이브러리로 호출한다.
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
    std::printf("Dynamoryta %d.%d.%d consumer OK (sphere mass %.3f)\n", linkedVersion().major, linkedVersion().minor,
                linkedVersion().patch, static_cast<double>(m.mass));
    return 0;
}
