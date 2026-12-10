// 원 두 개가 겹친 만큼 서로 밀어내고, 막힌 타일 밖으로 밀려나는 예제.
#include <cstdio>

#include <dynamoryta/physics.hpp>

using namespace dynamoryta;

int main() {
    Vec2 a{0.f, 0.f}, b{0.4f, 0.f};
    const CircleOverlap pa = circleOverlapPush(a, 0.3f, 1, b, 0.3f, 2);
    const CircleOverlap pb = circleOverlapPush(b, 0.3f, 2, a, 0.3f, 1);
    a = a + pa.push;
    b = b + pb.push;
    std::printf("a = (%.3f, %.3f), b = (%.3f, %.3f)\n", a.x, a.y, b.x, b.y);

    // x = 1 타일이 벽
    const SolidTileFn wall = [](void*, i32 x, i32) { return x == 1; };
    const Vec2 p = resolveCircleTiles({0.9f, 0.5f}, 0.3f, wall, nullptr);
    std::printf("pushed out of wall: (%.3f, %.3f)\n", p.x, p.y);

    if (const auto t = sweepCircle(-5.0, 0.0, 10.0, 0.0, 0.0, 0.0, 1.0)) {
        std::printf("ray hits circle at t = %.3f (Dynamoryta %s)\n", *t, kSdkVersionString);
    }
    return 0;
}
