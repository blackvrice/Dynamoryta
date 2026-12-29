// Dynamoryta v0.4.0 단위 테스트: CollisionLayerMatrix 및 버전 확인
#include <doctest/doctest.h>

#include <dynamoryta/collision/CollisionMatrix.hpp>
#include <dynamoryta/core/Version.hpp>

TEST_CASE("Dynamoryta v0.4.0: version check") {
    CHECK(DYNAMORYTA_VERSION_MAJOR == 0);
    CHECK(DYNAMORYTA_VERSION_MINOR == 4);
    CHECK(DYNAMORYTA_VERSION_PATCH == 0);
}

TEST_CASE("Dynamoryta v0.4.0: CollisionLayerMatrix symmetric rules and filter generation") {
    dynamoryta::CollisionLayerMatrix matrix;
    constexpr dynamoryta::u32 kPlayer = 0;
    constexpr dynamoryta::u32 kEnemy = 1;
    constexpr dynamoryta::u32 kProjectile = 2;

    CHECK(matrix.setLayerName(kPlayer, "Player"));
    CHECK(matrix.setLayerName(kEnemy, "Enemy"));
    CHECK(matrix.setLayerName(kProjectile, "Projectile"));
    CHECK(matrix.layerName(kPlayer) == "Player");
    CHECK_FALSE(matrix.setLayerName(32, "OutOfBounds"));

    // 기본값: 모두 충돌
    CHECK(matrix.canCollide(kPlayer, kProjectile));

    // 플레이어-투사체 충돌 비활성화 (대칭 확인)
    CHECK(matrix.setCollision(kPlayer, kProjectile, false));
    CHECK_FALSE(matrix.canCollide(kPlayer, kProjectile));
    CHECK_FALSE(matrix.canCollide(kProjectile, kPlayer));
    CHECK(matrix.canCollide(kEnemy, kProjectile));

    auto fPlayer = matrix.makeFilter(kPlayer);
    auto fEnemy = matrix.makeFilter(kEnemy);
    auto fProj = matrix.makeFilter(kProjectile);

    CHECK_FALSE(dynamoryta::shouldCollide(fPlayer, fProj));
    CHECK(dynamoryta::shouldCollide(fEnemy, fProj));
    CHECK(dynamoryta::shouldCollide(fPlayer, fEnemy));
}
