#pragma once
// 질점 (질량 1) 속도 명령 (dynamics 모듈). Sandbox 의 물리 명령 (ctx.applyForce · applyImpulse · setVelocity,
// ADR-0149) 적용 식을 추출했다 — 같은 입력에 비트 단위로 같은 결과.
// 스레드 안전: 상태 없는 함수.

#include <dynamoryta/core/Math.hpp>
#include <dynamoryta/core/Types.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

enum class VelocityCommandKind : u8 {
    Force,       // v + value × dt   (질량 1 — 힘 = 가속도)
    Impulse,     // v + value        (질량 1 — 충격 = 속도 변화)
    SetVelocity, // value
};

[[nodiscard]] DYNAMORYTA_API Vec2 applyVelocityCommand(Vec2 velocity, VelocityCommandKind kind, Vec2 value,
                                                      f32 dt) noexcept;

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
