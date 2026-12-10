// 질점 속도 명령. Sandbox core/simulation/SimulationWorld.cpp applyPhysicsCommands 에서 추출 (식 그대로).

#include <dynamoryta/dynamics/VelocityCommand2D.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

Vec2 applyVelocityCommand(Vec2 v, VelocityCommandKind kind, Vec2 value, f32 dt) noexcept {
    switch (kind) {
    case VelocityCommandKind::Force:
        return v + value * dt;
    case VelocityCommandKind::Impulse:
        return v + value;
    case VelocityCommandKind::SetVelocity:
        return value;
    }
    return v;
}

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
