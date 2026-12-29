#pragma once
// 32-레이어 대칭 충돌 필터 매트릭스 (collision 모듈, v0.4.0).
// 레이어 인덱스(0..31)별 이름 및 상호 충돌 규칙을 선언적으로 관리하고 CollisionFilter를 생성한다.

#include <array>
#include <string>
#include <string_view>

#include <dynamoryta/core/Config.hpp>
#include <dynamoryta/core/Types.hpp>

namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE {

/// 최대 32개 물리 레이어 간 대칭 충돌 규칙을 관리하는 매트릭스.
class CollisionLayerMatrix {
public:
    static constexpr u32 kMaxLayers = 32;

    /// 기본 생성자: 모든 레이어 쌍이 충돌하도록 초기화한다.
    CollisionLayerMatrix() { m_masks.fill(0xFFFF'FFFFu); }

    /// 모든 레이어 간 충돌을 허용한다.
    void enableAll() noexcept { m_masks.fill(0xFFFF'FFFFu); }

    /// 모든 레이어 간 충돌을 차단한다.
    void disableAll() noexcept { m_masks.fill(0u); }

    /// 레이어 인덱스의 사람이 읽을 수 있는 이름을 설정한다.
    bool setLayerName(u32 layerIndex, std::string name) {
        if (layerIndex >= kMaxLayers) {
            return false;
        }
        m_names[layerIndex] = std::move(name);
        return true;
    }

    /// 레이어 이름을 반환한다 (미설정 시 빈 문자열).
    [[nodiscard]] std::string_view layerName(u32 layerIndex) const noexcept {
        if (layerIndex >= kMaxLayers) {
            return {};
        }
        return m_names[layerIndex];
    }

    /// 두 레이어 간 대칭 충돌 허용 여부를 설정한다.
    bool setCollision(u32 layerA, u32 layerB, bool enabled) noexcept {
        if (layerA >= kMaxLayers || layerB >= kMaxLayers) {
            return false;
        }
        const u32 bitA = (1u << layerA);
        const u32 bitB = (1u << layerB);
        if (enabled) {
            m_masks[layerA] |= bitB;
            m_masks[layerB] |= bitA;
        } else {
            m_masks[layerA] &= ~bitB;
            m_masks[layerB] &= ~bitA;
        }
        return true;
    }

    /// 두 레이어 간 충돌 가능 여부를 조회한다.
    [[nodiscard]] bool canCollide(u32 layerA, u32 layerB) const noexcept {
        if (layerA >= kMaxLayers || layerB >= kMaxLayers) {
            return false;
        }
        return (m_masks[layerA] & (1u << layerB)) != 0u;
    }

    /// 지정 레이어의 충돌 비트마스크를 반환한다.
    [[nodiscard]] u32 maskFor(u32 layerIndex) const noexcept {
        return layerIndex < kMaxLayers ? m_masks[layerIndex] : 0u;
    }

    /// 지정 레이어와 그룹에 대응하는 CollisionFilter를 생성한다.
    [[nodiscard]] CollisionFilter makeFilter(u32 layerIndex, i32 group = 0) const noexcept {
        if (layerIndex >= kMaxLayers) {
            return CollisionFilter{0u, 0u, group};
        }
        return CollisionFilter{1u << layerIndex, m_masks[layerIndex], group};
    }

private:
    std::array<u32, kMaxLayers> m_masks{};
    std::array<std::string, kMaxLayers> m_names{};
};

} // namespace dynamoryta::inline DYNAMORYTA_ABI_NAMESPACE
