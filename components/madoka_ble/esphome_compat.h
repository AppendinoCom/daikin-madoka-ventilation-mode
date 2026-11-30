#pragma once
/**
 * esphome_compat.h — compile-time shims for ESPHome API changes.
 *
 * ESPHome renames/moves entity APIs every few releases. Instead of hard-coding
 * one version's API (and breaking on the next release), each shim here detects
 * which API the ESPHome being compiled against provides and uses that one.
 *
 * Adding a shim: write a detector with std::void_t, then branch with
 * `if constexpr` inside a template so the unused branch is never compiled.
 */

#include <type_traits>
#include <utility>

#include "esphome/components/fan/fan.h"

namespace madoka_ble {
namespace compat {

// ─── Fan preset modes ───────────────────────────────────────
// <= 2026.10: presets live on FanTraits:  traits.set_supported_preset_modes({...})
// >= 2026.11: presets live on the Fan:    fan->set_supported_preset_modes({...})
//             and get_traits() must call wire_preset_modes_(traits).

template<typename T, typename = void> struct FanOwnsPresetModes : std::false_type {};
template<typename T>
struct FanOwnsPresetModes<T, std::void_t<decltype(std::declval<T &>().set_supported_preset_modes(
                                 std::declval<std::initializer_list<const char *>>()))>> : std::true_type {};

}  // namespace compat
}  // namespace madoka_ble
