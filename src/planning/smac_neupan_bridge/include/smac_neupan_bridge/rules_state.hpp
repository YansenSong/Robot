#pragma once

#include <nlohmann/json.hpp>

namespace smac_neupan_bridge
{
// The area_rules publisher uses null until map identity and mask are available.
// Normalize only these optional fields; malformed non-null values must still fail.
inline nlohmann::json normalizeRulesState(nlohmann::json state)
{
  for (const auto * key : {"map_key", "map_id", "map_version_id"}) {
    if (state.contains(key) && state.at(key).is_null()) {
      state[key] = "";
    }
  }
  if (state.contains("mask_stamp") && state.at("mask_stamp").is_null()) {
    state["mask_stamp"] = nlohmann::json::object();
  }
  return state;
}
}  // namespace smac_neupan_bridge
