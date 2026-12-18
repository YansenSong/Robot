#include "smac_neupan_bridge/rules_state.hpp"
#include <stdexcept>
#include <string>

void require(bool value)
{
  if (!value) {throw std::runtime_error("rules state regression");}
}

int main()
{
  using nlohmann::json;
  using smac_neupan_bridge::normalizeRulesState;
  const auto waiting = normalizeRulesState(json::parse(R"({"ready":false,"map_key":null,"map_id":null,"map_version_id":null,"mask_stamp":null})"));
  for (const auto * key : {"map_key", "map_id", "map_version_id"}) {
    require(waiting.value(key, std::string{}).empty());
  }
  require(!waiting.value("ready", false));
  require(waiting.at("mask_stamp").value("sec", -1) == -1);
  const auto ready = json::parse(R"({"ready":true,"map_key":"key","map_id":"id","map_version_id":"v1","mask_stamp":{"sec":12,"nanosec":3}})");
  require(normalizeRulesState(ready) == ready);
  require(normalizeRulesState(json::object()).value("map_id", std::string{}).empty());
  bool rejected = false;
  try {
    normalizeRulesState(json{{"map_id", 42}}).value("map_id", std::string{});
  } catch (const json::type_error &) {rejected = true;}
  require(rejected);
}
