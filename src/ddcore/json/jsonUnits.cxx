#include "jsonUnits.h"

namespace json {
namespace internal {

namespace {

constexpr double kPi = 3.14159265358979323846;

// What the parameters, module parameters, and components of darwin2k need. In
// names, _per_ stands for division.
constexpr Unit kUnits[] = {
    {"rad", "angle", 1},
    {"deg", "angle", kPi / 180},
    {"rad_per_s", "angular velocity", 1},
    {"deg_per_s", "angular velocity", kPi / 180},
    {"rpm", "angular velocity", kPi / 30},
    {"rad_per_s2", "angular acceleration", 1},
    {"deg_per_s2", "angular acceleration", kPi / 180},
    {"m", "length", 1},
    {"m_per_s", "velocity", 1},
    {"m_per_s2", "acceleration", 1},
    {"s", "time", 1},
    {"h", "time", 3600},
    {"kg", "mass", 1},
    {"kg_per_m", "mass per length", 1},
    {"kg_per_m3", "density", 1},
    {"kgm2", "inertia", 1},
    {"N", "force", 1},
    {"Nm", "torque", 1},
    {"Pa", "pressure", 1},
    {"m_per_rad", "lead", 1},
    {"N_per_m", "stiffness", 1},
    {"Ns_per_m", "damping", 1},
    {"Nms_per_rad", "angular damping", 1},
    {"A", "current", 1},
    {"Ohm", "resistance", 1},
    {"Nm_per_A", "torque constant", 1},
    {"rad_per_s_per_V", "speed constant", 1},
    {"rpm_per_V", "speed constant", kPi / 30},
    {"rad_per_s_per_Nm", "speed-torque gradient", 1},
    {"rpm_per_Nm", "speed-torque gradient", kPi / 30},
    {"N_per_A", "force constant", 1},
    {"m_per_s_per_V", "linear speed constant", 1},
    {"m_per_s_per_N", "speed-force gradient", 1},
    {"Nm2", "bending stiffness", 1},
};

}  // namespace

const Unit *findUnit(std::string_view name) {
  for (const Unit &unit : kUnits) {
    if (unit.name == name) return &unit;
  }
  return nullptr;
}

const Unit *splitUnit(std::string_view key, std::string_view *quantity) {
  // The longest suffix wins: speed_m_per_s is not a "speed_m_per" in s.
  for (size_t i = key.find('_', 1); i != std::string_view::npos;
       i = key.find('_', i + 1)) {
    if (const Unit *unit = findUnit(key.substr(i + 1))) {
      *quantity = key.substr(0, i);
      return unit;
    }
  }
  return nullptr;
}

std::string quantityKeys(std::string_view quantity,
                         std::string_view dimension) {
  std::string keys;
  for (const Unit &unit : kUnits) {
    if (unit.dimension != dimension) continue;
    if (!keys.empty()) keys += ", ";
    keys.append(quantity).append("_").append(unit.name);
  }
  return keys;
}

}  // namespace internal
}  // namespace json
