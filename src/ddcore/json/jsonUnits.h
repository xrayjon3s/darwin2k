#ifndef jsonUnitsh
#define jsonUnitsh

// Units in the names of values, such as angle_deg. Not installed.

#include <string>
#include <string_view>

namespace json {
namespace internal {

struct Unit {
  std::string_view name;
  /// Units with the same dimension can be converted into each other.
  std::string_view dimension;
  double toSi;
};

/// Returns nullptr for an unknown name.
const Unit *findUnit(std::string_view name);

/** Splits angle_deg into the quantity (angle) and its unit. Returns nullptr if
 * the key does not end with a unit. */
const Unit *splitUnit(std::string_view key, std::string_view *quantity);

/// Keys for a quantity in all units of the dimension: "angle_rad, angle_deg".
std::string quantityKeys(std::string_view quantity, std::string_view dimension);

}  // namespace internal
}  // namespace json

#endif
