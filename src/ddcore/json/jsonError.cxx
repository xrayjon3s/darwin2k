#include "jsonError.h"

namespace json {

std::string Error::toString() const {
  std::string s;
  if (!source.empty()) s += source + ":";
  if (line > 0) {
    if (source.empty()) s += "line ";
    s += std::to_string(line) + ":" + std::to_string(column) + ":";
  }
  if (!s.empty()) s += " ";
  if (!path.empty()) s += path + ": ";
  return s + message;
}

}  // namespace json
