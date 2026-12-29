#ifndef jsonErrorh
#define jsonErrorh

#include <string>

namespace json {

/** A problem found while parsing, reading, or writing JSON. */
struct Error {
  /// file name, or empty
  std::string source;
  /// position in the source, counted from 1 (columns in characters); 0 if
  /// unknown
  int line = 0;
  int column = 0;
  /// path to the offending value, e.g. components[2].class; may be empty
  std::string path;
  std::string message;

  /** Everything that is known on one line, e.g.
   * rover.hjson:12:14: components[2].class: expected string, found number */
  std::string toString() const;
};

}  // namespace json

#endif
