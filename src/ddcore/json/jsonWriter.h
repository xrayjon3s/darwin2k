#ifndef jsonWriterh
#define jsonWriterh

#include <optional>
#include <string>

#include "jsonError.h"
#include "jsonParser.h"
#include "jsonValue.h"

namespace json {

struct WriteOptions {
  Syntax syntax = Syntax::kJson;
  /// Spaces per level; 0 writes JSON on one line without spaces.
  int indent = 0;
  /** With indentation, arrays and objects that contain no other array or object
   * are written on one line if they end before this column. 0 puts every
   * element on its own line. Strings in Hjson always get their own line, since
   * they would need quotes otherwise. */
  int lineWidth = 80;

  static WriteOptions pretty() {
    WriteOptions options;
    options.indent = 2;
    return options;
  }

  /** For files that people edit: no root braces, no commas between lines, and
   * quotes only where they are needed or make a string less confusing. */
  static WriteOptions hjson() {
    WriteOptions options = pretty();
    options.syntax = Syntax::kHjson;
    return options;
  }
};

/** Converts a value to text. Parsing the text gives an equal value.
 * Returns nothing and fills in *error (which may be null) if the value has no
 * JSON form: infinities, NaN, strings that are not UTF-8, or more than 1000
 * levels of nesting. */
std::optional<std::string> write(const Value &value,
                                 const WriteOptions &options, Error *error);

/// Writes a file that ends with a newline. Returns false on failure.
bool writeFile(const std::string &filename, const Value &value,
               const WriteOptions &options, Error *error);

}  // namespace json

#endif
