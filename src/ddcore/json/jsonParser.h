#ifndef jsonParserh
#define jsonParserh

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "jsonError.h"
#include "jsonValue.h"

namespace json {

enum class DuplicateKeys {
  kReject,
  /// The last value wins, but keeps the position of the first.
  kKeepLast
};

enum class Syntax {
  /** Hjson (https://hjson.github.io), for files that people edit: comments,
   * optional quotes, commas, and root braces, and multi-line strings. Every
   * JSON text is also Hjson with the same meaning. */
  kHjson,
  /// Strict JSON (RFC 8259), for data exchanged with other programs.
  kJson
};

struct ParseOptions {
  Syntax syntax = Syntax::kHjson;
  DuplicateKeys duplicateKeys = DuplicateKeys::kReject;
  /// Deepest nesting of arrays and objects; values above 1000 mean 1000.
  int maxDepth = 100;
  /// Name for messages; parseFile() uses the name of the file instead.
  std::string source;

  static ParseOptions json() {
    ParseOptions options;
    options.syntax = Syntax::kJson;
    return options;
  }
};

/** Parses a complete text, encoded as UTF-8. Returns nothing and fills in
 * *error (which may be null) if the text is not valid. Comments are not kept.
 *
 * An unquoted Hjson string includes everything up to the end of the line, also
 * a comma, closing bracket, or comment. That is valid but rarely intended, so
 * suspicious strings are added to *warnings (which may be null).
 *
 * Numbers without fraction and exponent become integers, and have to fit in 64
 * bits. Other numbers become doubles; ones too large for a double are errors.
 */
std::optional<Value> parse(std::string_view text, const ParseOptions &options,
                           Error *error,
                           std::vector<Error> *warnings = nullptr);

/// As parse(), and also fails if the file cannot be read.
std::optional<Value> parseFile(const std::string &filename,
                               const ParseOptions &options, Error *error,
                               std::vector<Error> *warnings = nullptr);

}  // namespace json

#endif
