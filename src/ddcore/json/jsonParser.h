#ifndef jsonParserh
#define jsonParserh

#include <optional>
#include <string>
#include <string_view>

#include "jsonError.h"
#include "jsonValue.h"

namespace json {

enum class DuplicateKeys {
  kReject,
  /// The last value wins, but keeps the position of the first.
  kKeepLast
};

struct ParseOptions {
  /// Allows // and /* */ comments. They are not kept.
  bool allowComments = false;
  /// Allows a comma after the last element of an array or object.
  bool allowTrailingCommas = false;
  DuplicateKeys duplicateKeys = DuplicateKeys::kReject;
  /// Deepest nesting of arrays and objects; values above 1000 mean 1000.
  int maxDepth = 100;

  /// For files that people edit: comments and trailing commas.
  static ParseOptions relaxed() {
    ParseOptions options;
    options.allowComments = true;
    options.allowTrailingCommas = true;
    return options;
  }
};

/** Parses a complete JSON text (RFC 8259, encoded as UTF-8). Returns nothing
 * and fills in *error (which may be null) if the text is not valid.
 *
 * Numbers without fraction and exponent become integers, and have to fit in 64
 * bits. Other numbers become doubles; ones too large for a double are errors.
 */
std::optional<Value> parse(std::string_view text, const ParseOptions &options,
                           Error *error);

/// As parse(), and also fails if the file cannot be read.
std::optional<Value> parseFile(const std::string &filename,
                               const ParseOptions &options, Error *error);

}  // namespace json

#endif
