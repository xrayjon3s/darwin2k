#ifndef jsonInternalh
#define jsonInternalh

// Helpers shared by the parser, reader, and writer. Not installed.

#include <string>
#include <string_view>

namespace json {
namespace internal {

/// Containers may never be nested deeper than this, since the code recurses.
constexpr int kNestingLimit = 1000;

/** Offset of the first byte that is not valid UTF-8, or npos. Overlong forms,
 * surrogates, and code points above U+10FFFF are invalid. */
size_t findInvalidUtf8(std::string_view text);

/** Converts a number that follows the JSON grammar, whatever the current
 * locale is. Overflow gives an infinity. */
double textToDouble(const std::string &text);

/** Shortest of the 15 to 17 digit forms that converts back to the same value.
 * Always has a '.' or an exponent, so that it is read back as a double. */
std::string doubleToText(double d);

/// Path segments: .key, ["odd key"], and [3].
std::string keySegment(std::string_view key);
std::string indexSegment(size_t index);

/// Turns joined segments into a path for people (no leading dot).
std::string joinedPath(const std::string &segments);

/// Appends a string literal; the text has to be valid UTF-8.
void appendQuoted(std::string_view text, std::string *out);

/// The text in quotes for messages, shortened if it is long.
std::string excerpt(std::string_view text);

// Hjson

/// Whether the text is true, false, null, or a number.
bool isScalarWord(std::string_view text);

/// Whether the text starts with #, //, or /*.
bool startsComment(std::string_view text);

/** Hjson reads a number or literal instead of an unquoted string if only
 * a comment, comma, or closing bracket follows on the line. */
bool readsAsScalar(std::string_view line);

/** An unquoted string goes on to the end of the line. Returns a description of
 * what it seems to include by mistake, or nullptr. */
const char *swallowedByString(std::string_view text);

/// Whether the text looks like the start of an object member, e.g. "kp: 3".
bool looksLikeMember(std::string_view text);

}  // namespace internal
}  // namespace json

#endif
