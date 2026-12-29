#ifndef jsonIncludeh
#define jsonIncludeh

#include <optional>
#include <string>
#include <vector>

#include "jsonError.h"
#include "jsonParser.h"
#include "jsonValue.h"

namespace json {

/** Reads an input file together with the files that it includes:
 * <pre>

 include: ["componentDB.hjson", "materials.hjson"]
 </pre>
 * The root of every file has to be an object. Paths are relative to the file
 * with the include list. Included files can include others, but not in a cycle.
 *
 * Files are merged in the order of the list, and the file's own members come
 * last. When a member exists already:
 * <ul>
 * <li> if both values are objects, they are merged member by member, with the
 *      same rules
 * <li> otherwise the later value replaces the earlier one completely. In
 *      particular, arrays are replaced and not joined.
 * <li> a quantity replaces the same quantity in another unit: angle_rad
 *      replaces angle_deg.
 * </ul>
 * Nothing can be removed. Duplicate keys within one file are still errors.
 *
 * The result has no "include" member, and its values know which file they come
 * from. */
std::optional<Value> loadFile(const std::string &filename,
                              const ParseOptions &options, Error *error,
                              std::vector<Error> *warnings = nullptr);

}  // namespace json

#endif
