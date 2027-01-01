//######################################################################
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330,
// Boston, MA  02111-1307, USA.
//
//######################################################################

#ifndef paramParserh
#define paramParserh

/*MAKEDOC++ */

#include <memory>
#include <string>
#include <vector>

class triple;
class quaternion;

namespace json {
class Reader;
}

/** Reads parameter files in Hjson (see docs/hjson-input.md).
 *
 * The file consists of global values and sections.  pushContext() and
 * pushElement() select a section; the get*() functions then look for a value
 * there, and among the global ones if it is missing.
 *
 * The get*() functions return 1 if there is such a value.  If not, they leave
 * the variable alone, print a message unless quiet is non-zero, and return 0.
 * A value of the wrong type is an error; it is printed even if quiet is set,
 * and ok() returns 0 from then on.
 */
class paramParser {
 public:
  paramParser(void);
  ~paramParser(void);

  /// Reads a file.  Returns 0, and has no values, if there are errors in it.
  int parseFile(const char *filename);

  /// Accepts integers, and true and false as 1 and 0.
  int getInt(const char *name, int &val, int quiet = 0);

  /// Gets a number without a unit.
  int getDouble(const char *name, double &val, int quiet = 0);

  /** Gets a string.  The pointer stays valid until the next call to
   * parseFile(). */
  int getString(const char *name, const char *&val, int quiet = 0);

  /// Gets a copy of a string
  int getString(const char *name, std::string &val, int quiet = 0);

  /** Gets the position in 'names' of a string that has to be one of them. */
  int getEnum(const char *name, const std::vector<std::string> &names, int &val,
              int quiet = 0);

  /// Gets an array [x, y, z] without a unit.
  int getTriple(const char *name, triple &val, int quiet = 0);

  /// Gets an array [r, i, j, k], and normalizes the quaternion.
  int getQuaternion(const char *name, quaternion &val, int quiet = 0);

  /// Gets an array of integers
  int getInts(const char *name, std::vector<int> &val, int quiet = 0);

  /// Gets an array of numbers without a unit
  int getDoubles(const char *name, std::vector<double> &val, int quiet = 0);

  /// Gets an array of strings
  int getStrings(const char *name, std::vector<std::string> &val,
                 int quiet = 0);

  /** @name Quantities
   * The name in the file ends with a unit: getQuantity("dt", "s", dt) reads
   * dt_s.  Another unit of the same quantity is converted, so if the program
   * asks for "rad", the file can have angle_rad or angle_deg.
   */
  //@{
  int getQuantity(const char *name, const char *unit, double &val,
                  int quiet = 0);
  int getQuantity(const char *name, const char *unit, triple &val,
                  int quiet = 0);
  int getQuantity(const char *name, const char *unit, std::vector<double> &val,
                  int quiet = 0);
  //@}

  /** Selects one of the file's sections.  Returns 0, and keeps the current one,
   * if it does not exist. */
  int pushContext(const char *name, int quiet = 0);

  /** Selects element 'index' of an array of sections, such as "components",
   * which is in the current section or global.  Returns 0, and keeps the
   * current section, if there is no such element. */
  int pushElement(const char *array, int index, int quiet = 0);

  /// Returns the number of elements of an array, or 0 if it does not exist
  int numElements(const char *array);

  /** Like numElements(), but if there is an integer with the name 'count', only
   * the first 'count' elements are used. */
  int numElements(const char *array, const char *count);

  /** Goes back to the section that was selected before the last successful call
   * of pushContext() or pushElement(). */
  int popContext(void);

  /** Returns the whole file, or an empty object if none has been read.  Call
   * reportErrors() after using it. */
  json::Reader root(void) const;

  /// Prints errors that have not been printed yet.  Returns ok().
  int reportErrors(void);

  /// Returns 0 if there were errors in the file or its values.
  int ok(void) const;

  /// Keeps warnUnused() from listing the values of the current section
  void markUsed(void);

  /** Prints a warning for each value that no one has asked for so far, which
   * most likely has a wrong name, except for values with a name in 'ignored'
   * (without the unit).  Only the first call after parseFile() does
   * something. */
  void warnUnused(const std::vector<std::string> &ignored = {});

 private:
  struct data;
  std::unique_ptr<data> d;

  paramParser(const paramParser &) = delete;
  paramParser &operator=(const paramParser &) = delete;

  int missing(const char *function, const char *name, int quiet) const;
};

/**@name Wrappers for paramParser::get*()
 * When a variable has the same name in the source file as in the parameter
 * file, these macros can simplify reading its value.  The GET_*() macros print
 * a message if it is missing, while QGET_*() are quiet.  For example:
 * <pre>

 int setMyVariables(paramParser *p) {
   int count;
   double length;                 // length_m in the file
   double scale = 1;
   int retval = 1;

   retval &= p->GET_INT(count);
   retval &= p->GET_QUANTITY(length, "m");
   p->QGET_DOUBLE(scale);         // optional
   return retval;
 }
 </pre>
 * */
//@{
#define GET_INT(var) getInt(#var, var)
#define GET_DOUBLE(var) getDouble(#var, var)
#define GET_QUANTITY(var, unit) getQuantity(#var, unit, var)
#define GET_STRING(var) getString(#var, var)
#define GET_TRIPLE(var) getTriple(#var, var)
#define GET_QUATERNION(var) getQuaternion(#var, var)

#define QGET_INT(var) getInt(#var, var, 1)
#define QGET_DOUBLE(var) getDouble(#var, var, 1)
#define QGET_QUANTITY(var, unit) getQuantity(#var, unit, var, 1)
#define QGET_STRING(var) getString(#var, var, 1)
#define QGET_TRIPLE(var) getTriple(#var, var, 1)
#define QGET_QUATERNION(var) getQuaternion(#var, var, 1)
//@}

#endif /* paramParserh */
