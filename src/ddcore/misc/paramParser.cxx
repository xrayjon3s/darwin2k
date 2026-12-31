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

#define D2K_INTERNAL
#include <algorithm>
#include <ddglobals.h>
#include <jsonInclude.h>
#include <jsonReader.h>
#include <log.h>
#include <matrix.h>
#include <matrixAux.h>
#include <paramParser.h>

#include <array>
#include <set>

struct paramParser::data {
  json::Value file;
  std::vector<json::Reader> contexts;  // the first one is the whole file
  std::set<std::string> strings;       // for getString()
  size_t reportedErrors = 0;
  bool warnedUnused = false;

  const json::Reader &context(void) const { return contexts.back(); }
  void clear(void) {
    contexts.clear();
    strings.clear();
    reportedErrors = 0;
    warnedUnused = false;
    file = json::Object();
    contexts.push_back(json::Reader(file).withGlobals());
  }
};

paramParser::paramParser(void) : d(new data) { d->clear(); }

paramParser::~paramParser(void) {}

int paramParser::parseFile(const char *filename) {
  d->clear();

  json::Error error;
  std::vector<json::Error> warnings;
  auto file = json::loadFile(filename, json::ParseOptions(), &error, &warnings);
  for (const json::Error &w : warnings) {
    logWarning("paramParser::parseFile");
    logPrintf("  %s\n", w.toString().c_str());
  }
  if (!file) {
    logError("paramParser::parseFile");
    logPrintf("  %s\n", error.toString().c_str());
    return 0;
  }
  d->contexts.clear();
  d->file = std::move(*file);
  d->contexts.push_back(json::Reader(d->file).withGlobals());

  if (!parseDDGlobals(this)) {
    logError("paramParser::parseFile");
    logPrintf("  parseDDGlobals failed\n");
    return 0;
  }
  return 1;
}

json::Reader paramParser::root(void) const { return d->contexts.front(); }

int paramParser::ok(void) const { return d->contexts.front().ok(); }

int paramParser::reportErrors(void) {
  const std::vector<json::Error> &errors = d->contexts.front().errors();
  for (; d->reportedErrors < errors.size(); d->reportedErrors++) {
    logError("paramParser");
    logPrintf("  %s\n", errors[d->reportedErrors].toString().c_str());
  }
  return ok();
}

void paramParser::markUsed(void) { d->context().markUsed(); }

/// Whether a path like a.b[2].name_unit ends with a value of this name
static bool hasName(const std::string &path, const std::string &name) {
  const size_t dot = path.rfind('.');
  const size_t start = dot == std::string::npos ? 0 : dot + 1;
  if (path.compare(start, name.size(), name) != 0) return false;
  const size_t end = start + name.size();
  return end == path.size() || path[end] == '_';
}

void paramParser::warnUnused(const std::vector<std::string> &ignored) {
  if (d->warnedUnused) return;
  d->warnedUnused = true;
  for (const json::Error &e : d->contexts.front().unused()) {
    if (std::any_of(ignored.begin(), ignored.end(),
                    [&](const auto &name) { return hasName(e.path, name); })) {
      continue;
    }
    logWarning("paramParser");
    logPrintf("  %s\n", e.toString().c_str());
  }
}

int paramParser::missing(const char *function, const char *name,
                         int quiet) const {
  if (!quiet) {
    const std::string path = d->context().path();
    logPrintf("paramParser::%s(): there is no value %s%s%s\n", function, name,
              path.empty() ? "" : " in ", path.c_str());
  }
  return 0;
}

int paramParser::getInt(const char *name, int &val, int quiet) {
  const json::Reader r = d->context().optionalChild(name);
  if (!r.exists()) return missing("getInt", name, quiet);
  json::Value v;
  int found = r.read(&v);
  if (v.isBool()) {
    val = v.asBool();
  } else {
    found = r.read(&val);
  }
  reportErrors();
  return found;
}

int paramParser::getDouble(const char *name, double &val, int quiet) {
  const json::Reader r = d->context().optionalChild(name);
  if (!r.exists()) return missing("getDouble", name, quiet);
  const int found = r.read(&val);
  reportErrors();
  return found;
}

int paramParser::getString(const char *name, const char *&val, int quiet) {
  const json::Reader r = d->context().optionalChild(name);
  if (!r.exists()) return missing("getString", name, quiet);
  std::string s;
  const int found = r.read(&s);
  if (found) val = d->strings.insert(s).first->c_str();
  reportErrors();
  return found;
}

int paramParser::getString(const char *name, std::string &val, int quiet) {
  const char *s;
  if (!getString(name, s, quiet)) return 0;
  val = s;
  return 1;
}

int paramParser::getEnum(const char *name,
                         const std::vector<std::string> &names, int &val,
                         int quiet) {
  const json::Reader r = d->context().optionalChild(name);
  if (!r.exists()) return missing("getEnum", name, quiet);
  json::EnumNames<int> values;
  for (size_t i = 0; i < names.size(); i++) values.emplace_back(names[i], i);
  const int found = r.readEnum(values, &val);
  reportErrors();
  return found;
}

int paramParser::getTriple(const char *name, triple &val, int quiet) {
  const json::Reader r = d->context().optionalChild(name);
  if (!r.exists()) return missing("getTriple", name, quiet);
  std::array<double, 3> a;
  const int found = r.read(&a);
  if (found) val = triple(a[0], a[1], a[2]);
  reportErrors();
  return found;
}

int paramParser::getQuaternion(const char *name, quaternion &val, int quiet) {
  const json::Reader r = d->context().optionalChild(name);
  if (!r.exists()) return missing("getQuaternion", name, quiet);
  std::array<double, 4> a;
  const int found = r.read(&a);
  if (found) {
    const quaternion q(a[0], a[1], a[2], a[3]);
    if (abs(q) > 1e-6) {
      val = q;
      val /= abs(q);
    } else {
      val = 0;
    }
  }
  reportErrors();
  return found;
}

int paramParser::getInts(const char *name, std::vector<int> &val, int quiet) {
  const json::Reader r = d->context().optionalChild(name);
  if (!r.exists()) return missing("getInts", name, quiet);
  const int found = r.read(&val);
  reportErrors();
  return found;
}

int paramParser::getDoubles(const char *name, std::vector<double> &val,
                            int quiet) {
  const json::Reader r = d->context().optionalChild(name);
  if (!r.exists()) return missing("getDoubles", name, quiet);
  const int found = r.read(&val);
  reportErrors();
  return found;
}

int paramParser::getStrings(const char *name, std::vector<std::string> &val,
                            int quiet) {
  const json::Reader r = d->context().optionalChild(name);
  if (!r.exists()) return missing("getStrings", name, quiet);
  const int found = r.read(&val);
  reportErrors();
  return found;
}

int paramParser::getQuantity(const char *name, const char *unit, double &val,
                             int quiet) {
  const int found = d->context().getOptionalQuantity(name, unit, &val);
  // Something may be there, but be wrong.
  const size_t reported = d->reportedErrors;
  reportErrors();
  if (!found && reported == d->reportedErrors) {
    missing("getQuantity", (std::string(name) + "_" + unit).c_str(), quiet);
  }
  return found;
}

int paramParser::getQuantity(const char *name, const char *unit, triple &val,
                             int quiet) {
  std::vector<double> v;
  if (!getQuantity(name, unit, v, quiet)) return 0;
  if (v.size() != 3) {
    double scale;
    d->context().quantity(name, unit, &scale).addError("expected 3 elements");
    reportErrors();
    return 0;
  }
  val = triple(v[0], v[1], v[2]);
  return 1;
}

int paramParser::getQuantity(const char *name, const char *unit,
                             std::vector<double> &val, int quiet) {
  const int found = d->context().getOptionalQuantity(name, unit, &val);
  const size_t reported = d->reportedErrors;
  reportErrors();
  if (!found && reported == d->reportedErrors) {
    missing("getQuantity", (std::string(name) + "_" + unit).c_str(), quiet);
  }
  return found;
}

int paramParser::pushContext(const char *name, int quiet) {
  const json::Reader r = d->contexts.front().optionalChild(name);
  if (!r.exists()) return missing("pushContext", name, quiet);
  d->contexts.push_back(r.withGlobals());
  return 1;
}

int paramParser::pushElement(const char *array, int index, int quiet) {
  const json::Reader r = d->context().optionalChild(array);
  const std::vector<json::Reader> elements = r.elements();
  if (index < 0 || index >= int(elements.size())) {
    return missing(
        "pushElement",
        (std::string(array) + "[" + std::to_string(index) + "]").c_str(),
        quiet);
  }
  d->contexts.push_back(elements[index].withGlobals());
  return 1;
}

int paramParser::numElements(const char *array) {
  const int n = int(d->context().optionalChild(array).elements().size());
  reportErrors();
  return n;
}

int paramParser::numElements(const char *array, const char *count) {
  const int size = numElements(array);
  int used = size;
  if (getInt(count, used, 1) && used > size) {
    logWarning("paramParser::numElements");
    logPrintf("  %s is %d, but %s has only %d elements\n", count, used, array,
              size);
    used = size;
  }
  // The others have been left out on purpose.
  const std::vector<json::Reader> elements =
      d->context().optionalChild(array).elements();
  for (int i = used < 0 ? 0 : used; i < size; i++) elements[i].markUsed();
  return used;
}

int paramParser::popContext(void) {
  if (d->contexts.size() <= 1) {
    logPrintf("paramParser::popContext(): no more contexts.\n");
    return 0;
  }
  d->contexts.pop_back();
  return 1;
}
