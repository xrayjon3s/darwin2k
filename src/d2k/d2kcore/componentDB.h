//////////////////////////////////////////////////////////////////////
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
// CVS ID:
//   $Id: componentDB.h,v 1.2 2002/01/31 07:51:45 xrayjones Exp $
//
// Change history:
//   $Log: componentDB.h,v $
//   Revision 1.2  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.9  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCcomponentDB_h
#define INCcomponentDB_h

#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#ifdef D2K_INTERNAL
#include <containers.h>
#include <synObject.h>
#else
#include <darwin2k/containers.h>
#include <darwin2k/synObject.h>
#endif

/*MAKEDOC++ */

/** @name componentDB.h
 * @memo Class definitions for components and the componentDB
 */

//@{

namespace json {
class Reader;
}
class component;
class componentList;
class componentContext;
class componentDB;

/// components by class name and component name
typedef std::map<std::pair<std::string, std::string>, component *>
    componentTable;

/// abstract base class for discrete components.
class component : public synObject {
 protected:
  component(void);

 public:
  /// index in global list of components
  int index;

  /// the name of the specific component
  std::string name;

  /// dependencies on other components
  std::unique_ptr<std::vector<component *>> dependencies;

  MAKE_ABSTRACT_COVER_FUNCTIONS(component);
  DECLARE_PARENT_CLASS(synObject);

  /// copy constructor
  component(const component &other);

  /// assignment operator
  component &operator=(const component &other);

  /** Reads the properties of the component.  Adds an error to the reader for
   * each one that is missing or wrong. */
  virtual void readValues(const json::Reader &values) = 0;

  /// indicates whether the component has dependencies on other components
  int hasDependencies(void) const { return (dependencies != NULL); }
};

/// a list of components, used by the componentDB class
class componentList {
 public:
  std::string name;
  std::vector<component *> components;
};

/** a group of component lists that are associated with specific module
 * parameters.
 * A componentContext can have several lists of components, each of which
 * is associated with a specific parameter number for one or more modules.
 * When a configuration file is parsed, each module that uses components
 * can specify the name of a componentContext, which in turn determines
 * how the component-related parameter values in a module are mapped into
 * specific components.  For example, if a componentContext named
 * 'revoluteJoint' specifies that the componentList 'motors' is associated
 * with the 0th module parameter and the componentList 'gearHeads' is
 * associated with the 1st module parameter, then the module's 0th parameter
 * will select a motor from 'motors' and the 1st parameter will select
 * a gearhead from 'gearHeads'.  Multiple module classes can use the same
 * componentContext, as long as the component parameters have the same
 * numbers in all of the modules.  For instance, if three different joint
 * modules all use parameter 0 to select a motor, and the same set of motors
 * is desired for all three modules, then the modules can all use the same
 * componentContext.  Specific component classes are defined in
 * <a href="components.h.html">components.h</a>
 */
class componentContext {
  /// the list for each parameter; they belong to the componentDB
  std::vector<const componentList *> compLists;
  /// the dependencies of each component that are in this context
  std::unordered_map<const component *, std::unordered_set<const component *>>
      dependencies;
  componentTable components;

 public:
  /// index into the list of contexts in a componentDB
  int index;

  /// the name of the context
  std::string ctxName;

  componentContext(const std::string &name,
                   const std::vector<const componentList *> &lists);

  int copyComponentList(int paramIndex, std::vector<component *> *copy) const;

  int filterIncompatibilities(std::vector<component *> *depComponents,
                              const component *fixedComponent) const;
  const component *getComponent(const char *className, const char *name) const;

  int numLists(void) const { return isize(compLists); }
  const componentList *getList(int paramIndex) const {
    return compLists[paramIndex];
  }
  const component *getComponent(int paramIndex, int listIndex) const {
    const std::vector<component *> &p = getList(paramIndex)->components;
    if (listIndex >= isize(p)) listIndex = isize(p) - 1;
    return p[listIndex];
  }
};

/** a database of discrete components, lists of discrete components,
 * and grouped lists of components for use by Darwin2k modules */
class componentDB {
  std::vector<std::unique_ptr<component>> components;
  std::vector<std::unique_ptr<componentList>> lists;
  std::vector<std::unique_ptr<componentContext>> contexts;

  void readComponents(const json::Reader &reader, componentTable *table);
  void readContexts(const json::Reader &reader);

 public:
  /** Reads the object "componentDB" of a file.  Adds errors to the reader if
   * anything is wrong. */
  explicit componentDB(const json::Reader &reader);

  /// returns the i'th component
  const component *getComponent(int i) const { return components[i].get(); }

  /// returns the i'th component context
  const componentContext *getContext(int i) const { return contexts[i].get(); }

  /** returns the component context with the specified name, or NULL
   * if the specified context was not found */
  const componentContext *getContextByName(const std::string &name) const;

  /** returns the component list of the specified name */
  const componentList *getComponentListByName(const std::string &name) const;

  /// returns the number of component contexts
  int numContexts(void) const { return isize(contexts); }

  /// returns the number of components
  int numComponents(void) const { return isize(components); }
};

/** Reads the database in a file, which may also have other contents.  Prints
 * messages and returns NULL if there are errors. */
std::unique_ptr<componentDB> parseComponentFile(const char *fname);

//@}

#endif /* INCcomponentDB_h */
