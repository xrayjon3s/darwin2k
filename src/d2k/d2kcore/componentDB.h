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
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#ifdef D2K_INTERNAL
#include <ptrList.h>
#else
#include <darwin2k/ptrList.h>
#endif

/*MAKEDOC++ */

/** @name componentDB.h
 * @memo Class definitions for components and the componentDB
 */

//@{

class symbolTableEntry;
class component;
class componentList;
class componentContext;
class componentDB;

/// components by class name and component name
typedef std::map<std::pair<std::string, std::string>, component *>
    componentTable;

#define COMPONENT_NAME_LEN 32
#define COMPONENT_STR_LEN 128

/// symbol table entries for component member values in the componetDB file
class symbolTableEntry {
 public:
  /// the type of the value
  enum { SYM_INT, SYM_DOUBLE, SYM_STRING } type;
  /// the name of the value
  char name[COMPONENT_NAME_LEN];

  /// the value itself
  union {
    /// string values
    char val[COMPONENT_STR_LEN];

    /// floating-point values
    double dval;

    /// integer values
    int ival;
  };

  /// a pointer to the next value in a linked list
  symbolTableEntry *next;
};

/// abstract base class for discrete components.
class component : public synObject {
 protected:
  component(void);

 public:
  /// index in global list of components
  int index;

  /// the name of the specific component
  char name[COMPONENT_NAME_LEN];

  /// dependencies on other components
  ptrList *dependencies;

  /// references to the names of components on which this component depends
  symbolTableEntry *dependencyRefs;

  MAKE_ABSTRACT_COVER_FUNCTIONS(component);
  DECLARE_PARENT_CLASS(synObject);

  /// copy constructor
  component(const component &other);

  /// assignment operator
  component &operator=(const component &other);

  /// destructor
  ~component(void);

  /// reads values from a symbol table
  virtual int readValues(symbolTableEntry *valueList) = 0;

  /// indicates whether the component has dependencies on other components
  int hasDependencies(void) const { return (dependencies != (ptrList *)0L); }

  /// reads a floating point value from a list of symbols
  int readValue(double &val, const char *name, symbolTableEntry *&list,
                int quiet = 0);

  /// reads an integer value from a list of symbols
  int readValue(int &val, const char *name, symbolTableEntry *&list,
                int quiet = 0);

  /// reads a string value from a list of symbols
  int readValue(char val[COMPONENT_STR_LEN], const char *name,
                symbolTableEntry *&list, int quiet = 0);

  /// checks for unused symbols in a list of symbols and frees them
  void checkAndFreeSymbols(symbolTableEntry *entry);
};

/// a list of components, used by the componentDB class
class componentList {
  friend class componentContext;
  friend class componentDB;

  int refCnt;
  ptrList *components;
  symbolTableEntry *componentRefs;
  int resolveReferences(const componentTable &nameToPtr,
                        const componentContext *ctx);
  ~componentList(void);

 public:
  char name[COMPONENT_NAME_LEN];

  componentList(symbolTableEntry *refs);
  void unref(void) {
    if (--refCnt <= 0) delete this;
  }
  void ref(void) { refCnt++; }
};

class componentListWrapper {
 public:
  int paramIndex;
  componentList *l;

  componentListWrapper(int ParamIndex, componentList *L) {
    paramIndex = ParamIndex;
    l = L;
  }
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
  friend class componentDB;
  friend class componentList;

  ptrList *compLists;
  /// the dependencies of each component that are in this context
  std::unordered_map<const component *, std::unordered_set<const component *>>
      dependencies;
  componentTable components;

 public:
  /// index into the list of contexts in a componentDB
  int index;

  /// the name of the context
  char ctxName[COMPONENT_NAME_LEN];

  componentContext(void);
  ~componentContext(void);

  int copyComponentList(int paramIndex, ptrList *copy) const;

  int setComponentLists(const ptrList *lists);
  int buildDependencyTable(const componentTable &nameToPtr);
  int filterIncompatibilities(ptrList *depComponents,
                              const component *fixedComponent) const;
  const component *getComponent(const char *className, const char *name) const;

  int numLists(void) const { return compLists->n; }
  const componentList *getList(int paramIndex) const {
    return (componentList *)(compLists->list[paramIndex]);
  }
  const component *getComponent(int paramIndex, int listIndex) const {
    ptrList *p = getList(paramIndex)->components;
    if (listIndex >= p->n) listIndex = p->n - 1;
    return (component *)(p->list[listIndex]);
  }
};

/** a database of discrete components, lists of discrete components,
 * and grouped lists of components for use by Darwin2k modules */
class componentDB {
  friend class componentContext;
  friend class componentList;

  ptrList *components;
  ptrList *contexts;
  ptrList *floatingCompLists;

 public:
  /// constructor
  componentDB(void);

  /// destructor
  ~componentDB(void);

  int buildTables(void);

  void addContext(componentContext *ctx) {
    ctx->index = contexts->n;
    contexts->addPtr(ctx);
  }

  void addComponent(component *c) { components->addPtr(c); }

  void addComponentList(componentList *l) {
    floatingCompLists->addPtr(l);
    l->ref();
  }

  /// returns the i'th component
  const component *getComponent(int i) const {
    return (component *)(components->list[i]);
  }

  /// returns the i'th component context
  const componentContext *getContext(int i) const {
    return (componentContext *)(contexts->list[i]);
  }

  /** returns the component context with the specified name, or NULL
   * if the specified context was not found */
  const componentContext *getContextByName(const char *name) const;

  /** returns the component list of the specified name */
  componentList *getComponentListByName(const char *name) const;

  /// returns the number of component contexts
  int numContexts(void) const { return contexts->n; }

  /// returns the number of components
  int numComponents(void) const { return components->n; }
};

/** allocates a component of the indicated class (supplied in 'name')
 * and having a specific type of 'type' */
component *createComponentByName(const char *name, const char *type);

/// parses a componentDB file and returns a new componentDB
componentDB *parseComponentFile(const char *fname, int verbose = 0);

//@}

#endif /* INCcomponentDB_h */
