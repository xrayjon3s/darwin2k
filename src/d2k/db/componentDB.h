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
//////////////////////////////////////////////////////////////////////

#ifndef INCcomponentDB_h
#define INCcomponentDB_h

#ifdef D2K_INTERNAL
# include <ptrList.h>
#else
# include <darwin2k/ptrList.h>
#endif

class ptrHash;
class symbolTableEntry;
class component;
class componentList;
class componentContext;
class componentDB;

class contextHashEntry {
public:
  component *c;
  ptrHash *hash;
};

class symbolTableEntry {
public:
  enum { SYM_INT, SYM_DOUBLE, SYM_STRING } type;
  char name[32];
  union {
    char val[32];
    double dval;
    int ival;
  };
  symbolTableEntry *next;
};

class component : public synObject {
protected:
  component(void);
public:
  int index;                // index into global list of components
  char name[32];
  ptrList *dependencies;
  symbolTableEntry *dependencyRefs;

  MAKE_ABSTRACT_COVER_FUNCTIONS(component);
  DECLARE_PARENT_CLASS(synObject);

  component(const component &other);
  component &operator=(const component &other);
  ~component(void);

  virtual int readValues(symbolTableEntry *valueList) = 0;
  
  int hasDependencies(void) const {
    return (dependencies != (ptrList *)0L);
  }
  
  int readValue(double &val, const char *name, symbolTableEntry *&list,
		int quiet = 0);
  int readValue(int &val, const char *name, symbolTableEntry *&list,
		int quiet = 0);
  int readValue(char val[32], const char *name, symbolTableEntry *&list,
		int quiet = 0);
  void checkAndFreeSymbols(symbolTableEntry *entry);
};

class componentList {
  friend componentContext;
  friend componentDB;

  int refCnt;
  ptrList *components;
  symbolTableEntry *componentRefs;
  int resolveReferences(const ptrHash *nameToPtr, const componentContext *ctx);
  ~componentList(void);

public:
  char name[32];

  componentList(symbolTableEntry *refs);
  void unref(void) { if (--refCnt <= 0) delete this; }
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

class componentContext {
  friend componentDB;
  friend componentList;

  ptrList *compLists;
  ptrHash *dependencies;
  ptrHash *components;

public:
  int index;
  char ctxName[32];

  componentContext(void);
  ~componentContext(void);

  int copyComponentList(int paramIndex, ptrList *copy) const;

  int setComponentLists(const ptrList *lists);
  int buildDependencyTable(const ptrHash *nameToPtr);
  int isCompatible(const component *depComponent, 
		   const component *otherComponent) const;
  int filterIncompatibilities(ptrList *depComponents, 
			      const component *fixedComponent) const;
  const component *getComponent(const char *className, const char *name) const;

  int numLists(void) const { return compLists->n; }
  const componentList *getList(int paramIndex) const { 
    return (componentList *)(compLists->list[paramIndex]);
  }
  const component *getComponent(int paramIndex, int listIndex) const {
    ptrList *p = getList(paramIndex)->components;
    if (listIndex >= p->n) listIndex = p->n-1;
    return (component *)(p->list[listIndex]);
  }
};

class componentDB {
  friend componentContext;
  friend componentList;

  ptrList *components;
  ptrList *contexts;
  ptrList *floatingCompLists;
public:

  componentDB(void);
  ~componentDB(void);

  int buildTables(void);

  void addContext(componentContext *ctx) {
    ctx->index = contexts->n;
    contexts->addPtr(ctx);
  }

  void addComponent(component *c) {
    components->addPtr(c);
  }

  void addComponentList(componentList *l) {
    floatingCompLists->addPtr(l);
    l->ref();
  }

  const component *getComponent(int i) const { 
    return (component *)(components->list[i]); 
  }

  const componentContext *getContext(int i) const { 
    return (componentContext *)(contexts->list[i]); 
  }
  
  const componentContext *getContextByName(const char *name) const;

  componentList *getComponentListByName(const char *name) const;
  int numContexts(void) const { return contexts->n; }
  int numComponents(void) const { return components->n; }
};

component *createComponentByName(const char *name, const char *type);
componentDB *parseComponentFile(const char *fname, int verbose = 0);

#endif /* INCcomponentDB_h */
