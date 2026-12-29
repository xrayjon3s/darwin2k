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
//   $Id: componentDB.cxx,v 1.3 2003/07/08 05:58:27 xrayjones Exp $
//
// Change history:
//   $Log: componentDB.cxx,v $
//   Revision 1.3  2003/07/08 05:58:27  xrayjones
//   updated
//
//   Revision 1.2  2003/02/12 21:16:59  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.15  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <synDB.h>
#include <components.h>

DEFINE_CLASS_ID(component);

//////////////////////////////////////////////////////////////////////
//
// non-member functions
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//  component *createComponentByName(char *name, char *type)
//////////////////////////////////////////////////////////////////////

component *createComponentByName(const char *name, const char *type) {
  component *c = createComponentByName(name);
  strncpy(c->name, type, COMPONENT_NAME_LEN);
  return c;
}

static component *getComponentByName(const componentTable &nameToPtr,
                                     const char *className,
                                     const char *componentName) {
  const auto c = nameToPtr.find(std::make_pair(className, componentName));
  return c == nameToPtr.end() ? NULL : c->second;
}

static void addToTable(componentTable &table, component *c) {
  // keeps the first one if there are others with the same name
  table.emplace(std::make_pair(c->className(), c->name), c);
}

void deleteSymbolList(symbolTableEntry *ref, int printEntries) {
  symbolTableEntry *next;

  for (; ref; ref = next) {
    next = ref->next;
    if (printEntries) {
      logPrintf("  symbol: '%s '  ", ref->name);
      switch (ref->type) {
        case symbolTableEntry::SYM_INT:
          logPrintf("<int> %d\n", ref->ival);
          break;
        case symbolTableEntry::SYM_DOUBLE:
          logPrintf("<double> %g\n", ref->dval);
          break;
        case symbolTableEntry::SYM_STRING:
          logPrintf("<string> %s\n", ref->val);
          break;
        default:
          logPrintf("<bad type>\n");
          break;
      }
    }
    delete ref;
  }
}

//////////////////////////////////////////////////////////////////////
//
// componentList functions
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//  componentList::componentList(int index, symbolTableEntry *refs)
//////////////////////////////////////////////////////////////////////
componentList::componentList(symbolTableEntry *refs) {
  componentRefs = refs;
  components = NULL;
  name[0] = 0;
  refCnt = 0;
}

componentList::~componentList(void) {
  if (componentRefs) {
    if (components) {
      logWarning("componentList::~componentList");
      logPrintf("  unused components:\n");
    }
    deleteSymbolList(componentRefs, components ? 1 : 0);
    componentRefs = NULL;
  }

  if (components) {
    delete components;
    components = NULL;
  }
}

//////////////////////////////////////////////////////////////////////
// int componentList::resolveReferences(ptrHash *nameToPtr,
//                                      componentContext *ctx);
//////////////////////////////////////////////////////////////////////
int componentList::resolveReferences(const componentTable &nameToPtr,
                                     const componentContext *ctx) {
  int succeeded = 1;
  symbolTableEntry *next, *head;

  if (components) {
    // already called; multiple references to this.
    return 1;
  } else {
    components = new ptrList;
  }

  // first, reverse the linked list (since the parser generates a list
  // w/ reversed order)
  head = NULL;
  for (; componentRefs; componentRefs = next) {
    next = componentRefs->next;
    componentRefs->next = head;
    head = componentRefs;
  }
  componentRefs = head;

  for (; componentRefs; componentRefs = next) {
    component *c =
        getComponentByName(nameToPtr, componentRefs->name, componentRefs->val);
    if (c) {
      components->addPtr(c);
    } else {
      logError("componentContext::resolveReferences");
      logPrintf("  could not resolve component reference\n");
      logPrintf("  %s %s  (context %s, list %s)\n", componentRefs->name,
                componentRefs->val, ctx ? ctx->ctxName : "(n/a)", name);
      succeeded = 0;
    }

    next = componentRefs->next;
    delete componentRefs;
  }

  return succeeded;
}

//////////////////////////////////////////////////////////////////////
//
// componentContext functions
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
// componentContext::componentContext(void)
//////////////////////////////////////////////////////////////////////

componentContext::componentContext(void) {
  compLists = NULL;
  index = -1;
}

//////////////////////////////////////////////////////////////////////
// componentContext::~componentContext(void)
//////////////////////////////////////////////////////////////////////

componentContext::~componentContext(void) {
  int i;

  if (compLists) {
    for (i = 0; i < compLists->n; i++) {
      if (compLists->list[i]) ((componentList *)(compLists->list[i]))->unref();
    }
    delete compLists;
  }
}

//////////////////////////////////////////////////////////////////////
// void componentContext::getComponent(const char *className,
//                                     const char *name)
//////////////////////////////////////////////////////////////////////
const component *componentContext::getComponent(const char *className,
                                                const char *name) const {
  return getComponentByName(components, className, name);
}

//////////////////////////////////////////////////////////////////////
// int componentContext::setComponentLists(const ptrList *lists)
//////////////////////////////////////////////////////////////////////
int componentContext::setComponentLists(const ptrList *lists) {
  int i;
  int numParams = 0;

  // find index of highest parameter
  for (i = 0; i < lists->n; i++) {
    componentListWrapper *l = (componentListWrapper *)(lists->list[i]);
    if (l->paramIndex > numParams) numParams = l->paramIndex;
  }

  if (!compLists) {
    // create a ptrList for the componentLists
    compLists = new ptrList(numParams + 1);
    compLists->n = numParams + 1;
    bzero(compLists->list, (numParams + 1) * sizeof(void *));
  } else {
    logError("componentContext::setComponentLists");
    logPrintf("  componentContext %s's lists have already been set.\n",
              ctxName);
    logPrintf("<bug; alert the moron who wrote this code>\n");
    return 0;
  }

  for (i = 0; i < lists->n; i++) {
    componentListWrapper *w = (componentListWrapper *)(lists->list[i]);
    componentList *l = w->l;

    if (!l) {
      logError("componentContext::setComponentLists");
      logPrintf("  no component list for componentContext '%s', param %d\n",
                ctxName, w->paramIndex);
      return 0;
    }

    if (compLists->list[w->paramIndex]) {
      logError("componentContext::setComponentLists");
      logPrintf("  multiple component lists with same index [%d] found for",
                w->paramIndex);
      logPrintf(" componentContext '%s'.\n", ctxName);
      return 0;
    } else {
      compLists->list[w->paramIndex] = l;
      l->ref();
    }
    delete w;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//  int componentContext::copyComponentList(int paramIndex, ptrList *copy)
//////////////////////////////////////////////////////////////////////
int componentContext::copyComponentList(int paramIndex, ptrList *copy) const {
  componentList *list = (componentList *)(compLists->list[paramIndex]);
  if (!list) return 0;

  *copy = *(list->components);

  return 1;
}

//////////////////////////////////////////////////////////////////////
// int componentContext::buildDependencyTable(ptrHash *nameToPtr)
//////////////////////////////////////////////////////////////////////
int componentContext::buildDependencyTable(const componentTable &nameToPtr) {
  int succeeded = 1;
  int i, j, k;
  componentList *l;
  component *c;

  for (i = 0; i < compLists->n; i++) {
    componentList *l = (componentList *)(compLists->list[i]);
    if (!l) continue;
    if (!l->resolveReferences(nameToPtr, this)) {
      succeeded = 0;
    }

    if (!l->components) {
      logWarning("componentContext::buildDependencyTable");
      logPrintf("  componentList %s, param %d has no components.\n", ctxName,
                i);
    }
  }

  // build a hash table of components in the context.  this will be used
  // later in computing the dependency table for the context
  for (i = 0; i < compLists->n; i++) {
    l = (componentList *)(compLists->list[i]);
    if (!l) continue;
    for (j = 0; j < l->components->n; j++) {
      c = (component *)(l->components->list[j]);
      addToTable(components, c);
    }
  }

  for (i = 0; i < compLists->n; i++) {
    l = (componentList *)(compLists->list[i]);
    if (!l) continue;
    for (j = 0; j < l->components->n; j++) {
      c = (component *)(l->components->list[j]);

      // if c does not have any dependencies, continue to next component
      if (!c->hasDependencies()) continue;

      // look at each of c's dependencies.  if the dependent module is
      // in this context, add it to a hash for c.
      // NOTE: if there are no dependent components that are in the context,
      // no hash will be created for c.

      for (k = 0; k < c->dependencies->n; k++) {
        component *dep = (component *)(c->dependencies->list[k]);
        // is dep in the context? if so, add it to c's hash table
        if (getComponentByName(components, dep->className(), dep->name) ==
            dep) {
          dependencies[c].insert(dep);
        }
      }
    }
  }

  return succeeded;
}

//////////////////////////////////////////////////////////////////////
//  int componentContext::filterIncompatibilities(ptrList *depComponents,
//						  component *fixedComponent)
//
//    removes components from depComponents which have dependencies but
//    are not compatible with fixedComponent.
//    NOTE: fixedComponent MUST be a pointer to a component in the context,
//    not a pointer to a copy
//////////////////////////////////////////////////////////////////////
int componentContext::filterIncompatibilities(ptrList *depComponents,
                                              const component *fixed) const {
  int i, j;
  int lastGood = 0;
  int isGood;

  // check all components in depComponents and remove the ones that aren't
  // compatible with fixed
  for (i = 0; i < depComponents->n; i++) {
    component *c = (component *)(depComponents->list[i]);
    isGood = 0;

    if (c->hasDependencies()) {
      const auto compatible = dependencies.find(c);
      if (compatible == dependencies.end() ||
          !compatible->second.count(fixed)) {
        // c is not compatible with fixed, so remove it from the list:
        // either none of the components that c depends on are in this context,
        // or fixed is not one of them.

        depComponents->list[i] = NULL;
      } else
        isGood = 1;
    } else
      isGood = 1;

    if (isGood) {
      // component can remain in list
      if (lastGood < i) {
        depComponents->list[lastGood] = depComponents->list[i];
        depComponents->list[i] = NULL;
      }
      lastGood++;
    }
  }

  return (depComponents->n = lastGood);
}

//////////////////////////////////////////////////////////////////////
//
//  componentDB functions
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//  componentDB::componentDB(void)
//////////////////////////////////////////////////////////////////////
componentDB::componentDB(void) {
  components = new ptrList(10);
  contexts = new ptrList(10);
  floatingCompLists = new ptrList(10);
}

//////////////////////////////////////////////////////////////////////
//  componentDB::~componentDB(void)
//////////////////////////////////////////////////////////////////////
componentDB::~componentDB(void) {
  int i;

  for (i = 0; i < components->n; i++) {
    delete getComponent(i);
  }
  delete components;

  for (i = 0; i < contexts->n; i++) {
    delete getContext(i);
  }
  delete contexts;

  for (i = 0; i < floatingCompLists->n; i++) {
    ((componentList *)(floatingCompLists->list[i]))->unref();
  }
  delete floatingCompLists;
}

componentList *componentDB::getComponentListByName(const char *name) const {
  int i;

  for (i = 0; i < floatingCompLists->n; i++) {
    componentList *l = (componentList *)(floatingCompLists->list[i]);
    if (!strncmp(l->name, name, COMPONENT_NAME_LEN)) {
      return l;
    }
  }

  return NULL;
}

//////////////////////////////////////////////////////////////////////
//  int componentDB::buildTables(void)
//////////////////////////////////////////////////////////////////////
int componentDB::buildTables(void) {
  int succeeded = 1;
  int i;
  componentTable nameToPtr;

  // first, create hash table mapping component names to ptrs
  for (i = 0; i < components->n; i++) {
    component *c = (component *)(components->list[i]);
    addToTable(nameToPtr, c);
  }

  // next, convert dependency references to dependencies
  for (i = 0; i < components->n; i++) {
    component *c = (component *)(components->list[i]);

    symbolTableEntry *next;
    for (; c->dependencyRefs; c->dependencyRefs = next) {
      next = c->dependencyRefs->next;
      component *dep = getComponentByName(nameToPtr, c->dependencyRefs->name,
                                          c->dependencyRefs->val);
      if (!dep) {
        logPrintf("Error in componentDB::buildTables(): \n");
        logPrintf("  component %s %s has a dependency on non-existent\n",
                  c->className(), c->name);
        logPrintf("  component %s %s\n", c->dependencyRefs->name,
                  c->dependencyRefs->val);
        logPrintf("  (check component DB file for typos.)\n");
        succeeded = 0;
      }
      if (!c->dependencies) {
        c->dependencies = new ptrList(2);
      }
      c->dependencies->addPtr(dep);
      delete c->dependencyRefs;
    }
  }

  // now update componentContexts' dependencies

  for (i = 0; i < contexts->n; i++) {
    componentContext *c = (componentContext *)(contexts->list[i]);

    if (!(c->buildDependencyTable(nameToPtr))) {
      succeeded = 0;
    }
  }

  return succeeded;
}

const componentContext *componentDB::getContextByName(const char *name) const {
  int i;

  for (i = 0; i < contexts->n; i++) {
    const componentContext *c = getContext(i);
    if (!strcmp(c->ctxName, name)) {
      return c;
    }
  }

  return NULL;
}

//////////////////////////////////////////////////////////////////////
//
//  component functions
//
//////////////////////////////////////////////////////////////////////

component::component(void) {
  dependencies = NULL;
  dependencyRefs = NULL;
  name[0] = 0;
  index = 0;
}

component::component(const component &other) {
  if (other.dependencies) {
    dependencies = new ptrList(*other.dependencies);
  } else
    dependencies = NULL;
  dependencyRefs = NULL;
  strcpy(name, other.name);
}

component &component::operator=(const component &other) {
  if (other.dependencies) {
    if (dependencies) delete dependencies;
    dependencies = new ptrList(*other.dependencies);
  } else
    dependencies = NULL;
  dependencyRefs = NULL;
  strcpy(name, other.name);
  return *this;
}

component::~component(void) {
  if (dependencies) {
    delete dependencies;
  }

  if (dependencyRefs) {
    checkAndFreeSymbols(dependencyRefs);
  }
}

//////////////////////////////////////////////////////////////////////
//  int component::readValue(double &val, const char *varName,
//	                      symbolTableEntry *&list, int quiet) {
//////////////////////////////////////////////////////////////////////

int component::readValue(double &val, const char *varName,
                         symbolTableEntry *&list, int quiet) {
  symbolTableEntry **prevPtr, *entry;

  if (!list) {
    if (!quiet) {
      logWarning("component::readValue(double &, ...)");
      logPrintf("unable to read double '%s' for component %s %s\n", varName,
                className(), name);
    }
    return 0;
  }

  prevPtr = &list;

  for (entry = list; entry; entry = entry->next) {
    if (!strcmp(varName, entry->name)) {
      if (entry->type == symbolTableEntry::SYM_DOUBLE ||
          entry->type == symbolTableEntry::SYM_INT) {
        // found the correct entry, so update val and delete the entry
        if (entry->type == symbolTableEntry::SYM_DOUBLE) {
          val = entry->dval;
        } else {
          val = entry->ival;
        }
        *prevPtr = entry->next;
        delete entry;
        return 1;
      } else {
        logError("component::readValue(double &, ...)");
        logPrintf("  field '%s' for component %s %s should be numeric.\n",
                  varName, className(), name);
        return 0;
      }
    } else {
      prevPtr = &entry->next;
    }
  }
  if (!quiet) {
    logWarning("component::readValue(double &, ...)");
    logPrintf("  unable to read double '%s' for component %s %s\n", varName,
              className(), name);
  }
  return 0;
}

//////////////////////////////////////////////////////////////////////
//  void component::readValue(int &val, const char *varName,
//                            symbolTableEntry *&list, int quiet)
//////////////////////////////////////////////////////////////////////

int component::readValue(int &val, const char *varName, symbolTableEntry *&list,
                         int quiet) {
  symbolTableEntry **prevPtr, *entry;

  if (!list) {
    if (!quiet) {
      logError("component::readValue(int &, ...)");
      logPrintf("  unable to read integer '%s' for component %s %s\n", varName,
                className(), name);
    }
    return 0;
  }

  prevPtr = &list;

  for (entry = list; entry; entry = entry->next) {
    if (!strcmp(varName, entry->name)) {
      if (entry->type == symbolTableEntry::SYM_INT) {
        // found the correct entry, so update val and delete the entry
        val = (int)(entry->dval);
        *prevPtr = entry->next;
        delete entry;

        return 1;
      } else {
        logError("component::readValue(int &, ...)");
        logPrintf("  field '%s' for component %s %s should be an integer.\n",
                  varName, className(), name);
        return 0;
      }
    } else {
      prevPtr = &entry->next;
    }
  }
  if (!quiet) {
    logError("component::readValue(int &, ...)");
    logPrintf("  unable to read integer '%s' for component %s %s\n", varName,
              className(), name);
  }
  return 0;
}

//////////////////////////////////////////////////////////////////////
//  void component::readValue(char val[COMPONENT_STR_LEN],
//                            const char *varName,
//                            symbolTableEntry *&list, int quiet)
//////////////////////////////////////////////////////////////////////

int component::readValue(char val[COMPONENT_STR_LEN], const char *varName,
                         symbolTableEntry *&list, int quiet) {
  symbolTableEntry **prevPtr, *entry;

  if (!list) {
    if (!quiet) {
      logError("component::readValue(char [], ...)");
      logPrintf("  unable to read string '%s' for component %s %s\n", varName,
                className(), name);
    }
    return 0;
  }

  prevPtr = &list;

  for (entry = list; entry; entry = entry->next) {
    if (!strcmp(varName, entry->name)) {
      if (entry->type == symbolTableEntry::SYM_INT ||
          entry->type == symbolTableEntry::SYM_DOUBLE) {
        logError("component::readValue(char [], ...)");
        logPrintf("  field '%s' for component %s %s should be a string.\n",
                  varName, className(), name);
        return 0;
      } else {
        // found the correct entry, so update val and delete the entry
        strncpy(val, entry->val, COMPONENT_STR_LEN);
        *prevPtr = entry->next;
        delete entry;
        return 1;
      }
    } else {
      prevPtr = &entry->next;
    }
  }
  if (!quiet) {
    logError("component::readValue(char [], ...)");
    logPrintf("  unable to read string '%s' for component %s %s\n", varName,
              className(), name);
  }
  return 0;
}

//////////////////////////////////////////////////////////////////////
//  component::checkAndFreeSymbols(symbolTableEntry *entry)
//////////////////////////////////////////////////////////////////////

void component::checkAndFreeSymbols(symbolTableEntry *entry) {
  if (entry) {
    logWarning("component::checkAndFreeSymbols");
    logPrintf("  unused symbol(s) for component %s %s:\n", className(), name);
    deleteSymbolList(entry, 1);
  }
}
