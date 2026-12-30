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
#include <components.h>
#include <globals.h>
#include <jsonInclude.h>
#include <jsonReader.h>
#include <synDB.h>

DEFINE_CLASS_ID(component);

//////////////////////////////////////////////////////////////////////
//
// non-member functions
//
//////////////////////////////////////////////////////////////////////

static component *getComponentByName(const componentTable &nameToPtr,
                                     const std::string &className,
                                     const std::string &componentName) {
  const auto c = nameToPtr.find(std::make_pair(className, componentName));
  return c == nameToPtr.end() ? NULL : c->second;
}

/// Reads names that are grouped by class, such as {gearBox: ["a", "b"]}.
static std::vector<component *> readReferences(const json::Reader &reader,
                                               const componentTable &table) {
  std::vector<component *> result;
  for (const auto &group : reader.members()) {
    for (const json::Reader &r : group.second.elements()) {
      std::string name;
      if (!r.read(&name)) continue;
      if (component *c = getComponentByName(table, group.first, name)) {
        result.push_back(c);
      } else {
        r.addError("there is no " + group.first + " \"" + name + "\"");
      }
    }
  }
  return result;
}

//////////////////////////////////////////////////////////////////////
//
// componentContext functions
//
//////////////////////////////////////////////////////////////////////

componentContext::componentContext(
    const std::string &name, const std::vector<const componentList *> &lists)
    : compLists(lists), index(-1), ctxName(name) {
  // this will be used in computing the dependencies
  std::unordered_set<const component *> inContext;
  for (const componentList *l : compLists) {
    inContext.insert(l->components.begin(), l->components.end());
  }

  for (const component *c : inContext) {
    if (!c->hasDependencies()) continue;
    // Remember the dependencies that are in this context.
    // NOTE: if there are none, there is no entry for c.
    for (const component *dep : *c->dependencies) {
      if (inContext.count(dep)) dependencies[c].insert(dep);
    }
  }
}

//////////////////////////////////////////////////////////////////////
//  int componentContext::copyComponentList(int paramIndex,
//  std::vector<component *> *copy)
//////////////////////////////////////////////////////////////////////
int componentContext::copyComponentList(int paramIndex,
                                        std::vector<component *> *copy) const {
  if (paramIndex < 0 || paramIndex >= numLists()) return 0;
  *copy = getList(paramIndex)->components;
  return 1;
}

//////////////////////////////////////////////////////////////////////
//  int componentContext::filterIncompatibilities(std::vector<component *>
//  *depComponents,
//						  component *fixedComponent)
//
//    removes components from depComponents which have dependencies but
//    are not compatible with fixedComponent.
//    NOTE: fixedComponent MUST be a pointer to a component in the context,
//    not a pointer to a copy
//////////////////////////////////////////////////////////////////////
int componentContext::filterIncompatibilities(
    std::vector<component *> *depComponents, const component *fixed) const {
  int i, j;
  int lastGood = 0;
  int isGood;

  // check all components in depComponents and remove the ones that aren't
  // compatible with fixed
  for (i = 0; i < isize(*depComponents); i++) {
    component *c = (*depComponents)[i];
    isGood = 0;

    if (c->hasDependencies()) {
      const auto compatible = dependencies.find(c);
      if (compatible == dependencies.end() ||
          !compatible->second.count(fixed)) {
        // c is not compatible with fixed, so remove it from the list:
        // either none of the components that c depends on are in this context,
        // or fixed is not one of them.

        (*depComponents)[i] = NULL;
      } else
        isGood = 1;
    } else
      isGood = 1;

    if (isGood) {
      // component can remain in list
      if (lastGood < i) {
        (*depComponents)[lastGood] = (*depComponents)[i];
        (*depComponents)[i] = NULL;
      }
      lastGood++;
    }
  }

  depComponents->resize(lastGood);
  return lastGood;
}

//////////////////////////////////////////////////////////////////////
//
//  componentDB functions
//
//////////////////////////////////////////////////////////////////////

componentDB::componentDB(const json::Reader &reader) {
  componentTable table;
  readComponents(reader.child("components"), &table);

  for (const auto &member : reader.child("lists").members()) {
    auto list = std::make_unique<componentList>();
    list->name = member.first;
    list->components = readReferences(member.second, table);
    if (list->components.empty()) {
      member.second.addError("the list has no components");
    }
    lists.push_back(std::move(list));
  }

  readContexts(reader.child("contexts"));
}

void componentDB::readComponents(const json::Reader &reader,
                                 componentTable *table) {
  std::vector<std::pair<component *, json::Reader>> dependent;

  for (const auto &group : reader.members()) {
    const std::string &className = group.first;
    if (theSynDB.objClassID("component", className.c_str()) < 0) {
      group.second.addError("there is no component class \"" + className +
                            "\"");
      group.second.markUsed();
      continue;
    }
    for (const auto &member : group.second.members()) {
      component *c = createComponentByName(className.c_str());
      components.emplace_back(c);
      c->name = member.first;
      c->index = isize(components) - 1;
      c->readValues(member.second);
      (*table)[std::make_pair(className, c->name)] = c;

      const json::Reader dependencies =
          member.second.optionalChild("dependencies");
      if (dependencies.exists()) dependent.emplace_back(c, dependencies);
    }
  }

  // They can refer to components that come later.
  for (const auto &d : dependent) {
    const std::vector<component *> found = readReferences(d.second, *table);
    if (!found.empty()) {
      d.first->dependencies = std::make_unique<std::vector<component *>>(found);
    }
  }
}

void componentDB::readContexts(const json::Reader &reader) {
  for (const auto &member : reader.members()) {
    std::vector<const componentList *> ctxLists;
    for (const json::Reader &r : member.second.elements()) {
      std::string name;
      if (!r.read(&name)) continue;
      if (const componentList *list = getComponentListByName(name)) {
        ctxLists.push_back(list);
      } else {
        r.addError("there is no component list \"" + name + "\"");
      }
    }
    contexts.push_back(
        std::make_unique<componentContext>(member.first, ctxLists));
    contexts.back()->index = isize(contexts) - 1;
  }
}

const componentList *componentDB::getComponentListByName(
    const std::string &name) const {
  for (const auto &list : lists) {
    if (list->name == name) return list.get();
  }
  return NULL;
}

const componentContext *componentDB::getContextByName(
    const std::string &name) const {
  for (const auto &context : contexts) {
    if (context->ctxName == name) return context.get();
  }
  return NULL;
}

std::unique_ptr<componentDB> parseComponentFile(const char *fname) {
  json::Error error;
  std::vector<json::Error> messages;
  const auto file =
      json::loadFile(fname, json::ParseOptions(), &error, &messages);
  std::unique_ptr<componentDB> db;
  if (file) {
    const json::Reader reader(*file);
    const json::Reader dbReader = reader.child("componentDB");
    db = std::make_unique<componentDB>(dbReader);
    dbReader.reportUnused(json::UnusedValues::kWarn, &messages);
    if (!reader.ok()) db.reset();
    for (const json::Error &e : reader.errors()) {
      logError("parseComponentFile");
      logPrintf("  %s\n", e.toString().c_str());
    }
  } else {
    logError("parseComponentFile");
    logPrintf("  %s\n", error.toString().c_str());
  }
  for (const json::Error &w : messages) {
    logWarning("parseComponentFile");
    logPrintf("  %s\n", w.toString().c_str());
  }
  return db;
}

//////////////////////////////////////////////////////////////////////
//
//  component functions
//
//////////////////////////////////////////////////////////////////////

component::component(void) : index(0) {}

component::component(const component &other) : synObject(other) {
  *this = other;
}

component &component::operator=(const component &other) {
  if (this == &other) return *this;
  if (other.dependencies) {
    dependencies =
        std::make_unique<std::vector<component *>>(*other.dependencies);
  } else {
    dependencies.reset();
  }
  index = other.index;
  name = other.name;
  return *this;
}
