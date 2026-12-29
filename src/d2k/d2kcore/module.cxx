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
// $Id: module.cxx,v 1.4 2003/01/18 23:43:17 xrayjones Exp $
//
// Change History:
//   $Log: module.cxx,v $
//   Revision 1.4  2003/01/18 23:43:17  xrayjones
//   Added more stuff to printComponents
//
//   Revision 1.3  2003/01/16 19:07:19  xrayjones
//   Fixed bug in fixedBase, and re-enabled printLimits()
//
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.22  2001/12/12 04:38:10  xrayjones
//   Changes in collision detection for more generalized use
//
//
//////////////////////////////////////////////////////////////////////

#include <d2kLocal.h>
#include <configuration.h>
#include <componentDB.h>
#include <components.h>

static const double rotation[] = {-1, 0, 0,  0, 0, 1, 0, 0,
                                  0,  0, -1, 0, 0, 0, 0, 1};

int module::currentID = 0;
const tmatrix module::connectionRotation(rotation);

DEFINE_CLASS_ID(module);
DEFINE_CLASS_ID(linkModule);
DEFINE_CLASS_ID(dofModule);
DEFINE_CLASS_ID(jointModule);

int param::computeIval(void) {
  if (min == max) return ival;
  if (val > max)
    val = max;
  else if (val < min)
    val = min;
  return (ival = (int)((val - min) * ((1 << bits) - 1.0) / (max - min) + 0.5));
}

double param::computeVal(void) {
  // logPrintf("min: %.3lf max: %.3lf bits: %d ival: %d\n", min, max, bits,
  // ival);

  val = ival * (max - min) / ((1 << bits) - 1.0) + min;
  // logPrintf("  val: %.3lf\n", val);

  return val;
}

void param::randomize(void) {
  ival = lrand48() & ~(~0UL << bits);
  computeVal();
}

module::module(void) {
  ref = 0;
  name = NULL;
  isPrototype = 0;
  as = NULL;
  cfg = NULL;
  whichSide = RIGHT;
  objectID = currentID++;

  context = NULL;
  components = NULL;
  params = new ptrList;
  attachments = new ptrList;
  verboseLevel = moduleVerboseLevel;
}

module::module(const module &other) {
  int i;

  ref = other.ref;
  name = other.name;
  isPrototype = other.isPrototype;
  as = NULL;
  cfg = other.cfg;

  params = new ptrList(other.params->n);
  for (i = 0; i < other.params->n; i++) {
    params->addPtr(new param);
    *(getParam(i)) = *(other.getParam(i));
  }

  attachments = new ptrList(other.attachments->n);
  for (i = 0; i < other.attachments->n; i++) {
    attachments->addPtr(new attachment);
    *(getAttachment(i)) = *(other.getAttachment(i));
  }

  context = other.context;
  components = NULL;
  verboseLevel = other.verboseLevel;
  whichSide = other.whichSide;
}

module::~module(void) {
  int i;

  for (i = 0; i < params->n; i++) {
    delete getParam(i);
  }
  delete params;

  for (i = 0; i < numAttachments(); i++) {
    delete getAttachment(i);
  }

  delete attachments;
  if (components) delete components;
  if (name) {
    free(name);
  }
}

// instantiates a module from the given prototype.  The new object will
// have geometry defined by the prototype's createGeometry() method.
module *module::instantiate(module *prototype, handedness which) {
  int failed = 0;

  // create copy of prototype module
  module *m = (module *)(prototype->copy());

  if (!m) {
    if (moduleVerboseLevel >= SO_ERRORS) {
      logError("module::instantiate");
      logPrintf("  Couldn't copy prototype for module %s\n",
                prototype->className());
    }
    return NULL;
  }
  m->isPrototype = 0;

  if (which == module::INHERIT) {
    if (m->createGeometry(module::RIGHT)) {
      m->whichSide = module::RIGHT;
    } else
      failed = 1;
  } else {
    if (m->createGeometry(which)) {
      m->whichSide = which;
    } else
      failed = 1;
  }

  if (failed) {
    if (m->verboseLevel >= SO_ERRORS) {
      logError("module::instantiate");
      logPrintf("  Failed to create geometry for module %s\n", m->className());
    }
    return NULL;
  }

  m->cfg->modules->addPtr(m);

  // instantiate all child subgraphs of the prototype
  for (int i = 0; i < prototype->attachments->n; i++) {
    // get the attachment
    attachment *att = prototype->getAttachment(i);
    if (att->otherModuleRef > prototype->ref &&
        att->otherModuleRef < m->cfg->numPrototypes()) {
      // get the prototype for the other module
      module *childPrototype =
          prototype->cfg->getPrototype(att->otherModuleRef);

      // instantiate the other module
      module *child = instantiate(
          childPrototype,
          att->whichSide == module::INHERIT ? which : att->whichSide);
      if (!child) {
        return NULL;
      }
      child->parent = m;
      // attach the two modules
      handedness tempSide = att->whichSide;
      if (att->whichSide == module::INHERIT) att->whichSide = which;
      if (!m->makeConnection(att, child)) {
        if (m->verboseLevel >= SO_ERRORS) {
          logError("module::instantiate");
          logPrintf("  Error: makeConnection() failed for module %d (%s)\n",
                    prototype->ref, prototype->className());
        }
        return NULL;
      }
      att->whichSide = tempSide;

      if (child->type() == module::TOOL) {
        m->cfg->addEndpoint((toolModule *)child);
      }
    } else {
      if (m->verboseLevel >= SO_ERRORS) {
        logError("module::instantiate");
        logPrintf("  Error: module %d (%s) references module %d (max = %d)\n",
                  prototype->ref, prototype->className(), att->otherModuleRef,
                  prototype->cfg->numPrototypes());
      }
      return NULL;
    }
  }

  return m;
}

int module::makeConnection(attachment *att, module *otherModule) {
  connector *c1, *c2;
  int error = 0;

  if (att->connectorID >= numConnectors() || att->connectorID < 0) {
    if (verboseLevel >= SO_ERRORS) {
      logError("module::makeConnection");
      logPrintf("  bad connector id %d for module %d\n", att->connectorID, ref);
    }
    return 0;
  }
  c1 = getConnector(att->connectorID);

  if (att->otherConnectorID >= otherModule->numConnectors() ||
      att->otherConnectorID < 0) {
    if (verboseLevel >= SO_ERRORS) {
      logError("module::makeConnection");
      logPrintf("bad otherConnector id %d for attachment %d from module %d\n",
                att->otherConnectorID, att->connectorID, ref);
    }
    return 0;
  }

  c2 = otherModule->getConnector(att->otherConnectorID);
  c2->frame *= connectionRotation;
  c2->rotate(tmatrix::z, att->whichSide == module::LEFT
                             ? att->twist.val * M_PI / 180.0
                             : -att->twist.val * M_PI / 180.0);

  new connection(c1, c2, 0, error);
  if (error) {
    logError("module::makeConnection");
    logPrintf("  error in connection::connection (see above)\n");
    return 0;
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  void module::assignConnectorIDs(void)
//
//     numbering order:
//     - module's connectors (from assembly)
//     - internal, non-rigid connections, ordered by part
//     - internal, rigid connections, ordered by part
//
//////////////////////////////////////////////////////////////////////
void module::assignConnectorIDs(void) {
  int i, curId;

  for (i = 0; i < as->connectors->n; i++) {
    getConnector(i)->id = i;
  }

  curId = i;
  for (i = 0; i < as->numParts(); i++) {
    part *p = as->getPart(i);

    for (int j = 0; j < p->connectors->n; j++) {
      connector *c = p->getConnector(j);
      if (c->getConnection() && c->getConnection()->isJoint()) {
        c->id = curId++;
      }
    }
  }

  for (i = 0; i < as->numParts(); i++) {
    part *p = as->getPart(i);

    for (int j = 0; j < p->connectors->n; j++) {
      connector *c = p->getConnector(j);
      if (c->getConnection() && !c->getConnection()->isJoint()) {
        c->id = curId++;
      }
    }
  }
}

const component *module::getComponentByName(int param,
                                            const cptrList *deps) const {
  int i;
  static char *fn = "module::getComponentByName";

  if (param < 0 || param >= numParams()) {
    logError("module::getComponentByName");
    logPrintf("  bad parameter %d (should be from 0 to %d)\n", numParams() - 1);
    return NULL;
  }
  int pval = getParam(param)->ival;
  if (!context) return NULL;

  paramSpec *pspec = getParamSpec();
  char *compName = getParam(param)->componentName;
  char *compListName = (pspec ? pspec[param].componentClassName : NULL);

  if (!compName) {
    logError(fn);
    logPrintf("  parameter %d has no component name\n", param);
    return NULL;
  }
  if (!compListName) {
    logError(fn);
    logPrintf("  selecting component by name not supported for '%s'\n",
              className());
    return NULL;
  }

  const component *comp = context->getComponent(compListName, compName);

  if (!comp) {
    logError(fn);
    logPrintf("  did not find component '%s' in component context '%s'\n",
              compName, compListName);
    return NULL;
  }

  if (!deps || deps->n == 0) {
    // no dependencies
    return comp;
  }

  // have to check dependencies
  ptrList p;

  if (!context->copyComponentList(param, &p)) {
    if (verboseLevel >= SO_ERRORS) {
      logError(fn);
      logPrintf("  copyComponentList() failed.\n");
    }
    return NULL;
  }

  for (i = 0; i < deps->n; i++) {
    const component *dep = (component *)(deps->list[i]);
    if (!context->filterIncompatibilities(&p, dep)) {
      if (verboseLevel >= SO_ERRORS) {
        logError(fn);
        logPrintf(
            "  component '%s' (param %d) is not compatible with "
            "the previous components (a).\n",
            compName, param);
      }
      return NULL;
    }
  }

  // make sure that comp is in list of compatible components
  for (i = 0; i < p.n; i++) {
    const component *okComponent = (const component *)(p.list[i]);
    if (comp == okComponent) {
      return comp;
    }
  }
  if (verboseLevel >= SO_ERRORS) {
    logError(fn);
    logPrintf(
        "  component '%s' (param %d) is not compatible with "
        "the previous components (b).\n",
        compName, param);
  }
  return NULL;
}

//////////////////////////////////////////////////////////////////////
// param - which parameter
// dependencies - list of components that the parameter's comp depends on
//////////////////////////////////////////////////////////////////////
const component *module::getComponent(int param,
                                      const cptrList *dependencies) const {
  if (param < 0 || param >= numParams()) {
    logError("module::getComponent");
    logPrintf("  bad parameter %d (should be from 0 to %d)\n", numParams() - 1);
    return NULL;
  }
  int pval = getParam(param)->ival;
  if (!context) return NULL;

  if (getParam(param)->componentName) {
    // select component by name rather than by index number
    return getComponentByName(param, dependencies);
  }

  if (!dependencies || dependencies->n == 0) {
    // no dependencies

    return context->getComponent(param, pval);
  }

  // have to check dependencies
  ptrList p;

  if (context->copyComponentList(param, &p)) {
    for (int i = 0; i < dependencies->n; i++) {
      const component *dep = (component *)(dependencies->list[i]);
      if (!context->filterIncompatibilities(&p, dep)) {
        // no compatible components
        return NULL;
      }
    }
  } else {
    if (verboseLevel >= SO_ERRORS) {
      logError("module::getComponent");
      logPrintf("  copyComponentList() failed.\n");
    }
    return NULL;
  }

  if (pval > p.n - 1) pval = p.n - 1;

  return (const component *)(p.list[pval]);
}

//////////////////////////////////////////////////////////////////////
// param - which parameter
// dep - component that the parameter's component depends on
//////////////////////////////////////////////////////////////////////
const component *module::getComponent(int param, const component *dep) const {
  int pval = getParam(param)->ival;
  if (!context) return NULL;

  if (!dep) {
    // no dependencies
    return context->getComponent(param, pval);
  }

  // have to check dependencies
  ptrList p;

  if (context->copyComponentList(param, &p)) {
    if (!context->filterIncompatibilities(&p, dep)) {
      // no compatible components
      return NULL;
    }
  } else {
    if (verboseLevel >= SO_ERRORS) {
      logError("module::getComponent");
      logPrintf("  copyComponentList() failed.\n");
    }
    return NULL;
  }

  if (pval > p.n - 1) pval = p.n - 1;

  return (const component *)(p.list[pval]);
}

//////////////////////////////////////////////////////////////////////
//
// const component *module::getComponent(int whichParam)
//
//////////////////////////////////////////////////////////////////////

const component *module::getComponent(int whichParam) {
  const ptrList *depTab;
  int i, errors = 0;

#ifdef USE_CHECKS
  if (!context) {
    if (verboseLevel >= SO_ERRORS) {
      logError("module::getComponent");
      logPrintf("  module has no component context.\n");
    }
    return NULL;
  } else if (whichParam >= context->numLists() ||
             !context->getList(whichParam)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("module::getComponent");
      logPrintf("  parameter %d has no associated components.\n", whichParam);
    }
    return NULL;
  }
#endif

  if (!components) {
    // need to initialize component list

    depTab = compDepTable();

    components = new cptrList(numParams());
    components->n = numParams();

    if (depTab) {
      cptrList depComps;
      // logPrintf("%s components:\n", className());

      if (!depTab->list) {
        logError("module::getComponent");
        logPrintf("  class %s's component dependency table has a null list.\n",
                  className());
        logPrintf("  Check to make sure the dependency table is being\n");
        logPrintf("  initialized correctly (i.e. through \n");
        logPrintf("  %s::initializeDependencyTable(), and by\n", className());
        logPrintf("  supplying initializeDependencyTable() in the\n");
        logPrintf("  ADD_DB_TYPE macro.)\n\n");
        fflush(logFP);
        return NULL;
      }
      for (i = 0; i < numParams() && i < context->numLists(); i++) {
        if (context->getList(i)) {
          ptrList *dependencies = (ptrList *)depTab->list[i];

          if (!dependencies) {
            if (getParam(i)->componentName) {
              components->list[i] = getComponentByName(i, NULL);
            } else {
              components->list[i] = context->getComponent(i, getParam(i)->ival);
            }
          } else {
            for (int j = 0; j < dependencies->n; j++) {
              int idx = dependencies->getInt(j);
              if (idx < i) {
                if (!components->list[idx]) {
                  logError("module::getComponent");
                  logPrintf("  component for parameter %d depends on \n", i);
                  logPrintf("  parameter %d's component, which is NULL.\n",
                            idx);
                  logPrintf("  Make sure you have initialized the component\n");
                  logPrintf("  dependency table correctly.\n");
                  return NULL;
                }
                depComps.addPtr(components->list[idx]);
              } else {
                if (verboseLevel >= SO_ERRORS) {
                  logError("module::getComponent");
                  logPrintf(
                      "  class %s's parameter %d depends on parameter %d\n",
                      className(), i, idx);
                  logPrintf("  to prevent circular parameter dependencies, \n");
                  logPrintf("  parameters can only depend on lower-numbered\n");
                  logPrintf("  parameters.\n");
                }
                errors++;
              }
            }
            if (!errors) {
              components->list[i] = getComponent(i, &depComps);
            }
          }
          /*
          logPrintf("  param %d: %s %s\n", i,
                 ((const component *)(components->list[i]))->className(),
                 ((const component *)(components->list[i]))->name);
                 */
        } else {
          components->list[i] = NULL;
        }
      }
    } else {
      // no dependencies
      for (i = 0; i < numParams() && i < context->numLists(); i++) {
        if (context->getList(i)) {
          if (getParam(i)->componentName) {
            components->list[i] = getComponentByName(i, NULL);
          } else {
            components->list[i] = context->getComponent(i, getParam(i)->ival);
          }
        } else {
          components->list[i] = NULL;
        }
      }
    }

    for (; i < numParams(); i++) {
      components->list[i] = NULL;
    }

    if (errors) return NULL;
  }

  return (const component *)(components->list[whichParam]);
}

//////////////////////////////////////////////////////////////////////
//
//////////////////////////////////////////////////////////////////////
int module::computeMaximumNumComponents(int param, const ptrList *deps) const {
  int max = 0;
  /*static*/ ptrList copy(20), orig(20), depComponents(20);

  if (!context) return -1;

  if (!context->copyComponentList(param, &orig)) {
    return 0;
  }

  if (!deps || deps->n == 0) {
    // no dependencies
    return orig.n;
  }

  // for each dependent parameter, find the maximum number of components
  // that are compatible with a component from the dependent list

  for (int i = 0; i < deps->n; i++) {
    // get the component list for dependent parameter j
    int j = deps->getInt(i);
    context->copyComponentList(j, &depComponents);

    // for each component in the list, see how many components
    // are compatible with it.
    for (int k = 0; k < depComponents.n; k++) {
      const component *dep = (component *)(depComponents.list[k]);
      copy = orig;

      int temp = context->filterIncompatibilities(&copy, dep);
      if (verboseLevel >= SO_INFO) {
        logPrintf("dependency: %s %s  ", dep->className(), dep->name);
        logPrintf("  ->  %d\n", temp);
      }

      if (temp > max) max = temp;
    }
  }

  return max;
}

int module::computeComponentParameterSizes(void) {
  int i, errors = 0;
  const ptrList *depTab;

  if (!context) return 1;

  depTab = compDepTable();

  // check each parameter to see if there are components for it in the DB
  for (i = 0; i < context->numLists(); i++) {
    param *p = params->n > 0 ? getParam(i) : NULL;
    if (context->getList(i) && (!p || p->constFlag == VAR)) {
      if (verboseLevel >= SO_INFO) {
        logPrintf("  parameter %d:   ", i);
      }
      // parameter has components
      int size;
      const ptrList *l = NULL;

      if (depTab) {
        // have to take dependencies into account
        l = getDependencies(i);
      }

      // count maximum # of components for parameter
      size = computeMaximumNumComponents(i, l);

      // convert to # bits required
#ifdef USE_CHECKS
      if (size >= 0) {
#endif
        if (p) {
          for (size--, p->bits = 1; size > 1; p->bits++, size >>= 1)
            ;
        }
        if (verboseLevel >= SO_INFO) {
          logPrintf("  components: %d  ", size);
          if (p) logPrintf("bits:  %d\n", p->bits);
          fflush(stdout);
        }
#ifdef USE_CHECKS
      } else {
        if (verboseLevel >= SO_ERRORS) {
          logError("module::computeComponentParameterSizes");
          logPrintf("  computeMaximumNumComponents() returned -1!\n");
        }
        errors++;
      }
      fflush(stdout);
#endif
    }
  }

  if (errors) return 0;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//
//
//////////////////////////////////////////////////////////////////////
int operator==(const param &p1, const param &p2) {
  if (p1.ival == p2.ival && p1.constFlag == p2.constFlag &&
      p1.bits == p2.bits) {
    double tol = (p1.max - p1.min) / (1 << p1.bits);
    double tol2 = (p2.max - p2.min) / (1 << p2.bits);
    if (tol2 < tol) tol = tol2;

    if (fabs(p1.min - p2.min) < tol && fabs(p1.max - p2.max) < tol) {
      return 1;
    }
  }
  return 0;
}

int operator==(const attachment &att1, const attachment &att2) {
  return (att1.otherModuleRef == att2.otherModuleRef &&
          att1.moduleRef == att2.moduleRef &&
          att1.connectorID == att2.connectorID &&
          att1.otherConnectorID == att2.otherConnectorID &&
          att1.twist == att2.twist && att1.constFlag == att2.constFlag &&
          att1.whichSide == att2.whichSide);
}

int operator==(const module &m1, const module &m2) {
  if (m1.classID() != m2.classID() || m1.ref != m2.ref ||
      m1.whichSide != m2.whichSide || m1.context != m2.context)
    return 0;

  for (int i = 0; i < m1.numParams(); i++) {
    const param *p1 = m1.getParam(i);
    const param *p2 = m2.getParam(i);

    if (*p1 != *p2) return 0;
  }

  return 1;
}

void printComponents(configuration *cfg) {
  int i, j;
  double moduleComponentMass = 0;
  double mass;

  for (i = 0; i < cfg->numModules(); i++) {
    module *m = cfg->getModule(i);
    logPrintf("%s\n", m->className());

    for (j = 0; j < m->params->n; j++) {
      param *p = m->getParam(j);
      logPrintf("  param %d: %d %g\n", j, p->ival, p->val);
    }

    if (!m->components) continue;

    moduleComponentMass = 0;

    for (j = 0; j < m->components->n; j++) {
      component *c = (component *)(m->components->list[j]);
      if (c) {
        logPrintf("  param %d: %s %s\n", j, c->className(), c->name);
        if (IS_OF_TYPE(c, rotaryActuator, 1)) {
          rotaryActuator *act = (rotaryActuator *)c;
          mass = act->density * act->length * M_PI * act->diameter *
                 act->diameter / 4;

          logPrintf("    mass: %.3f kg\n", mass);
          moduleComponentMass += mass;
        } else if (IS_OF_TYPE(c, gearBox, 1)) {
          gearBox *gbx = (gearBox *)c;
          mass = gbx->density * gbx->length * M_PI * gbx->diameter *
                 gbx->diameter / 4;

          logPrintf("    mass: %.3f kg\n", mass);
          moduleComponentMass += mass;
        }
      }
    }
    logPrintf("  component mass for module %.3f\n", moduleComponentMass);
  }
}

void printLimits(configuration *cfg) {
  if (cfg->baseIsMobile()) {
    baseModule *base = cfg->getBase();
    logPrintf("base:\n");
    for (int i = 0; i < base->numDOF(); i++) {
      logPrintf(" dof [%d]  mv = %.3f  mt(0) = %.3f  ct = %.3f\n", i,
                base->maxVel(NULL, 0), base->maxTorque(NULL, 0, 0),
                base->contTorque(NULL, 0));
    }
  }

  for (int i = 0; i < cfg->numChains(); i++) {
    serialChain *c = cfg->getChain(i);
    logPrintf("chain %d\n", i);

    for (int j = 0; j < c->joints->n; j++) {
      joint *jt = c->getJoint(j);
      double mv = cfg->maxVel(jt, 0);
      double mt = cfg->maxTorque(jt, 0, 0);
      // FINISH - do something interesting here
#if 1
      if (jt->owner && IS_OF_TYPE(jt->owner, dofModule, 1)) {
        dofModule *dm = (dofModule *)(jt->owner);
        logPrintf(" dof [%d]  mv = %.3f  mt = %.3f  ct = %.3f\n", j,
                  dm->maxVel(jt, 0), dm->maxTorque(jt, 0, 0),
                  dm->contTorque(jt, 0));
      }
#endif
    }
  }
}
