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
//   $Id: d2kSimulator.cxx,v 1.8 2003/01/07 22:08:32 xrayjones Exp $
//
// Change history:
//   $Log: d2kSimulator.cxx,v $
//   Revision 1.8  2003/01/07 22:08:32  xrayjones
//   Made param context messages quiet
//
//   Revision 1.7  2003/01/03 22:14:52  xrayjones
//   Fixed core dump at exit due to display cleanup
//
//   Revision 1.6  2002/07/26 14:00:24  xrayjones
//   Bug fix
//
//   Revision 1.5  2002/03/14 17:14:04  xrayjones
//   Misc stuff
//
//   Revision 1.4  2002/01/30 03:55:52  xrayjones
//   Lots of changes
//
//   Revision 1.3  2002/01/29 08:10:16  xrayjones
//   Reorganization
//
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.10  2002/01/27 06:51:04  xrayjones
//   Misc updates
//
//   Revision 1.9  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.8  2002/01/26 21:56:44  xrayjones
//   Fixed bug revealed by hex demo
//
//   Revision 1.7  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.6  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <d2kLocal.h>
#include <dynoAux.h>
#include <synDB.h>
#include <configuration.h>
#include <d2kSimulator.h>
#include <d2kDisplayHook.h>
#include <dynamicLibs.h>
#include <jsonReader.h>
#include <paramParser.h>
#include <cfgComponent.h>
#include <simUpdateHook.h>

paramParser theSimParser;

DEFINE_CLASS_ID(d2kSimulator);
DEFINE_CLASS_ID(simUpdateHook);

d2kSimulator::d2kSimulator(void) {
  cfg = NULL;
  cfgs.clear();
  ds = NULL;
  maxRealtime = 30.0;
  verboseLevel = SO_WARNINGS;
  gravity = triple(0, 0, 0);
  useGravity = 1;
  useDynamicSimulation = 1;
  gravityInfluence = NULL;
  dt = 0.03;
  simTimeout = 120.0;
}

d2kSimulator::~d2kSimulator(void) {
  // the components may use the display and the dynamic system
  d2kComponents.clear();
  display.reset();
}

void d2kSimulator::resetTimer(void) { startSecs = (unsigned long)getSecs(); }

int d2kSimulator::dynoCleanup(void) {
  ownedDs.reset();
  gravityInfluence = NULL;
  ds = NULL;

  return 1;
}

int d2kSimulator::checkTimeout(void) {
  if (maxRealtime < 0) return 0;

  if (getSecs() - startSecs > maxRealtime) return 1;
  return 0;
}

int d2kSimulator::readParams(const char *filename) {
  const char *str;
  int retval = 1;

  int bombFlag = 0;
  int randomSeed;

  if (!theSimParser.pushContext("d2kSimulator", 1)) {
    if (!theSimParser.pushContext("evaluator")) {
      logError("d2kSimulator::readParams");
      logPrintf("  couldn't find d2kSimulator or evaluator context\n");
      logPrintf("  in p-file %s\n", filename);
      return 0;
    }
  }

  theSimParser.QGET_INT(useDynamicSimulation);
  theSimParser.GET_QUANTITY(maxRealtime, "s");
  theSimParser.GET_QUANTITY(dt, "s");
  theSimParser.GET_QUANTITY(simTimeout, "s");
  theSimParser.QGET_INT(verboseLevel);
  theSimParser.QGET_INT(lowDetailTubeNumSides);
  theSimParser.QGET_INT(useGravity);

  if (useGravity) {
    if (!theSimParser.QGET_QUANTITY(gravity, "m_per_s2")) {
      logError("d2kSimulator::readParams");
      logPrintf("  no gravity specified; add 'useGravity: false' if no\n");
      logPrintf("  gravity is desired.\n");
      retval = 0;
    }
  }
  if (theSimParser.QGET_INT(randomSeed)) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("random seed: %d\n", randomSeed);
    }
    srand48(randomSeed);
  }

  theSimParser.getInt("bombOnError", bombFlag, 1);
  setBombOnError(bombFlag);
  bombFlag = 0;
  theSimParser.getInt("bombOnWarning", bombFlag, 1);
  setBombOnWarning(bombFlag);

  theSimParser.popContext();

  return retval;
}

int d2kSimulator::init(std::vector<configuration *> *Cfgs) {
  int i;
  int retval = 1;
  configuration *c;

  cfgs.clear();
  cfgs = *Cfgs;

  if (isize(cfgs) <= 0) {
    logError("d2kSimulator::init");
    logPrintf("  empty configuration list\n");
    return 0;
  } else if (isize(cfgs) == 1) {
    cfg = getCfg(0);
  } else
    cfg = NULL;

  if (isize(cfgs) < minCfgs() || (maxCfgs() >= 0 && isize(cfgs) > maxCfgs())) {
    logError("d2kSimulator::init");
    logPrintf("  number of configurations is outside allowable range\n");
    logPrintf("  for class %s.\n", className());
    if (maxCfgs() >= 0) {
      logPrintf("  (must be between %d and %d, inclusive)\n", minCfgs(),
                maxCfgs());
    } else {
      logPrintf("  (must be greater than %d)\n", minCfgs());
    }
    return -1;
  }

  if (!ds) {
    ownedDs = std::make_unique<dynamicSystem>();
    ds = ownedDs.get();
  }
  ds->reset();

  if (theSimParser.pushContext("dynamicSystem", 1)) {
    if (!ds->readParams(&theSimParser)) {
      logError("d2kSimulator::init");
      logPrintf("  dynamicSystem::readParams() failed (see messages above)\n");
      retval = 0;
    }
    theSimParser.popContext();
  }

  if (useDynamicSimulation) {
    ds->setMode(dynamicSystem::DYNAMIC);
  } else {
    ds->setMode(dynamicSystem::KINEMATIC);
  }

  // ds keeps track of & frees the evUpdateHook
  ds->addObject(std::make_unique<simUpdateHook>(this));

  if (useGravity) {
    gravityInfluence = ds->addObject(std::make_unique<uniformField>(gravity));
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("entering d2kSimulator::init().\n");
  }

  for (i = 0; i < isize(cfgs); i++) {
    int readPose = 0;
    int pushedContext = 0;
    triple initPos(0);
    quaternion initQ(0);
    char str[200];

    c = getCfg(i);

    sprintf(str, "cfg%d", i);
    pushedContext = theSimParser.pushElement("cfgs", i, 1);
    if (theSimParser.QGET_QUANTITY(initPos, "m")) readPose = 1;
    if (theSimParser.QGET_QUATERNION(initQ)) readPose = 1;

    if (c->label.empty()) theSimParser.getString("label", c->label, 1);
    if (c->label.empty()) c->label = str;

    if (!c->init(ds)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("d2kSimulator::init()");
        logPrintf("  configuration::init() failed for cfg %d.\n", i);
      }
      if (pushedContext) theSimParser.popContext();
      return 0;
    }

    if (readPose) {
      if (verboseLevel >= SO_INFO) {
        logPrintf("Setting configuration %d (%s) initial pose:\n", i,
                  c->label.c_str());
        PRINT_TRIPLE(initPos);
        PRINT_TRIPLE(initQ);
      }

      normalize(initQ);
      c->updatePose(initQ, initPos);
    }

    if (verboseLevel >= SO_INFO) {
      printComponents(c);
      printLimits(c);
    }
    if (pushedContext) theSimParser.popContext();
  }

  for (i = 0; i < isize(d2kComponents); i++) {
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("calling d2kComponent::init for %s %s\n",
                getComponent(i)->className(), getComponent(i)->label.c_str());
    }
    if (!getComponent(i)->init(&cfgs)) {
      logError("d2kSimulator::init");
      logPrintf("  init failed for d2kComponent %d (class %s, label %s)\n", i,
                getComponent(i)->className(), getComponent(i)->label.c_str());
      return 0;
    }
  }

  if (display) display->init(Cfgs);

  if (!postCfgInitHook()) {
    logError("d2kSimulator::init");
    logPrintf("%s::postCfgInitHook() failed\n", className());
    return 0;
  }

  for (i = 0; i < isize(cfgs); i++) {
    retval &= getCfg(i)->initComponents();
  }

  if (!postCfgComponentInitHook()) {
    logError("d2kSimulator::init");
    logPrintf("%s::postCfgComponentInitHook() failed\n", className());
    return 0;
  }

  // Everything has been read now, except what only the displays use,
  // and the component database, which not all programs use.
  for (const char *section : {"synGLDisplay", "dynoGLDisplay", "componentDB"}) {
    theSimParser.root().optionalChild(section).markUsed();
  }
  theSimParser.warnUnused({"useDisplay", "startPaused", "recordFrames",
                           "animBaseName", "lowDetailDisplay", "numTrials"});
  if (!theSimParser.ok()) {
    logError("d2kSimulator::init");
    logPrintf("  there are errors in the parameter file (see above)\n");
    return 0;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("finished d2kSimulator::init().\n");
  }

  return retval;
}

int d2kSimulator::cleanup(void) {
  int i;
  int retval = 1;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("d2kSimulator::cleanup\n");
  }

  for (i = 0; i < isize(d2kComponents); i++) {
    d2kComponent *c = getComponent(i);
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  calling %s (%s)->cleanup\n", c->label.c_str(),
                c->className());
    }
    retval &= c->cleanup();
  }

  if (!retval) {
    if (verboseLevel >= SO_ERRORS) {
      logError("d2kSimulator::cleanup");
      logPrintf("  one or more d2kComponents returned 0 after cleanup().\n");
    }
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("  finished d2kSimulator::cleanup\n");
  }

  return retval;
}

int d2kSimulator::addComponent(std::unique_ptr<d2kComponent> c) {
  d2kComponents.push_back(std::move(c));
  return 1;
}

int d2kSimulator::createComponents(paramParser &p) {
  int i, enabled;
  char str[200];
  const char *componentClass;
  int retval = 1;

  if (!p.pushContext("d2kSimulator")) {
    if (!p.pushContext("evaluator")) {
      logError("d2kSimulator::createComponents");
      logPrintf("  couldn't find d2kSimulator or evaluator contexts\n");
      logPrintf("  in p-file\n");
      return 0;
    }
  }

  for (i = 0; i < p.numElements("components"); i++) {
    d2kComponent *c;
    p.pushElement("components", i);
    if (!p.getString("class", componentClass)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("d2kSimulator::createComponents");
        logPrintf("  couldn't read class for d2kComponent%d\n", i);
      }
      p.popContext();
      retval = 0;
      continue;
    }
    // at this point, we've read the d2kComponent class and parsed
    // its variables

    enabled = 1;
    p.QGET_INT(enabled);
    if (!enabled) {
      p.markUsed();
    } else {
      ////////////////////////////////////////
      // create and initialize the component
      ////////////////////////////////////////

      // create the component by classname
      std::unique_ptr<d2kComponent> c(createD2kComponentByName(componentClass));
      if (!c) {
        if (verboseLevel >= SO_ERRORS) {
          logError("d2kSimulator::createComponents");
          logPrintf("  Unable to create d2kComponent %s\n", componentClass);
        }
        return 0;
      }
      c->sim = this;
      if (verboseLevel >= SO_INFO) {
        logPrintf("created d2kComponent %s\n", componentClass);
      }

      p.getString("label", c->label, 1);
      if (c->label.empty()) c->label = "d2kComponent" + std::to_string(i);
      c->objectID = i;  // allows specific objects to be referred to later
      int componentRetval = c->readParams(&p);
      retval &= componentRetval;
      if (!componentRetval && verboseLevel >= SO_ERRORS) {
        logError("d2kSimulator::createComponents");
        logPrintf("  %s %s->readParams() returned 0.\n", c->className(),
                  c->label.c_str());
      }
      d2kComponents.push_back(std::move(c));
    }
    p.popContext();
  }

  p.popContext();

  if (retval) {
    for (i = 0; i < isize(d2kComponents); i++) {
      d2kComponent *c = getComponent(i);
      int componentRetval = c->simInit(this);
      if (!componentRetval && verboseLevel >= SO_ERRORS) {
        logError("d2kSimulator::createComponents");
        logPrintf("  %s->simInit() returned 0.\n",
                  c->label.empty() ? c->className() : c->label.c_str());
      }
      retval &= componentRetval;
    }
  }

  // remove the first display component; this'll be the master display
  display.reset();
  for (i = 0; i < isize(d2kComponents); i++) {
    d2kComponent *dc = getComponent(i);
    if (IS_OF_TYPE(dc, d2kDisplayHook, 1)) {
      d2kComponents[i].release();
      display.reset((d2kDisplayHook *)dc);
      removeAt(d2kComponents, i);
      if (verboseLevel >= SO_INFO) {
        logPrintf("found display component: %s %s\n", dc->className(),
                  dc->label.c_str());
        break;
      }
    }
  }

  if (!retval) {
    if (verboseLevel >= SO_ERRORS) {
      logPrintf("d2kSimulator::createComponents() failed (see above).\n");
    }
  }

  if (retval) retval &= postComponentCreationHook();

  return retval;
}

int d2kSimulator::update(int &violated, int shortCircuit) {
  int i;
  int retval = 1;
  int cviolated;

  violated = 0;

  for (i = 0; i < isize(cfgs); i++) {
    configuration *c;
    c = getCfg(i);
    c->updateConstraintDynamicValues();
    if (!c->updateComponents(violated)) {
      logError("d2kSimulator::update");
      logPrintf("  configuration::updateComponents() failed\n");
      return 0;
    }
    if (shortCircuit && violated < 0) {
      violated = -1;
      return 1;
    }
  }

  for (int i = 0; i < isize(d2kComponents); i++) {
    d2kComponent *c = getComponent(i);
    if (c->active) {
      retval &= c->update(cviolated);
      // the 'violated' value from display components is ignored
      if (IS_OF_TYPE(c, d2kDisplayHook, 1)) {
        cviolated = 0;
      }
    }
    if (cviolated < 0) {
      violated = -1;
      if (shortCircuit) return retval;
    } else if (cviolated > 0)
      violated = 1;
  }

  return retval;
}

std::unique_ptr<d2kSimulator> d2kSimulator::createD2kSimulatorFromFile(
    const char *pfilename) {
  const char *simType;

  if (!d2kParseFile(&theSimParser, pfilename)) {
    logError("d2kSimulator::createD2kSimulatorFromFile");
    logPrintf("error(s) while parsing %s\n", pfilename);
    return NULL;
  }

  if (!loadDynamicLibs(&theSimParser, INITIALIZE_EVAL_TYPES)) {
    logWarning("d2kSimulator::createD2kSimulatorFromFile");
    logPrintf("  Couldn't load dynamic libraries\n");
    logPrintf("  (This may be OK, but any unknown classes\n");
    logPrintf("  that may occur later are probably caused\n");
    logPrintf("  by this.)\n");
  }

  if (theSimParser.getString("evalType", simType, 1) ||
      theSimParser.GET_STRING(simType)) {
    std::unique_ptr<d2kSimulator> sim(createD2kSimulatorByName(simType));
    if (!sim) {
      logPrintf("\n\n***************************************************\n");
      logError("d2kSimulator::createD2kSimulatorFromFile");
      logPrintf("couldn't create d2kSimulator of type '%s'\n", simType);
      logPrintf("- Check for errors messages above from loadDynamicLibs()\n");
      logPrintf("- Make sure the correct dynamic library is specifed\n");
      logPrintf("  in the 'library' section of %s\n", pfilename);
      logPrintf("- This could also be caused by a typo in the value of\n");
      logPrintf("  the variable 'simType' in %s\n", pfilename);
      logPrintf("*******************************************************\n\n");
      return NULL;
    }
    if (!sim->readParams(pfilename)) {
      logError("d2kSimulator::createD2kSimulatorFromFile");
      logPrintf("%s::readParams failed\n", sim->className());
      return NULL;
    }
    if (!sim->createComponents(theSimParser)) {
      return NULL;
    }
    return sim;
  }
  return NULL;
}

int d2kSimulator::initializeAll(const char *pfilename) {
  if (!theSimParser.parseFile(pfilename)) {
    logError("d2kSimulator::initializeAll");
    logPrintf("error(s) while parsing %s\n", pfilename);
    return 0;
  }

  int retval = readParams(pfilename);
  retval &= createComponents(theSimParser);
  return retval;
}

d2kComponent *d2kSimulator::getComponentByLabel(const char *label) {
  for (int i = 0; i < isize(d2kComponents); i++) {
    d2kComponent *c = getComponent(i);
    if (c->label == label) return c;
  }
  return NULL;
}

d2kComponent *d2kSimulator::getComponentByClassID(int classID, int derivedOk) {
  for (int i = 0; i < isize(d2kComponents); i++) {
    d2kComponent *c = getComponent(i);
    if (c->isOfType(classID, derivedOk)) return c;
  }
  return NULL;
}

int d2kSimulator::getComponentsByClassID(int classID,
                                         std::vector<d2kComponent *> *l,
                                         int derivedOk) {
  l->clear();
  for (int i = 0; i < isize(d2kComponents); i++) {
    d2kComponent *c = getComponent(i);
    if (c->isOfType(classID, derivedOk)) l->push_back(c);
  }
  return isize(*l);
}

int d2kSimulator::doSimulation(void) {
  while (ds->currentTime() < simTimeout) {
    int error = 0;
    ds->stepForward(dt, &error);
    if (error == dynamicSystem::STEP_STUCK) return 0;
    if (updateDisplay()) break;
  }
  return 1;
}

int d2kSimulator::updateDisplay(void) {
  if (getenv("MHT")) {
    static int n;
    if (n++ % atoi(getenv("MHT")) == 0) {
      endPointRec *e = cfg->getEndPoint(0);
      printf(
          "t %.2f root %.2f %.2f %.2f tool %.2f %.2f %.2f q %.2f %.2f %.2f "
          "%.2f j",
          ds->currentTime(), cfg->mech->root->x(0), cfg->mech->root->x(1),
          cfg->mech->root->x(2), e->xworld(0), e->xworld(1), e->xworld(2),
          e->qworld.w(), e->qworld.x(), e->qworld.y(), e->qworld.z());
      for (int i = 0; i < cfg->mech->numJoints(); i++)
        printf(" %.2f", cfg->mech->getJoint(i)->pos(0));
      printf(" st %.0f\n", cfg->computeEnergyStability(gravity));
    }
  }
  if (display) {
    int punt;
    display->update(punt);
    if (punt) return 1;
  }
  return 0;
}
