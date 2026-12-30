//////////////////////////////////////////////////////////////////////
//
// DEMO - An evaluation plugin for Darwin2K
// Copyright (C) 2002 Chris Leger
//
// PUT LICENSE HERE
//////////////////////////////////////////////////////////////////////

#include "demoLocal.h"
#include <synDB.h>
#include <configuration.h>
#include <paramParser.h>
#include <evaluator.h>
#include <pidController.h>
#include "demoEval.h"

DEFINE_CLASS_ID(jointLocker);
DEFINE_CLASS_ID(hexDemoStuff);

hexDemoStuff::hexDemoStuff(void) {
  pid = NULL;
  kp = 1000;
  kv = 40;
  ki = 10;
  idealLegs = 0;
}

int hexDemoStuff::readParams(paramParser *parser) {
  if (!d2kComponent::readParams(parser)) {
    return 0;
  }

  parser->QGET_DOUBLE(kp);
  parser->QGET_DOUBLE(kv);
  parser->QGET_DOUBLE(ki);
  parser->QGET_INT(idealLegs);

  return 1;
}

int hexDemoStuff::simInit(d2kSimulator *Sim) {
  if (!d2kComponent::simInit(Sim)) return 0;

  pid = getD2kComponentByType(sim, pidController, 1);

  return 1;
}

int hexDemoStuff::init(std::vector<configuration *> *Cfgs) {
  if (pid) {
    logPrintf("using PID controller\n");
    if (isize(pid->cfgs) == 0) {
      logError("hexDemoStuff::init");
      logPrintf("  found a PID controller, but no cfgs are assigned to it.\n");
      logPrintf("  The pid controller must appear in the p-file before\n");
      logPrintf("  the hexDemoStuff.\n");
      return 0;
    }
    pid->active = 1;
    pid->setTorqueGains(kp, kv, ki);
    if (!pid->cfg) {
      logError("hexDemoStuff::init");
      logPrintf("  pid->cfg is NULL; can't figure out what to do.\n");
      return 0;
    }
    pid->pos = pid->cfg->pos;

    if (idealLegs) {
      for (int i = 0; i < pid->cfg->numJoints(); i++) {
        joint *jt = pid->cfg->getJoint(i);
        if (jt->type != joint::PRISMATIC) continue;
        jt->dryFriction(0) = 0;
        jt->viscousFriction(0) = 0;
      }
    }
  }
  return 1;
}

int jointLocker::readParams(paramParser *parser) {
  if (!d2kComponent::readParams(parser)) {
    return 0;
  }

  parser->QGET_INT(lockRevoluteJoints);
  parser->QGET_INT(lockPrismaticJoints);

  return 1;
}

int jointLocker::init(std::vector<configuration *> *Cfgs) {
  int i, j, k;

  if (!d2kComponent::init(Cfgs)) {
    return 0;
  }

  for (k = 0; k < isize(cfgs); k++) {
    configuration *c = getCfg(k);

    for (i = 0; i < c->numChains(); i++) {
      serialChain *ch = cfg->getChain(i);

      for (j = 0; j < ch->numJoints(); j++) {
        joint *jt = ch->getJoint(j);
        if (lockRevoluteJoints && jt->type == joint::REVOLUTE) {
          ch->setJointLock(j, 1);
        }
      }
    }
  }

  return 1;
}

// this adds our special classes to the database so that they can be
// instantiated by classname (e.g. through the p-file)
int initializeUserdemoEvalDB(void) {
  printf("Adding demo types.\n");
  fflush(stdout);

  ADD_DB_TYPE(d2kComponent, jointLocker, NULL);
  ADD_DB_TYPE(d2kComponent, hexDemoStuff, NULL);
  return 1;
}

// dlsym reads symbols from a dynamic library, but we have to look up
// the symbols as if they were C (not C++).  So, we use this macro to
// make a cover function for initializeUserEvalDB().
MAKE_C_DB_COVER(demoEval);
