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
//   $Id: hexController.cxx,v 1.10 2002/01/29 07:16:23 xrayjones Exp $
//
// Change history:
//   $Log: hexController.cxx,v $
//   Revision 1.10  2002/01/29 07:16:23  xrayjones
//   Reorganizing
//
//   Revision 1.9  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.8  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dynoUser.h>
#include <dynoUser.h>
#include <paramParser.h>
#include <darwin2k.h>
#include <path.h>
#include <locomotion.h>
#include <hexController.h>

DEFINE_CLASS_ID(hexController);

hexController::hexController(void) {
  bzero(paths, 6 * sizeof(void *));
  angleTol = M_PI / 6;
  omega = M_PI / 4;
  omegaDot = M_PI;
  cycleComplete = 0;
  moveToNext = 0;
  reachedInitialPose = 0;
  KImultiplier = -1;
}

int hexController::simInit(d2kSimulator *Ev) {
  int retval = d2kComponent::simInit(Ev);

  for (int i = 0; i < 6; i++) {
    auto owned = std::make_unique<relativePath>();
    relativePath *p = owned.get();
    paths[i] = p;
    sim->addComponent(std::move(owned));

    p->setNumPoints(4, 1);
    p->tol[0] = tol;
    p->vTol[0] = vtol;
    p->angleTol[0] = M_PI / 6;
    p->vel = vel;
    p->maxAcc = acc;
    p->omega = omega;
    p->maxOmegaDot = omegaDot;
    p->numRotationsIgnored = 3;
    p->ignoreRotation[0] = triple(1, 0, 0);
    p->ignoreRotation[1] = triple(0, 1, 0);
    p->ignoreRotation[2] = triple(0, 0, 1);
    p->useAppliedForce = 0;
    p->active = 1;
    p->targetPt = p->np - 1;
    p->currentPt = p->np - 1;
    p->reachedStart = 1;
    p->KImultiplier = KImultiplier;
  }

  return retval;
}

int hexController::init(std::vector<configuration *> *Cfgs) {
  int retval = d2kComponent::init(Cfgs);

  if (!IS_OF_TYPE(cfg->base, hexapodBase, 1)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("hexController::init");
      logPrintf("  base is type %s; must be derived from hexapodBase.\n",
                cfg->base->className());
    }
    return 0;
  }
  base = (hexapodBase *)(cfg->base);
  baseLength = base->getParam(0)->val;
  baseWidth = base->getParam(2)->val / 2;

  paths[0]->waypt[0] = triple(0, stride / 2, -bodyHeight);
  paths[0]->waypt[1] = triple(0, -stride / 2, -bodyHeight);
  paths[0]->waypt[2] = triple(0, -stride / 2, -bodyHeight + stepHeight);
  paths[0]->waypt[3] = triple(0, stride / 2, -bodyHeight + stepHeight);

  paths[1]->waypt[0] = paths[0]->waypt[2];
  paths[1]->waypt[1] = paths[0]->waypt[3];
  paths[1]->waypt[2] = paths[0]->waypt[0];
  paths[1]->waypt[3] = paths[0]->waypt[1];

  // next, copy paths
  for (int j = 0; j < 4; j++) {
    paths[2]->waypt[j] = paths[1]->waypt[j];
    paths[3]->waypt[j] = paths[0]->waypt[j];
    paths[4]->waypt[j] = paths[0]->waypt[j];
    paths[5]->waypt[j] = paths[1]->waypt[j];
  }

  // add left/right offset
  int i;
  for (i = 0; i < 4; i++) {
    paths[0]->waypt[i] -= triple(baseWidth + stepWidth, 0, 0);
    paths[1]->waypt[i] += triple(baseWidth + stepWidth, 0, 0);
    paths[2]->waypt[i] -= triple(baseWidth + stepWidth, 0, 0);
    paths[3]->waypt[i] += triple(baseWidth + stepWidth, 0, 0);
    paths[4]->waypt[i] -= triple(baseWidth + stepWidth, 0, 0);
    paths[5]->waypt[i] += triple(baseWidth + stepWidth, 0, 0);
  }

  // add front-to-back offsets
  for (i = 0; i < 6; i += 2) {
    int j;
    for (j = 0; j < 4; j++) {
      paths[i]->waypt[j] += triple(0, baseLength * (1.0 - i * 0.25), 0);
      paths[i + 1]->waypt[j] += triple(0, baseLength * (1.0 - i * 0.25), 0);
    }
    if (verboseLevel >= SO_INFO) {
      logPrintf("---%d---\n", i);
      for (j = 0; j < 4; j++) {
        printTriple(paths[i]->waypt[j]);
        logPrintf("\n");
      }
      logPrintf("---%d---\n", i + 1);
      for (j = 0; j < 4; j++) {
        printTriple(paths[i + 1]->waypt[j]);
        logPrintf("\n");
      }
    }
  }

  for (i = 0; i < 6; i++) {
    paths[i]->l = cfg->mech->root;
    setToolPath(cfg, base->endPoints[i], paths[i]);
    base->endPoints[i]->useAppliedForce = 1;
  }
  return retval;
}

int hexController::readParams(paramParser *parser) {
  int retval;

  retval = parser->GET_QUANTITY(stride, "m");
  retval &= parser->GET_QUANTITY(bodyHeight, "m");
  retval &= parser->GET_QUANTITY(stepHeight, "m");
  retval &= parser->GET_QUANTITY(stepWidth, "m");
  retval &= parser->GET_QUANTITY(vel, "m_per_s");
  retval &= parser->GET_QUANTITY(acc, "m_per_s2");
  retval &= parser->GET_QUANTITY(tol, "m");
  retval &= parser->GET_QUANTITY(vtol, "m_per_s");
  parser->QGET_INT(verboseLevel);
  parser->QGET_QUANTITY(angleTol, "rad");
  parser->QGET_QUANTITY(omega, "rad_per_s");
  parser->QGET_QUANTITY(omegaDot, "rad_per_s2");
  parser->QGET_DOUBLE(KImultiplier);

  retval &= d2kComponent::readParams(parser);
  if (!retval) {
    if (verboseLevel >= SO_ERRORS) {
      logError("hexController::readParams");
      logPrintf("failed to read required parameters.\n");
    }
  }
  return retval;
}

int hexController::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  int retval = d2kComponent::setVariables(taskParams);
  return retval;
}

int hexController::update(int &violated) {
  cycleComplete = 1;

  violated = 0;

  for (int i = 0; i < 6; i++) {
    cycleComplete &= paths[i]->reachedEnd;
    if (verboseLevel >= SO_DEBUG) {
      if (paths[i]->reachedEnd) {
        logPrintf("foot path %d complete\n", i);
      }
    }
  }
  if (cycleComplete && moveToNext) {
    for (int i = 0; i < 6; i++) {
      paths[i]->reset();
    }
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("completed gait cycle.\n");
    }
    moveToNext = 0;
  }

  return 1;
}
