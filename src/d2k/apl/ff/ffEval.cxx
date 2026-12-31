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
// CVS ID:
//   $Id: ffEval.cxx,v 1.19 2002/01/31 07:51:44 xrayjones Exp $
//
// Change history:
//   $Log: ffEval.cxx,v $
//   Revision 1.19  2002/01/31 07:51:44  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.18  2002/01/29 20:01:39  xrayjones
//   More fixes for reorganization
//
//   Revision 1.17  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.16  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.15  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

#define D2K_INTERNAL
#include <ffLocal.h>
#include <time.h>
#include <paramParser.h>
#include <matrixAux.h>
#include <collision.h>
#include <payload.h>
#include <path.h>
#include <ffEval.h>
#include <ffController.h>
#include <ffModules.h>
#include <synDB.h>

DEFINE_CLASS_ID(ffEvaluator);

ffEvaluator::ffEvaluator(void) {
  ffc = NULL;
  initTime = 10.0;
  numKinematicPaths = 1;
  useLock = 1;
}

ffEvaluator::~ffEvaluator(void) {}

int ffEvaluator::readParams(const char *filename) {
  int retval = 1;

  if (!pathEvaluator::readParams(filename)) {
    printf("pathEvaluator::readParams(%s) failed.\n", filename);
    return 0;
  }

  useGravity = 0;
  gravity = 0;

  initTime = simTimeout;
  theSimParser.pushContext("ffEvaluator");

  theSimParser.QGET_INT(useLock);
  theSimParser.QGET_QUANTITY(initTime, "s");

  retval &= theSimParser.GET_INT(numKinematicPaths);
  theSimParser.popContext();

  return retval;
}

int ffEvaluator::postComponentCreationHook(void) {
  int retval = pathEvaluator::postComponentCreationHook();

  ffc = getComponentByType(ffController, 1);

  payload *oru = (payload *)getComponentByLabel("ORU");
  payload *sat = (payload *)getComponentByLabel("ffSatellite");

  if (cd && oru && sat) {
    if (oru->l->cdb && sat->l->cdb) {
      oru->l->cdb->addIgnoredObject(sat->l->cdb);
      sat->l->cdb->addIgnoredObject(oru->l->cdb);
    } else {
      printf("warning in ffEvaluator::postComponentCreationHook():\n");
      printf("  missing cdBodies for payloads.\n");
    }
  }
  return retval;
}

int ffEvaluator::init(std::vector<configuration *> *Cfgs) {
  if (!pathEvaluator::init(Cfgs)) return 0;

  for (int i = 0; i < isize(d2kComponents); i++) {
    d2kComponent *c = getComponent(i);
    if (IS_OF_TYPE(c, relativePath, 1)) {
      relativePath *p = (relativePath *)c;
      if (!p->relPayload) {
        p->l = cfg->mech->root;
      }
      p->active = 0;
    } else if (IS_OF_TYPE(c, path, 1)) {
      ((path *)c)->active = 0;
    }
  }
  if (verboseLevel >= SO_INFO) {
    printf("cfg mass: %.1f\n", cfg->computeMass());
  }

  return 1;
}

int ffEvaluator::evaluateConfiguration(void) {
  double displayDt;
  int i, pathnum, reachedEnd;
  timeMetric *tm = NULL;
  linkDeflectionMetric *dm = NULL;
  collisionMetric *cm = NULL;
  int failed = 0;
  clock_t start, end, pstart;
  int dynamicsActive = 0;
  payload *sat = (payload *)getComponentByLabel("ffSatellite");
  triple satStartPos;
  double timeout, mass;
  triple origCG, cg;
  int checkCollisions;
  int madeProgress;

  double lastProgressTime;

  extern void setMinSV(double);
  displayDt = dt;
  setMinSV(1e-4);

  resetTimer();
  updateDisplay();

  resetMetrics(&metrics);

  for (i = 0; i < isize(metrics); i++) {
    metric *m = getMetric(i);
    if (m->isActive() && IS_OF_TYPE(m, linkDeflectionMetric, 1)) {
      dm = (linkDeflectionMetric *)m;
      printf("Link deflections active.\n");
    } else if (IS_OF_TYPE(m, dynamicPathCompletionMetric, 1)) {
      // turn on dynamics if we're using dynamicPathCompletion.
      dynamicsActive = m->isActive();
      printf("Dynamics active.\n");
    } else if (IS_OF_TYPE(m, collisionMetric, 1)) {
      cm = (collisionMetric *)m;
    } else if (IS_OF_TYPE(m, timeMetric, 1)) {
      tm = (timeMetric *)m;
    }
  }
  if (isize(metrics) == 0) dynamicsActive = 1;

  // ffc->active = 0;
  ffc->singularCount = 0;
  ffc->lastTime = -1;

  cfg->setChainCost(simChainCost);
  cfg->setBaseCost(baseCost);

  if (cd && (cm || isize(metrics) == 0) && cd->active) {
    checkCollisions = 1;
    printf("using collision detection.\n");
  }

  ds->setMode(dynamicSystem::KINEMATIC);
  ds->reset();

  for (i = 0; i < isize(metrics); i++) {
    metric *m = getMetric(i);
    if (m->isActive())
      m->reset();
    else
      m->setToWorst();
  }

  if (numKinematicPaths > 0) cfg->setMotionMode(configuration::CHAINS_ONLY);

  if (dm && dm->active) {
    cfg->computeLockedTorques = 1;
  } else {
    cfg->computeLockedTorques = 0;
  }

  // make sure state is consistent
  // cfg->updateStateFromMech();

  start = clock();
  timeout = initTime;

  for (pathnum = 0; pathnum < numBasePoses; pathnum++) {
    pstart = clock();
    // stop the robot, and the payload that it may have got since the last path
    cfg->mech->updateSystemVelFromMech();
    *cfg->mech->systemVel = 0;
    cfg->mech->acc = 0;
    cfg->mech->updateMechFromSystemVel();
    cfg->updateStateFromMech();
    satStartPos = sat->l->x;

    if (pathnum == numKinematicPaths) {
      // finished moving arms to initial pose
      if (dynamicsActive) {
        ds->setMode(dynamicSystem::DYNAMIC);
      } else {
        ds->setMode(dynamicSystem::KINEMATIC);
      }
      cfg->setMotionMode(configuration::ALL);
      cfg->updatePose(originOrientation, origin);
      timeout = simTimeout;
    }

    for (i = 0; i < cfg->numEndPoints(); i++) {
      FIXME();
      genericPath *oldPath = (genericPath *)(cfg->getEndPoint(i)->userData);
      if (oldPath) oldPath->active = 0;
    }

    for (i = 0; i < numPaths(pathnum); i++) {
      genericPath *p = getPath(pathnum, i);
      if (p) {
        setToolPath(cfg, p->endPtNum, p);
        p->reset();
        p->active = 1;
        if (useLock) cfg->setLockFromEndpoint(p->endPtNum, 0, 1);
      }
    }
    for (i = 0; i < cfg->numEndPoints(); i++) {
      endPointRec *pt = cfg->getEndPoint(i);
      genericPath *gp = (genericPath *)(pt->userData);
      FIXME();
      if ((!gp && pathnum == 0) || (gp && gp->pathNum < pathnum)) {
        // pt->p->active = 0;
        // pt->useAppliedForce = 0;
        pt->tipForce = pt->tipTorque = 0;

        setToolPath(cfg, i, NULL);
        if (useLock) cfg->setLockFromEndpoint(i, 1, 1);
      }
    }

    reachedEnd = 0;

    int firstTime = 1;

    if (!failed) do {
        int error = 0;
        ds->stepForward(displayDt, &error);
        if (error == dynamicSystem::STEP_STUCK) {
          reachedEnd = 0;
          break;
        }

        if (pathnum >= numKinematicPaths) {
          // only apply metrics after kinematic paths
          if (checkCollisions) cd->checkCollisions();

          applyMetrics(&metrics, this, 0, 1);
          if (verboseLevel >= SO_DEBUG) {
            if (firstTime) {
              cfg->computeCG(mass, origCG);
              firstTime = 0;
            } else {
              cfg->computeCG(mass, cg);
              printf("%g\n", abs(cg - origCG));
            }
          }
          ctrl->active = 0;
          if (ffc) ffc->active = 1;
        } else if (pathnum > 0 && cm) {
          // still check collisions & update collisionMetric on all but
          // the first path
          if (checkCollisions) cd->checkCollisions();
          cm->evaluate(this);
        }
        reachedEnd = 1;

        for (i = 0; i < numPaths(pathnum); i++) {
          genericPath *p = getPath(pathnum, i);
          if (p && !p->reachedEnd) {
            reachedEnd = 0;
            break;
          }
        }
        if (updateDisplay()) break;

        madeProgress = 0;
        if (ctrl->madeProgress(ds->currentTime())) {
          lastProgressTime = ds->currentTime();
          madeProgress = 1;
        }
#if 0
      // FIXME
      if (dynamicsActive && abs(sat->l->x - satStartPos) > 0.5) {
	reachedEnd = 0;
	failed = 1;
	if (verboseLevel >= SO_INFO) {
	  printf("too much satellite motion from instability.\n");
	}
	break;
      }
#endif
      } while (!reachedEnd && /*ds->madeProgress &&*/
               (ds->currentTime() - lastProgressTime < 1.0) &&
               ds->currentTime() < timeout && !checkTimeout() &&
               ctrl->singularCount < 30);

    if (!reachedEnd) {
      failed = 1;
      if (verboseLevel >= SO_INFO) {
        printf("Couldn't complete path.\n");
        printf("  madeProgress: %d\n", madeProgress);
        printf("  currentTime: %g  timeout: %g\n", ds->currentTime(),
               simTimeout);
        printf(" 	 singularCount: %d\n", ctrl->singularCount);
        printf("  checkTimeout(): %d\n", checkTimeout());
      }
    }

    // apply non-state-dependent metrics at end of path
    applyMetrics(&metrics, this, 1, 0);
    end = clock();
    if (verboseLevel >= SO_INFO) {
      printf("path time: %.3f seconds\n",
             (end - pstart) / (float)CLOCKS_PER_SEC);
    }
  }

  end = clock();
  double evalTime = (end - start) / (double)CLOCKS_PER_SEC;
  if (verboseLevel >= SO_INFO) {
    printf("eval time: %.3f seconds\n", evalTime);
    printf("sim time:  %.3f seconds\n", ds->currentTime());
    printf("ratio: %.3f (sim/real)\n", ds->currentTime() / evalTime);
  }
  if (failed) {
    if (verboseLevel >= SO_INFO) {
      printf("setting time to max.\n");
    }
    fflush(stdout);
    if (tm) tm->setToWorst();
  } else {
    if (tm) tm->elapsed = ds->currentTime();
  }

  return 1;
}

int initializeUserffEvalDB(void) {
  printf("Adding free-flyer types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, ffBase, NULL);
  ADD_DB_TYPE(module, MEETool, NULL);
  ADD_DB_TYPE(d2kSimulator, ffEvaluator, NULL);
  return 1;
}

MAKE_C_DB_COVER(ffEval);
