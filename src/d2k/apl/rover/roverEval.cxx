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

#define D2K_INTERNAL
#include <globals.h>

#include <mathClasses.h>
#include <configuration.h>
#include <evaluator.h>
#include <terrain.h>
#include <collision.h>
#include <dynoSolver.h>
#include <roverEval.h>
#include <paramParser.h>
#include <dynoConstraint.h>
#include <locomotion.h>
#include <synDB.h>
#include <synDisp.h>

DEFINE_CLASS_ID(roverEvaluator);

roverEvaluator::roverEvaluator(void) {
  gravity = -9.8;
  initPos = 0;
  initQ = 0;
  o = NULL;
  addLimitConstraints = 0;
}

roverEvaluator::~roverEvaluator(void) {
}

int roverEvaluator::readParams(const char *fname) {
  int i;
  int retval = evaluator::readParams(fname);

  theSimParser.pushContext("roverEvaluator");
  // read required parameters
  retval &= theSimParser.GET_DOUBLE(maxTimePerMap);
  retval &= theSimParser.GET_DOUBLE(goalY);

  // read optional parameters
  theSimParser.QGET_TRIPLE(initPos);
  theSimParser.QGET_QUATERNION(initQ);
  theSimParser.QGET_DOUBLE(gravity);

  // read terrain parameters
  int numTerrainTypes = 1;
  retval &= theSimParser.GET_INT(numTerrainTypes);
  for (i = 0; i < numTerrainTypes; i++) {
    char varname[200];
    sprintf(varname, "terrainParams%d", i);

    if (!theSimParser.pushContext(varname)) {
      if (verboseLevel >= SO_ERRORS) {
	logError("roverEvaluator::readParams");
	logPrintf("  no context %s in file %s\n", varname, fname);
      }
      return 0;
    }

    int type, nx, ny;
    double w, l;
    double blendDist = 1.5, flatHeight = 0.0;
    double zorigin = 0;

    retval &= theSimParser.GET_ENUM(type);
    retval &= theSimParser.GET_INT(nx);
    retval &= theSimParser.GET_INT(ny);
    retval &= theSimParser.GET_DOUBLE(w);
    retval &= theSimParser.GET_DOUBLE(l);
    retval &= theSimParser.GET_DOUBLE(blendDist);
    retval &= theSimParser.GET_DOUBLE(flatHeight);
    retval &= theSimParser.GET_DOUBLE(zorigin);
    terrainParams *tp = new terrainParams;
    tp->type = type;
    tp->w = w;
    tp->l = l;
    tp->nx = nx;
    tp->ny = ny;
    tp->blendDist = blendDist;
    tp->flatHeight = flatHeight;
    tp->zorigin = zorigin;

    switch(type) {
    case terrainGenerator::FLAT:
      retval &= theSimParser.getDouble("h", tp->h);
      break;
    case terrainGenerator::SINUSOID:
      retval &= theSimParser.getDouble("xWavelen", tp->s.xWavelen);
      retval &= theSimParser.getDouble("yWavelen", tp->s.yWavelen);
      retval &= theSimParser.getDouble("xAmp", tp->s.xAmp);
      retval &= theSimParser.getDouble("yAmp", tp->s.yAmp);
      retval &= theSimParser.getDouble("xPhase", tp->s.xPhase);
      retval &= theSimParser.getDouble("yPhase", tp->s.yPhase);
      retval &= theSimParser.getInt("funcMode", tp->s.funcMode);
      break;
    case terrainGenerator::RANDOM:
      retval &= theSimParser.getInt("nsamp", tp->r.nsamp);
      retval &= theSimParser.getDouble("exponent", tp->r.exponent);
      retval &= theSimParser.getDouble("max", tp->r.max);
      break;
    default:
      if (verboseLevel >= SO_ERRORS) {
	logError("roverEvaluator::readParams");
	logPrintf("  bad type %d for %s\n", type, varname);
      }
      return 0;
    }

    tparams.addPtr(tp);
  }
  theSimParser.popContext();
  return retval;
}

int roverEvaluator::postComponentCreationHook(void) {
  tmodel = (terrainModel *)getComponentByType(terrainModel, 1);
  tgen = (terrainGenerator *)getComponentByType(terrainGenerator, 1);
  tcd = (collisionDetector *)getComponentByLabel("terrainIntersector");
  cd = (collisionDetector *)getComponentByLabel("collisionDetector");
  solver = (dynoSolver *)getComponentByType(dynoSolver, 1);
  return 1;
}

int roverEvaluator::init(configuration *Cfg) {
  int i, j;

  if (!evaluator::init(Cfg)) return 0;

  //
  // initialize dynamics and add joint constraints if necessary
  //
  cfg->gravity = triple(0, 0, gravity);
  cfg->initializeDynamics(); 
  if (!cfg->cs) cfg->cs = new constraintSolver(cfg);
  //cfg->cs->kp = 400;
  //cfg->cs->kv = 40;

  if (addLimitConstraints) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("adding joint limit constraints.\n");
    }
    for (i = 0; i < cfg->numChains(); i++) {
      serialChain *c = cfg->getChain(i);
      for (j = 0; j < c->numJoints(); j++) {
	joint *jt = c->getJoint(j);
	if (jt->type == joint::PRISMATIC && jt->useLimits) {
	  limitConstraint *lc = new limitConstraint(cfg, c, j);
	  cfg->addObject(lc);
	  lc->verboseLevel = constraintVerboseLevel;
	}
      }
    }
  }

  cfg->mech->root->Q = initQ;
  int upsideDown = 0;

  //
  // compute the initial pose for the robot.  we want the lowest wheel/foot
  //
  //
 computeMinZ:
  cfg->updateStateFromMech();
  cfg->updatePose();

  double minz = 1e6;
  double maxy = -1e6;
  for (i = 0; i < cfg->numEndPoints(); i++) {
    endPointRec *endPt = cfg->getEndPoint(i);
    triple &pt = cfg->getEndPoint(i)->xworld;
    double z = pt(2);
    if (IS_OF_TYPE(endPt->tool, locomotorModule, 1)) {
      if (IS_OF_TYPE(endPt->tool, wheelModule, 1)) {
	wheelModule *wm = (wheelModule *)(endPt->tool);
	wm->computeWheelTransforms();
	triple zaxis = triple(0, 0, -1) - 
	  (triple(0, 0, -1)*wm->axis())*wm->axis();
	zaxis *= wm->radius;
	z += zaxis(2);
      }
      if (z < minz) minz = z;
      if (pt(1) > maxy) maxy = pt(1);
    }
  }

  if (verboseLevel >= SO_INFO) {
    logPrintf("minz: %g  maxy: %g\n", minz, maxy);
  }

  if (!upsideDown && minz > cfg->mech->root->x(2)) {
    // the robot is "upside down" - wheels/feet are above origin of base.
    // flip it about y
    upsideDown = 1;
    cfg->mech->root->Q = quaternion(0, 0, 1, 0)*initQ;
    if (verboseLevel >= SO_INFO) {
      logPrintf("upside down.\n", minz, maxy);
    }
    goto computeMinZ;
  }

  cfg->updateState();
  (*cfg->pos)(0) += initPos(0);
  (*cfg->pos)(1) += initPos(1) - maxy;
  (*cfg->pos)(2) += initPos(2) - minz;
  cfg->updatePose();

  if (verboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(initPos);
    PRINT_VECTOR(*cfg->pos);
  }

  initState.resize(cfg->stateSize*2);
  cfg->getState(initState.elem());

  return 1;
}

int roverEvaluator::setVariables(const ptrList *taskParams) {
  return 1;
}

int roverEvaluator::cleanup(void) {
  return evaluator::cleanup();
}

int roverEvaluator::resetRoverAndTerrain(terrainParams *p) {
  int success;

  if (verboseLevel >= SO_INFO) logPrintf("generating next terrain map\n");

  if (tgen) {
    // we need to generate another terrain map
    if (tgen->o) {

      if (theSynDisplay) {
	objDisplay *od = theSynDisplay->getObjDisplay(tgen->o->o);
	if (od) delete od;
	else if (verboseLevel >= SO_WARNINGS) {
	  logWarning("roverEvaluator::resetRoverAndTerrain");
	  logPrintf(" no existing display for terrain poly.\n");
	}
      }
      // delete the old one
      if (verboseLevel >= SO_DEBUG) logPrintf("deleting old model\n");
      if (o) {
	if (cd) cd->removeObject(o);
	delete o;
      }
    }
    tgen->deleteObstacle();
    tgen->flatHeight = p->flatHeight;
    tgen->blendDist = p->blendDist;
    tgen->origin(2) = p->zorigin;
    tgen->nx = p->nx;
    tgen->ny = p->ny;
    tgen->xs = p->w/(p->nx - 1);
    tgen->ys = p->l/(p->ny - 1);

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("map type: %d\n", p->type);
      logPrintf("map size: %d x %d, cell size = %g x %g\n",
		tgen->nx, tgen->ny, tgen->xs, tgen->ys);
    }
    // create a new map

    switch(p->type) {
    case terrainGenerator::FLAT:
      success = tgen->generateFlatTerrain(p->h);
      break;
    case terrainGenerator::SINUSOID:
      success = 
	tgen->generateSinusoidalTerrain(p->s.xWavelen, p->s.xAmp, p->s.xPhase,
					p->s.yWavelen, p->s.yAmp, p->s.yPhase,
					p->s.funcMode);
      break;
    case terrainGenerator::RANDOM:
      success = tgen->generateRandomTerrain(p->r.nsamp, p->r.exponent,
					    p->r.max);
      break;
    default:
      success = 0;
      break;
    }
  }


  if (cd && tgen->o) {
    // create a copy of the polyhedronObstacle for
    if (verboseLevel >= SO_INFO) logPrintf("copying terrain obstacle\n");
    o = new cdPolyhedronObstacle("terrainCopy");
    o->setObstacle(tgen->o->o, 0);
    cd->addObstacle(o);

    if (!createObjDisplay(tgen->o->o, theSynDisplay) && 
	verboseLevel >= SO_WARNINGS) {
      logWarning("roverEvaluator::resetRoverAndTerrain");
      logPrintf("couldn't create display for terrain poly.\n");
    }
  }
  
  if (verboseLevel >= SO_INFO) logPrintf("resetting cfg state\n");
  cfg->setState(initState.elem());
  return 1;
}

// i don't know whether to be proud or ashamed of this one
#define IS_DONE(expr)\
((expr) ?\
   (verboseLevel >= SO_INFO ? logPrintf("%s: %d\n", #expr, (expr)), 1 : 1)\
: 0)

int roverEvaluator::simulateDriving(void) {
  int done = 0;
  int reachedGoal = 0;
  int tippedOver = 0;
  int success = 0;
  double elapsed, startTime;

  startTime = solver->currentTime;
  do {
    done = 0;
    reachedGoal = 0;

    // step forward
    solver->adaptiveStep(dt);

    // check to see if the user has punted on this one
    if (updateDisplay()) {
      success = 0;
      break;
    }
    elapsed = solver->currentTime - startTime;

    // compute some stopping criteria
    triple basePos = cfg->mech->root->x;
    if (basePos(1) >= goalY) {
      reachedGoal = 1;
    } 

    success = 1;
    // first check failure conditions
    done |= IS_DONE(elapsed > maxTimePerMap);
    done |= IS_DONE(checkTimeout());
    done |= IS_DONE(tippedOver);

    // check success condition - if we're done already, that means we've
    // failed for some reason
    if (done) success = 0;
    done |= IS_DONE(reachedGoal);
  } while (!done);

  return success;
}

int roverEvaluator::evaluateConfiguration(void) {
  int i;
  int success = 1;

  resetTimer();
  initDisplay();
  resetMetrics(&metrics);

  if (tparams.n > 0) {
    for (i = 0; i < tparams.n; i++) {
      resetRoverAndTerrain((terrainParams *)(tparams.list[i]));
      updateDisplay();
      success = simulateDriving();
      if (!success) break;
    }
  } else {
    updateDisplay();
    success = simulateDriving();
  }

  return success;
}

int initializeUserEvalDB(void) {
  ADD_DB_TYPE(evaluator, roverEvaluator, NULL);
  return 1;
}

