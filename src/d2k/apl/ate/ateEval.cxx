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

#include <globals.h>

#include <mathClasses.h>
#include <configuration.h>
#include <evaluator.h>
#include <terrain.h>
#include <obstacles.h>
#include <collision.h>
#include <solver.h>
#include <paramParser.h>
#include <synDB.h>

#include <ateModules.h>

#if 0
#include <ateEval.h>

DEFINE_CLASS_ID(ateEvaluator);

ateEvaluator::ateEvaluator(void) {
  gravity = -9.8;
  o = NULL;
  addLimitConstraints = 0;
}

ateEvaluator::~ateEvaluator(void) {
}

int ateEvaluator::readParams(const char *fname) {
  triple anchorPos0, anchorPos1;
  int i;
  int retval = evaluator::readParams(fname);

  EVparser.pushContext("ateEvaluator");
  // read required parameters
  retval &= EVparser.GET_TRIPLE(anchorPos0);
  retval &= EVparser.GET_TRIPLE(anchorPos1);

  anchorPos[0] = anchorPos0;
  anchorPos[1] = anchorPos1;

  // read optional parameters
  EVparser.QGET_TRIPLE(initPos);
  EVparser.QGET_QUATERNION(initQ);
  EVparser.QGET_DOUBLE(gravity);

  EVparser.popContext();
  return retval;
}

int ateEvaluator::postComponentInit(void) {
  tmodel = (terrainModel *)getEvComponentByClassName(terrainModel, 1);
  tcd = (collisionDetector *)getEvComponentByLabel("terrainIntersector");
  cd = (collisionDetector *)getEvComponentByLabel("collisionDetector");
  solver = (DEsolver *)getEvComponentByClassName(DEsolver, 1);
  return 1;
}

int ateEvaluator::init(configuration *Cfg) {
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

  cfg->addJointLimitConstraints();
  cfg->mech->root->Q = initQ;

  cfg->updateState();
  cfg->updatePose();

  return 1;
}

int ateEvaluator::setVariables(const ptrList *taskParams) {
  return 1;
}

int ateEvaluator::cleanup(void) {
  return evaluator::cleanup();
}

// i don't know whether to be proud or ashamed of this one
#define IS_DONE(expr)\
((expr) ?\
   (verboseLevel >= SO_INFO ? logPrintf("%s: %d\n", #expr, (expr)), 1 : 1)\
: 0)

int ateEvaluator::evaluateConfiguration(void) {
  int i;
  int success = 1;

  resetTimer();
  initDisplay();
  resetMetrics(&metrics);

  return success;
}
#endif

int initializeUserEvalDB(void) {
  //  ADD_DB_TYPE(evaluator, ateEvaluator, NULL);
  ADD_DB_TYPE(module, srrWheel, NULL);
  return 1;
}

MAKE_C_DB_COVER(Eval);


