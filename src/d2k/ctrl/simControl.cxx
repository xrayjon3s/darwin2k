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

#include <systemIncs.h>

#include <configuration.h> 
#include <plan.h>
#include <svdSupport.h>
#include <simControl.h>
#include <solver.h>

simController::simController(configuration *CFG) {
  cfg = CFG;
  
  cfgState = NULL;

  ignoreLimitThresh = 0.1;
  gradientStepSize = 0.001;

  lastOmega = -1;
  mu = 0.1;
  lambda0 = 0.0003;

  singularCount = 0;

  maxDt = 0.5;       // half-second 
  maxError = 0.001;  // 1mm
  stepsize = 0.01;
  lastStepsize = 0.01;
 
  mode = NORMAL;
  travelVel = 2.0;

  lastTime = -1;
  madeProgress = 0;

  currentTime = 0;

  dirP = NULL;
  solver = NULL;
  lastTipOmega = NULL;
  lastTipVel = NULL;

  lastTargetPt = 0;
  lastVelCmd = NULL;
  lastPos = NULL;
  lastQ = NULL;
}

simController::~simController(void) {
  if (cfgState) delete cfgState;
  if (dirP) delete dirP;
  if (lastTargetPt) delete [] lastTargetPt;
  if (lastVelCmd) delete [] lastVelCmd;
  if (lastTipVel) delete [] lastTipVel;
  if (lastTipOmega) delete [] lastTipOmega;
  if (lastPos) delete [] lastPos;
  if (lastQ) delete [] lastQ;
}

int simController::checkProgress(void) {
  int i, j;
  endPointRec *endPt;
  int reachedFirst = 1;
  vector gv(6);

  madeProgress = 0;
  if (lastTime >= 0) {
    //
    // see if any tools have reached the next target point in their paths
    //
    for (i = 0; i < cfg->numEndPoints(); i++) {
      // get relevant data	 
      endPt = cfg->getEndPoint(i);
      path *p = endPt->p;
      if (!p) continue;

      if (p->targetPt != lastTargetPt[i]) {
	madeProgress = 1;
	break;
      } 

      //
      // compute velocity towards target point for each tool
      //	
      double cmdVel = abs(lastVelCmd[i]);
      triple vel = (endPt->xworld - lastPos[i]) / (currentTime - lastTime);
      triple omega = computeOmega(lastQ[i], endPt->qworld, currentTime - lastTime);
      for (j = 0; j < 3; j++) {
	gv(j) = vel(j);
	gv(j+3) = omega(j);
      }
      double dot = fabs(gv * lastVelCmd[i])/(abs(gv)*cmdVel);

      if (dot > 0.1 || cmdVel < 1e-3) {
	madeProgress = 1;
	break;
      } else if (verboseLevel >= SO_INFO) {
	logPrintf("dot: %g\n", dot);
	logPrintf("gv : %.3f %.3f %.3f %.3f %.3f %.3f\n",
	       gv(0), gv(1), gv(2), gv(3), gv(4), gv(5));
	logPrintf("cmd: %.3f %.3f %.3f %.3f %.3f %.3f\n",
	       lastVelCmd[i](0), lastVelCmd[i](1), lastVelCmd[i](2), 
	       lastVelCmd[i](3), lastVelCmd[i](4), lastVelCmd[i](5));
      }
    }
  } 

  if (mode == FIND_MECH_POSE) {
    for (i = 0; i < cfg->numEndPoints(); i++) {
      // get relevant data	 
      endPt = cfg->getEndPoint(i);
      path *p = endPt->p;

      if (!p->reachedFirstPt) {
	reachedFirst = 0;
      }
    }
  }

  for (i = 0; i < cfg->numEndPoints(); i++) {
    endPt = cfg->getEndPoint(i);
    lastTargetPt[i] = endPt->p->targetPt;
  }

  return reachedFirst;
}

void simController::setMode(controllerMode m) {
  mode = m;

  switch(mode) {
  case FIND_BASE_POSE:
    cfg->setMotionMode(configuration::BASE_ONLY);
    if (cfg->base->isBase()) ((baseModule *)(cfg->base))->setFullMotion(1);
    break;
  case FIND_MECH_POSE:
    cfg->setMotionMode(configuration::ALL);
    if (cfg->base->isBase()) ((baseModule *)(cfg->base))->setFullMotion(1);
    break;
  case NORMAL:
    cfg->setMotionMode(configuration::ALL);
    if (cfg->base->isBase()) ((baseModule *)(cfg->base))->setFullMotion(0);
    break;
  }
  lastOmega = 1.0;
}

void simController::simStep(double dt, vector &endPointVector, 
			    int updatePose) {
  triple pt, pt2, v;
  int j, k, offset;
  double scale;
  endPointRec *endPt;
  triple endPoint;
  quaternion qtool;
  int hasNullspace, singular, ignoringDirections;

  if (!cfg->J) cfg->allocateJacobian();
  if (!cfg->vel) cfg->allocateCommands();
  if (dx.size() != cfg->J->nrows()) dx.resize(cfg->J->nrows());
  if (acc.size() != cfg->vel->size()) acc.resize(cfg->vel->size());
  if (cost.size() != cfg->vel->size()) cost.resize(cfg->vel->size());
  if (maxVel.size() != cfg->vel->size()) maxVel.resize(cfg->vel->size());
  if (!lastTargetPt) lastTargetPt = new int[cfg->numEndPoints()];
  if (!lastVelCmd) lastVelCmd = new vector[cfg->numEndPoints()];
  if (!lastPos) lastPos = new triple[cfg->numEndPoints()];
  if (!lastQ) lastQ = new quaternion[cfg->numEndPoints()];
  

  offset = 0;
  singular = 0;
  ignoringDirections = 0;

  // record old velocity; we'll subtract the commanded velocity later to
  // compute the acceleration 
  acc = *cfg->vel;

  // compute jacobian, and joint commands from SRI/SVD
  cfg->computeJacobian();

  lastTime = currentTime;

  // compute desired endpoint velocities
  for (j = 0; j < cfg->numEndPoints(); j++) {
    // get relevant data 
    endPt = cfg->getEndPoint(j);

    if (endPt->p) {
      // get vector containing endpoint velocity
      vector dxblock;

      // compute endpoint motion for next pt on path
      dxblock = endPt->p->computeVel(dt); 
      lastVelCmd[j] = dxblock;
      lastPos[j] = endPt->xworld;
      lastQ[j] = endPt->qworld;

      // insert it into vector for whole mechanism
      for (k = 0; k < dxblock.size(); k++) {
	dx(offset) = dxblock(k);
	offset++;
      }
      
      if (endPt->p->P) ignoringDirections = 1;
    }
  }

  vector &vel = *(cfg->vel);
  
  if (ignoringDirections) {
    if (!dirP) composeProjectionMatrix();

    *cfg->J = (*dirP)*(*cfg->J);
    dx = (*dirP)*dx;
  }
    
  vel = computeSRIJointDiffs(cfg->J, dx, lastOmega, mu, lambda0, singular,
			     hasNullspace, &nullSpace);

  if (singular != 0) {
    singularCount++;
    if (verboseLevel >= SO_INFO) {
      logPrintf("singularCount: %d\n", singularCount);
    }
  }

  if (hasNullspace == 1) {
    // do redunancy optimization to avoid joint limits
    if (limitGradient.size() != vel.size()) {
      limitGradient.resize(vel.size());
    }
    
    cfg->computeLimitGradient(limitGradient);
    
    // if mech is not near joint limits, don't bother w/ trying to avoid them
    if (abs(limitGradient) >= ignoreLimitThresh) {
      if (nullSpace.ncols() > 0 && 
	  pseudoInverse((~nullSpace)*nullSpace, nullSpaceInv)) { 
	if (P.nrows() != nullSpace.nrows()) {
	  P.resize(nullSpace.nrows(), nullSpace.nrows());
	}
	P = nullSpace*nullSpaceInv*~nullSpace;
	
	// take step in gradient direction, projected onto NS
	vel -= gradientStepSize*P*limitGradient;
      } 
    }
  }

  cfg->getCostVector(cost);
  cfg->getMaxVelocityVector(maxVel);

  scale = 1.0;

  if (mode == NORMAL) {

    // make sure max joint velocity is reasonable
    for (j = 0; j < vel.size(); j++) {
      double jtVel = fabs(vel(j))/cost(j);
      if (jtVel > maxVel(j)) {
	double tempScale = maxVel(j)/jtVel;
	if (tempScale < scale) scale = tempScale;
      }
    }
  }  
  
  // move the mechanism
  vel *= scale;

  if (mode == NORMAL) {
    acc -= vel;
    acc /= -dt;

    cfg->setJointRates(vel, acc);
  }

  if (updatePose) {
    cfg->differentialMove(vel, dt);
  
    // compute position of endpoints, used for measuring error for
    // adaptive step sizing
    for (j = 0; j < cfg->numEndPoints(); j++) {
      bcopy(&cfg->getEndPoint(j)->xworld(0), 
	    &endPointVector(j*3), 3*sizeof(double));
    }
  }
}

double breakTime = 1e6; 

void simController::savePathSpeeds(void) {
  if (!lastTipOmega) lastTipOmega = new triple[cfg->numEndPoints()];
  if (!lastTipVel) lastTipVel = new triple[cfg->numEndPoints()];

  for (int i = 0; i < cfg->numEndPoints(); i++) {
    path *p = cfg->getEndPoint(i)->p;
    lastTipOmega[i] = p->lastOmega;
    lastTipVel[i] = p->lastVel;
  }
}


void simController::restorePathSpeeds(void) {
  for (int i = 0; i < cfg->numEndPoints(); i++) {
    path *p = cfg->getEndPoint(i)->p;
    p->lastOmega = (lastTipOmega[i]+p->lastOmega)/2;
    p->lastVel = (lastTipVel[i]+p->lastVel)/2;
  }
}

double simController::stepForward(double totalDt, int useDynamicSimulation) {
  if (useDynamicSimulation) {
    return stepForwardWithDynamics(totalDt);
  }

  vector v1(cfg->numEndPoints()*3);
  vector v2(cfg->numEndPoints()*3);
  double actualDt = 0.0;
  double temp;
  int cnt = 0;
  
  if (!cfgState) cfgState = new vector(cfg->stateSize());
  
  while (actualDt < totalDt && singularCount < 30 && cnt < 30) {
    //     
    // take one big step
    //
    savePathSpeeds();
    cfg->getState(&(*cfgState)(0));
    temp = lastOmega;
    
    if (currentTime > breakTime) {
      cout << "break: " << currentTime << endl;
    }
    
    simStep(stepsize, v1);
    //
    // take 2 small steps
    //
    lastOmega = temp;
    cfg->setState(&(*cfgState)(0));
    cfg->differentialMove(*cfg->vel, stepsize/2.0);

    // hack
    currentTime += stepsize/2.0;

    //
    // take another small step
    //
    restorePathSpeeds();

    simStep(stepsize/2.0, v2);

    // compute error and max dt
    double ratio, error = abs(v2-v1);

    if (error > 1e-9) ratio = sqrt(maxError/error);
    else ratio = 4;

    currentTime += stepsize/2;
    actualDt += stepsize;

    lastStepsize = stepsize;
    stepsize *= ratio;
    if (stepsize > maxDt) stepsize = maxDt;
    else if (stepsize < 0.0001) stepsize = 0.0001;
    else if (isnan(stepsize)) return actualDt;
    
    cnt++;
    if (checkProgress() && mode == FIND_MECH_POSE) {
      if (verboseLevel >= SO_INFO) {
	logPrintf("----------------------reached first point\n");
      }
      break;
    }
  }

  return actualDt;
}

double simController::stepForwardWithDynamics(double totalDt) {
  vector v1(cfg->numEndPoints()*3);
  vector v2(cfg->numEndPoints()*3);
  vector tempVel(cfg->vel->size());
  vector tempAcc(cfg->vel->size());
  double actualDt = 0.0;
  double temp;
  int cnt = 0;
  
  if (!cfgState) cfgState = cfg->mech->allocateStateVector();  
  
  while (actualDt < totalDt && singularCount < 30 && cnt < 30) {
    //
    // take one big step
    //
    cfg->getState(&(*cfgState)(0));
    temp = lastOmega;
    simStep(stepsize, v1);

    //
    // take 2 small steps
    //
    lastOmega = temp;
    cfg->setState(&(*cfgState)(0));
    tempVel = *cfg->vel;
    tempAcc = *cfg->acc;
    cfg->differentialMove(*cfg->vel, stepsize/2.0);
    simTime += stepsize/2.0;
    simStep(stepsize/2.0, v2);

    //
    // compute error 
    //
    double ratio, error = abs(v2-v1);

    if (error > 1e-9) ratio = sqrt(maxError/error);
    else ratio = 4;

    lastStepsize = stepsize;
    stepsize *= ratio;
    if (stepsize > maxDt) stepsize = maxDt;
    else if (stepsize < 0.0001) stepsize = 0.0001;
    else if (isnan(stepsize)) return actualDt;

    //
    // now, do dynamic simulation, using commands computed earlier
    //
    double dynDt;

    cfg->setState(&(*cfgState)(0));
    *(cfg->accCmd) = tempAcc;
    
    dynDt = solver->adaptiveStep(stepsize/2.0);
    simStep(stepsize, v1, 0);
    *(cfg->accCmd) = acc;
    dynDt += solver->adaptiveStep(stepsize/2.0);

    currentTime += dynDt;
    actualDt += dynDt;

    cnt++;
    if (checkProgress() && mode == FIND_MECH_POSE) { 
      if (verboseLevel >= SO_INFO) {
	logPrintf("----------------------reached first point\n");
      }
      break;
    }
  }

  return actualDt;
}

void simController::computeConstantCommand(vector &startJoints, 
					   vector &endJoints, 
					   vector &jointCmd,
					   vector &baseCmd,
					   double *goalState, int &nsteps,
					   double dt) {
  double transTime, rotTime, time;
  baseModule *base = cfg->getBase();

  if (cfg->getMotionMode() != configuration::CHAINS_ONLY) {
    cfg->setMotionMode(configuration::CHAINS_ONLY);
  }

  base->cost = 1.0;
  base->computeConstantCommand(baseCmd, goalState); 

  if (base->isPlanar()) {
    transTime = sqrt(sq(baseCmd(0)) + sq(baseCmd(1)))/travelVel;
    rotTime = baseCmd(2)/travelVel;
  } else {
    triple x(baseCmd(0), baseCmd(1), baseCmd(2));
    triple omega(baseCmd(3), baseCmd(4), baseCmd(5));
    transTime = abs(x)/travelVel;
    rotTime = abs(omega)/travelVel;
  }

  if (transTime > rotTime) time = transTime;
  else time = rotTime;
  
  nsteps = time/dt;
  
  // compute step commands
  baseCmd /= nsteps;
  jointCmd = (endJoints - startJoints)/nsteps;
  
  currentTime += dt;
}

int simController::moveToState(vector &baseCmd, vector &jointCmds, 
			       int &nsteps, double dt) {
  if (nsteps <= 0) return 1;

  nsteps--;
  cfg->differentialMove(jointCmds, dt);
  cfg->getBase()->differentialMove(baseCmd, dt);

  vector acc(jointCmds.size());
  vector vel(jointCmds);
  vel /= dt;
  acc = 0;
  cfg->setJointRates(vel, acc);
  currentTime += dt;
  
  return 0;
}

int simController::moveToState(ptrList *cmds, vector &jointCmds, 
			       double &actualDt) {
  if (cmds->n <= 0) return 1;
  if (cfg->getMotionMode() != configuration::CHAINS_ONLY) {
    cfg->setMotionMode(configuration::CHAINS_ONLY);
  }

  int whichCmd = (int) cmds->list[cmds->n-1];
  baseModule *base = (baseModule *)cfg->base;
  base->executeCommand(whichCmd);

  cmds->n--;

  actualDt = base->getCommandDistance()/travelVel;
  cfg->differentialMove(jointCmds, actualDt);

  vector acc(jointCmds.size());
  vector vel(jointCmds);
  vel /= actualDt;
  acc = 0;
  cfg->setJointRates(vel, acc);

  return 0;
}

void simController::composeProjectionMatrix() {
  int i, j, k;
  int offset;
  endPointRec *endPt;
  int size = 6*cfg->numEndPoints();

  if (!dirP) {
    dirP = new matrix(size, size);
  }

  bzero(dirP->elem(), size*size*sizeof(double));

  offset = 0;

  for (i = 0; i < cfg->numEndPoints(); i++) {
    endPt = cfg->getEndPoint(i);

    if (endPt->p && endPt->p->P) {

      // copy matrix from path

      for (j = 0; j < 6; j++) {
	for (k = 0; k < 6; k++) {
	  (*dirP)(offset+j, offset+k) = (*endPt->p->P)(j, k);
	}
      }
    } else {

      // no projection matrix, or no path, so just use identity matrix

      for (j = 0; j < 6; j++) {
	for (k = 0; k < 6; k++) {
	  (*dirP)(offset+j, offset+k) = (j == k) ? 1 : 0;
	}
      }
    }
    
    offset += 6;
  }
}
