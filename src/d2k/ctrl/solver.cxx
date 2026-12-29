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
//   $Id: solver.cxx,v 1.21 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: solver.cxx,v $
//   Revision 1.21  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.20  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop
#include <dynoSolver.h>
#include <locomotion.h>

DEFINE_CLASS_ID(dynoSolver);
DEFINE_CLASS_ID(euler);
DEFINE_CLASS_ID(midpoint);
DEFINE_CLASS_ID(rungeKutta4);

#define USE_LINK_CENTERS 1
#define DISTANCE_ERROR 1

int USE_OLD_DERIV = 1;

//////////////////////////////////////////////////////////////////////
//
//  static helper functions
//
//////////////////////////////////////////////////////////////////////

#if DISTANCE_ERROR
static void getBodyVector(configuration *cfg, vector &errorVec) {
  int i, j = 0;

#if USE_LINK_CENTERS
  errorVec.resize(3 * (cfg->numEndPoints() + cfg->mech->numLinks()));
#else
  errorVec.resize(3 * cfg->numEndPoints());
#endif

  for (i = 0; i < cfg->numEndPoints(); i++) {
    endPointRec *endPt = cfg->getEndPoint(i);
    if (IS_OF_TYPE(endPt->tool, wheelModule, 1)) {
      wheelModule *wm = (wheelModule *)(endPt->tool);
      wm->computeWheelTransforms();
      triple temp = wm->wheelToWorld * triple(wm->radius, 0, 0);
      errorVec(j++) = temp(0);
      errorVec(j++) = temp(1);
      errorVec(j++) = temp(2);
    } else {
      errorVec(j++) = endPt->xworld(0);
      errorVec(j++) = endPt->xworld(1);
      errorVec(j++) = endPt->xworld(2);
    }
  }
#if USE_LINK_CENTERS
  for (i = 0; i < cfg->mech->links->n; i++) {
    link *l = cfg->mech->getLink(i);
    errorVec(j++) = l->x(0);
    errorVec(j++) = l->x(1);
    errorVec(j++) = l->x(2);
  }
#endif
}

static double computeError(configuration *cfg, vector &errorVec1,
                           vector &errorVec2) {
  int j;
  double error = 0;

  for (j = 0; j < errorVec1.size(); j += 3) {
    triple t(errorVec1(j) - errorVec2(j), errorVec1(j + 1) - errorVec2(j + 1),
             errorVec1(j + 2) - errorVec2(j + 2));
    double temp = abs(t);
    if (temp > error) error = temp;
  }
  return error;
}

#else

static void getBodyVector(configuration *cfg, vector &errorVec) {
  int i;
  errorVec.resize(cfg->mech->numLinks());

  for (i = 0; i < cfg->mech->links->n; i++) {
    link *l = cfg->mech->getLink(i);
    errorVec(i) = 0.5 * l->mass * (l->v * l->v);
    errorVec(i) += 0.5 * (l->omega * (l->I * l->omega));
  }
  PRINT_VECTOR(errorVec);
}

static double computeError(configuration *cfg, vector errorVec1,
                           vector errorVec2) {
  double error = 0;

  for (int i = 0; i < errorVec1.size(); i++) {
    double e = fabs(errorVec2(i) - errorVec1(i)) / errorVec2(i);
    e = (1 + e) * (1 + e) - 1;
    if (e > 1) e = 1;
    if (e > error) error = e;
  }
  logPrintf("error: %g\n", error);
  return error;
}

#endif

//////////////////////////////////////////////////////////////////////
//
// dynoSolver methods
//
//////////////////////////////////////////////////////////////////////
int dynoSolver::simInit(d2kSimulator *ev) {
  if (controllerLabel) {
    ctrl = (controller *)(sim->getComponentByLabel(controllerLabel));
    if (!ctrl) {
      if (verboseLevel >= SO_ERRORS) {
        logError("dynoSolver::simInit");
        logPrintf("  couldn't find d2kComponent named %s\n", controllerLabel);
      }
      return 0;
    }
  }
  return 1;
}

int dynoSolver::init(ptrList *Cfgs) {
  cfg = Cfg;
  if (!stateSize || stateSize != cfg->stateSize) {
    if (stateSize) {
      delete newState;
      delete stateDot;
      delete origState;
      delete tempState;
    }
    stateSize = cfg->stateSize;
    newState = new vector(stateSize * 2);
    stateDot = new vector(stateSize * 2);
    origState = new vector(stateSize * 2);
    tempState = new vector(stateSize * 2);
  }

  lastDt = maxDt / 10.0;
  lastControllerUpdate = -1;
  currentTime = 0;
  numDynamicSteps = 0;
  numTotalSteps = 0;
  numControllerCmds = 0;
  madeProgress = 2;

  return 1;
}

int dynoSolver::cleanup(void) {
  if (stateSize) {
    delete newState;
    delete stateDot;
    delete origState;
    delete tempState;

    newState = stateDot = origState = tempState = NULL;
  }

  stateSize = 0;
  if (verboseLevel >= SO_INFO) {
    logPrintf("numDynamicSteps: %d\n", numDynamicSteps);
  }

  return 1;
}

int dynoSolver::readParams(paramParser *p) {
  int retval = 1;

  retval &= p->GET_DOUBLE(maxDt);
  retval &= p->GET_DOUBLE(tol);
  p->QGET_INT(useDynamics);
  p->QGET_DOUBLE(minDt);
  p->QGET_INT(USE_OLD_DERIV);
  const char *ctrlLabel;
  if (p->getString("controllerLabel", ctrlLabel, 1)) {
    controllerLabel = copyString(ctrlLabel);
  }

  lastDt = maxDt / 10;
  maxSteps = 100;
  retval &= p->GET_INT(maxSteps);
  p->QGET_INT(verboseLevel);

  return retval;
}

void dynoSolver::setController(controller *Ctrl) {
  if (controllerState) {
    delete controllerState;
    controllerState = NULL;
  }

  ctrl = Ctrl;

  if (ctrl->requiresState()) {
    controllerState = ctrl->allocState();
  }
}

//////////////////////////////////////////////////////////////////////
//
// int dynoSolver::getControllerCommand(double dt)
//
//////////////////////////////////////////////////////////////////////
int dynoSolver::getControllerCommand(double dt) {
  computeAcc = 0;

  if (useDynamics) {
    ////////////////////////////////////////
    // dynamic simulation
    ////////////////////////////////////////

    if (ctrl) {
      computeAcc = ctrl->computeTorqueCommand(currentTime, dt);
      lastControllerUpdate = currentTime;
      // logPrintf("c: %g 1.5\n", currentTime);
      numControllerCmds++;
    } else {
      // no controller; zero the torque vector
      *(cfg->T) = 0;
      computeAcc = 1;
    }
  } else {
    ////////////////////////////////////////
    // kinematic simulation
    ////////////////////////////////////////
    if (!ctrl) {
      if (verboseLevel >= SO_ERRORS) {
        logError("dynoSolver::getControllerCommand");
        logPrintf("  no controller specified for %s %s, but using\n",
                  className(), label);
        logPrintf("  kinematic simulation.\n");
        return 0;
      }
    }

    // get velocity & acceleration cmds from controller
    ctrl->computeAccelerationCommand(currentTime, dt);
    lastControllerUpdate = currentTime;
    // logPrintf("c: %g 1.5\n", currentTime);
    numControllerCmds++;
  }
  computeCommand = 0;
  return 1;
}

int dynoSolver::setState(vector &NewState, int &violated) {
  violated = 0;

  cfg->setState(NewState.elem());

  if (ev) {
    if (!sim->updateComponents(violated)) {
      logError("dynoSolver::updateState");
      logPrintf("  d2kSimulator::updateComponents failed.\n");
      return 0;
    }
    if (violated < 0 && !ignoreViolations) return 1;
  }

  if (!cfg->updateComponents(violated)) {
    logError("dynoSolver::updateState");
    logPrintf("  configuration::updateComponents failed.\n");
    return 0;
  }
  if (violated < 0 && !ignoreViolations) return 1;

  if (useDynamics) {
    cfg->computeDynamics();  // no effect if already updated
    cfg->useLimits = 0;
  }

  if (violated == 0) {
    violated = cfg->checkViolations();
  }

  if (ignoreViolations) {
    // if we're ignoring violations, check to see if this state is ok;
    // if so, start checking violations again.
    if (violated)
      ignoreViolations = 0;
    else
      violated = 0;
  }

  return 1;
}

int findNaNs(vector &v) {
  int i;

  for (i = 0; i < v.size(); i++) {
    if (v(i) != v(i)) {
      return 1;
    }
  }
  return 0;
}

int fixNaNs(vector &v) {
  int i;

  for (i = 0; i < v.size(); i++) {
    if (v(i) != v(i)) {
      v(i) = 0;
    }
  }
}

//////////////////////////////////////////////////////////////////////
//
//  void solver::computeDerivative(double *deriv) - computes
//    configuration's state derivative based on commands from
//    controller, and puts into deriv
//
//////////////////////////////////////////////////////////////////////
int dynoSolver::computeDerivative(double *state, double *deriv, double dt,
                                  int &restart) {
  restart = 0;

  if (computeCommand) {
    if (!getControllerCommand(dt)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("dynoSolver::computeDerivative");
        logPrintf("dynoSolver::getControllerCommand() failed\n");
        return 0;
      }
    }
  } else
    computeAcc = 1;

  if (useDynamics) {
    ////////////////////////////////////////
    // dynamic simulation
    ////////////////////////////////////////
    if (ctrl && findNaNs(ctrl->Tcmd)) {
      logError("dynoSolver::computeDerivative");
      logPrintf("  detected NaN in %s's torque command\n",
                ctrl->label ? ctrl->label : ctrl->className());
      PRINT_VECTOR(ctrl->Tcmd);
      fixNaNs(ctrl->Tcmd);
      computeAcc = 1;
    }
    if ((ctrl && cfg->limitTorques(ctrl->Tcmd)) || computeAcc) {
      // need to compute acceleration from applied torques
      vector *p = cfg->T;
      if (ctrl) p = &ctrl->Tcmd;
      if (!cfg->computeAccelerationFromTorque(*p, state, deriv, restart)) {
        if (verboseLevel >= SO_ERRORS) {
          logError("dynoSolver::computeDerivative");
          logPrintf("configuration::computeAccelerationFromTorque() failed\n");
          return 0;
        }
      }
      numDynamicSteps++;
    } else {
      // torques will yield desired acceleration, so don't need
      // to use the dynamic equations to compute torque
      if (ctrl) {
        cfg->setAccelerationFromCmd(ctrl->accCmd, deriv);
      }
    }
  } else {
    ////////////////////////////////////////
    // kinematic simulation
    ////////////////////////////////////////

    cfg->setAccelerationFromCmd(ctrl->accCmd, deriv);
#if 0
    // compose vel & acc into deriv
    bcopy(&(*cfg->vel)(0), deriv, cfg->stateSize*sizeof(double));
    bcopy(&ctrl->accCmd(0), deriv+stateSize, cfg->stateSize*sizeof(double));

    // set cfg's acc
    *cfg->acc = ctrl->accCmd;
#endif
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// double dynoSolver::findLegalTimeStep(double bigDt, int violated) -
//   tries to find a time step that doesn't violate any constraints or
//   cause sign changes in velocities
//
//////////////////////////////////////////////////////////////////////
double dynoSolver::findLegalTimeStep(double bigDt, int &violated) {
  double smallDt = minDt;
  double tempDt;
  int restart;

  tempDt = (smallDt + bigDt) / 2;
  do {
    tempDt = (smallDt + bigDt) / 2;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("findLegal: %.4f [%.4f %.4f]\n", tempDt, smallDt, bigDt);
    }

    if (!useOldDeriv)
      setState(*origState, violated);
    else
      violated = 0;
    if (violated < 0) {
      // original state has state violations; ignore violations until
      // there aren't any
      ignoreViolations = 1;

      if (verboseLevel >= SO_DEBUG) {
        logPrintf("findLegal: starting state has violations; bailing\n");
      }

      // setState(*newState, violated);
      // return bigDt;
      stepForward(tempDt, restart, violated);
      return tempDt;
    }

    if (computeCommand && ctrl->commandUsesDt()) {
      // we're computing a command this time step, and the controller
      // needs to know dt to compute the command.  thus, we can't
      // use old derivative information, which will change with the
      // command
      useOldDeriv = 0;
    }

    stepForward(tempDt, restart, violated);

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  tempDt after stepForward = %.4f\n", tempDt);
    }

    if (violated == 0) {
      // right on the edge; stop here
      if (verboseLevel >= SO_INFO) {
        logPrintf("--Legal dt: %.4f\n", tempDt);
      }
      return tempDt;
    }

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  violated = %d\n", violated);
    }
    if (restart) {
      // an impulse was required; thus, at least one constraint was
      // active or on the edge, and tempDt is an upper bound. So, assign
      // it to bigDt
      if (tempDt / bigDt < 0.9) {
        // stepForward did actually stop early
        bigDt = tempDt;

        if (verboseLevel >= SO_DEBUG) {
          logPrintf("  [restart] bigDt <-- %.4f\n", tempDt);
        }
        continue;
      }
    }
    if (violated == 1) {
      // need to increase time step
      smallDt = tempDt;
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("  [1] smallDt <-- %.4f\n", smallDt);
      }
    } else {
      // violated == -1; need to decrease time step
      bigDt = tempDt;
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("  [-1] bigDt <-- %.4f\n", bigDt);
      }
    }
  } while (bigDt - smallDt > minDt);
  if (verboseLevel >= SO_INFO) {
    logPrintf("--Legal dt: %.4f  [end of loop]\n", tempDt);
  }
  return tempDt;
}

//////////////////////////////////////////////////////////////////////
//
// double dynoSolver::adaptiveStep(double dt)
//   tries to step forward by dt, using adaptive stepsizing. returns
//   the actual time.
//
//////////////////////////////////////////////////////////////////////
double dynoSolver::adaptiveStep(double dt) {
  double elapsed = 0;
  double ratio, error, smallDt;
  int i;
  int totalSteps = 0;
  int currentProgress = 0;
  double ctrlMaxDt;
  double tr;   // remaining time
  double tcr;  // remaining time til next controller update req'd
  int restart, measureError;
  vector *vtemp;
  int violated = 0;
  int origViolated = 0;

  if (lastControllerUpdate < 0) computeCommand = 1;

  currentProgress = ctrl ? 0 : 1;

  origViolated = cfg->checkViolations();

  while (elapsed < dt && totalSteps < maxSteps) {
    simTime = currentTime;
    measureError = 1;
    restart = 0;

    tr = dt - elapsed;

    ////////////////////////////////////////
    // compute the time step
    ////////////////////////////////////////
    smallDt = lastDt / 2;
    if (smallDt > maxDt) smallDt = maxDt;
    if (2 * smallDt > tr) {
      if (totalSteps > 0) return elapsed;
      smallDt = 1.00001 * tr / 2;
    }

    useOldDeriv = 0;
    cfg->getState(&(*origState)(0));
    if (verboseLevel >= SO_ULTRASPEW) {
      logPrintf("T: %g\n", currentTime);
      logPrintf("origState %g: ", currentTime);
      printVector(*origState, 6);
      logPrintf("\n");
    }

    computeCommand = 0;
    if (ctrl) {
      ctrlMaxDt = ctrl->maxDt();
      tcr = ctrlMaxDt - (currentTime - lastControllerUpdate);
      if (smallDt > ctrlMaxDt) smallDt = ctrlMaxDt;
      if (ctrl->updateEveryStep() || smallDt > tcr) computeCommand = 1;
    }
    lastDt = smallDt * 2;

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("T: %.5f  dt: %.5f\n", currentTime, lastDt);
    }
    /////////////////////////////////////////////////
    //
    // take one large step
    //
    /////////////////////////////////////////////////
    if (!stepForward(lastDt, restart, violated)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("dynoSolver::adapativeStep");
        logPrintf("%s::stepForward(%g) returned 0.\n", className(), lastDt);
        break;
      }
    }

    useOldDeriv = USE_OLD_DERIV;

    if (restart || violated < 0) {
      // there was a discontinuity (e.g. an impulse was applied),
      // so don't use this step for computing error
      measureError = 0;
      // also restore lastDt to previous value
      lastDt = smallDt * 2;
      useOldDeriv = 0;
      if (verboseLevel >= SO_INFO) logPrintf("--restart--\n");
    } else
      getBodyVector(cfg, errorVec1);

    if (verboseLevel >= SO_ULTRASPEW) logPrintf("  small step\n");
    if (verboseLevel >= SO_ULTRASPEW) PRINT_VECTOR(*newState);

    ///////////////////////////////////////////////
    //
    // take one small step from same initial state
    //
    ///////////////////////////////////////////////

    if (computeCommand && ctrl->commandUsesDt()) {
      // we're computing a command this time step, and the controller
      // needs to know dt to compute the command.  thus, we can't
      // use old derivative information, which will change with the
      // command
      useOldDeriv = 0;
    }

    if (!useOldDeriv || restart) {
      setState(*origState, violated);
      origViolated = violated;
    }
    stepForward(smallDt, restart, violated);

    if (violated < 0) {
      // some constraints have been violated by this step,
      // zero-crossings that need to be found.
      useOldDeriv = restart ? 0 : USE_OLD_DERIV;
      violated = origViolated;
      smallDt = findLegalTimeStep(smallDt, violated);
      currentTime += smallDt;
      elapsed += smallDt;
      smallDt = lastDt / 2;
      measureError = 0;
    } else {
      currentTime += smallDt;
      elapsed += smallDt;
    }

    useOldDeriv = 0;
    origViolated = violated;

    if (ctrl) currentProgress += ctrl->madeProgress(currentTime);
    if (restart) measureError = 0;
    if (useDynamics) {
      cfg->saveConstraintForces();
    }

    if (verboseLevel >= SO_ULTRASPEW) PRINT_VECTOR(*newState);
    ////////////////////////////////////////
    // see if a new command is needed
    ////////////////////////////////////////
    if (ctrl) {
      tcr = ctrlMaxDt - (currentTime - lastControllerUpdate);
      if (smallDt > ctrlMaxDt) smallDt = ctrlMaxDt;
      if (ctrl->updateEveryStep() || smallDt > tcr)
        computeCommand = 1;
      else
        computeCommand = 0;
    }

    ///////////////////////////////////////////
    //
    // take another small step from same state;
    // we need to check for violations this time
    //
    ///////////////////////////////////////////

    // swap newState & origState, since stepForward() left
    // new state in newState
    vtemp = origState;
    origState = newState;
    newState = vtemp;

    // logPrintf("t: %g 1\n", currentTime);
    stepForward(smallDt, restart, violated);

    if (violated < 0) {
      useOldDeriv = restart ? 0 : USE_OLD_DERIV;
      violated = origViolated;
      smallDt = findLegalTimeStep(smallDt, violated);
      measureError = 0;
    }

    ////////////////////////////////////////
    // estimate error
    ////////////////////////////////////////

    if (restart) {
      measureError = 0;
      if (verboseLevel >= SO_DEBUG) logPrintf("--restart--\n");
    } else
      getBodyVector(cfg, errorVec2);
    if (verboseLevel >= SO_ULTRASPEW) PRINT_VECTOR(*newState);

    currentTime += smallDt;
    elapsed += smallDt;

  updateStatus:
    if (useDynamics) cfg->saveConstraintForces();
    if (ctrl) currentProgress += ctrl->madeProgress(currentTime);

    if (measureError) {
      error = computeError(cfg, errorVec1, errorVec2);
      if (error < tol * 0.001) error = tol * 0.001;
      error = error / (pow(2, order()) - 1);

      ////////////////////////////////////////
      // compute new stepsize
      ////////////////////////////////////////
      ratio = tol / error;
      if (error <= tol) {
        ratio = 0.9 * pow(ratio, 1.0 / (order()));
      } else {
        ratio = 0.9 * pow(ratio, 1.0 / (order() + 1));
      }

      lastDt *= ratio;
    }
    totalSteps++;
    numTotalSteps++;
  }

  if (currentProgress) {
    madeProgress = 2;
  } else {
    madeProgress--;
  }

  return elapsed;
}

//////////////////////////////////////////////////////////////////////
//
// derived class methods
//
//////////////////////////////////////////////////////////////////////

// assumes that origState contains current state
int euler::stepForward(double &dt, int &restart, int &violated) {
  restart = 0;
  *newState = *origState;
  if (!computeDerivative(newState->elem(), stateDot->elem(), dt, restart))
    return 0;

  *newState += *stateDot * dt;

  setState(*newState, violated);
  return 1;
}

// assumes that origState contains current state
int midpoint::stepForward(double &dt, int &restart, int &violated) {
  restart = 0;
  double dtHalf = dt * 0.5;

  *newState = *origState;

  if (!computeDerivative(newState->elem(), stateDot->elem(), dt, restart))
    return 0;

  *newState += *stateDot * dtHalf;
  setState(*newState, violated);

  if (restart) {
    dt = dtHalf;
    return 1;
  }

  *newState = *origState;
  if (!computeDerivative(newState->elem(), stateDot->elem(), dt, restart))
    return 0;

  *newState += *stateDot * dt;

  setState(*newState, violated);
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// Runge Kutta 4 methods
//
//////////////////////////////////////////////////////////////////////

int rungeKutta4::init(ptrList *Cfgs) {
  int retval = 1;

  retval = dynoSolver::init(Cfgs);

  k1.resize(stateSize * 2);
  k2.resize(stateSize * 2);
  k3.resize(stateSize * 2);
  k4.resize(stateSize * 2);
  k1save.resize(stateSize * 2);

  return retval;
}

static int cnt = 0;

// assumes that origState contains current state
int rungeKutta4::stepForward(double &dt, int &restart, int &violated) {
  restart = 0;

  ////////////////////////////////////////
  // compute derivative at start state
  ////////////////////////////////////////
  *newState = *origState;

  if (useOldDeriv) {
    k1 = k1save;
  } else {
    if (!computeDerivative(newState->elem(), k1.elem(), dt, restart)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("rungeKutta4::stepForward");
        logPrintf("  computeDerivative failed\n");
      }
      return 0;
    }
    k1save = k1;
  }

  // integrate k1
  k1 *= dt * 0.5;
  *newState += k1;
  if (!setState(*newState, violated)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rungeKutta4::stepForward");
      logPrintf("  setState failed\n");
    }
    return 0;
  }

  if (restart || violated < 0) {
    dt *= 0.5;
    return 1;
  }
  //////////////////////////////////////////
  // compute derivative from this new state
  //////////////////////////////////////////
  if (!computeDerivative(newState->elem(), k2.elem(), dt, restart)) return 0;

  // update state
  k2 *= dt * 0.5;  // note: factor of 0.5 here
  if (restart) {
    // update the current state and return
    *newState += k2;
    if (!setState(*newState, violated)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("rungeKutta4::stepForward");
        logPrintf("  setState failed\n");
      }
      return 0;
    }
    return 1;
  }

  // integrate from original state w/ k2; we're now dt*0.5 after starting
  *newState = *origState;
  *newState += k2;
  if (!setState(*newState, violated)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rungeKutta4::stepForward");
      logPrintf("  setState failed\n");
    }
    return 0;
  }

  if (violated < 0) return 1;

  //////////////////////////////////////////
  // compute derivative from this new state
  //////////////////////////////////////////
  if (!computeDerivative(newState->elem(), k3.elem(), dt, restart)) return 0;

  // update state
  k3 *= dt;
  if (restart) {
    // halve this step and update state before returning; we've moved
    // dt/2 along k2, and dt/2 along k3, so total elapsed is dt
    k3 *= 0.5;
    *newState += k3;
    if (!setState(*newState, violated)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("rungeKutta4::stepForward");
        logPrintf("  setState failed\n");
      }
      return 0;
    }
    return 1;
  }

  // integrate from original state w/ k3
  *newState = *origState;
  *newState += k3;
  if (!setState(*newState, violated)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rungeKutta4::stepForward");
      logPrintf("  setState failed\n");
    }
    return 0;
  }

  // violated = 0;

  if (violated < 0) return 1;

  //////////////////////////////////////////
  // compute derivative from new state
  //////////////////////////////////////////
  if (!computeDerivative(newState->elem(), k4.elem(), dt, restart)) return 0;

  k4 *= dt;
  if (restart) {
    // update the state with newState to fix the state for any impulses,
    // and return now
    // k4 *= 0.5;
    // *newState += k4;
    // dt *= 1.5;  // took step of length dt along k3, step of dt/2 along k4
    if (!setState(*newState, violated)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("rungeKutta4::stepForward");
        logPrintf("  setState failed\n");
      }
      return 0;
    }
    return 1;
  }

  // NOTE: i did some funkiness here, since k1 and k2 include a factor of 0.5
  // already.  normally, it's k1 + k2*2 + k3*2 + k4
  // *stateDot = (k1*2 + k2*4 + k3*2 + k4) * (1.0/6.0);
  k1 *= 2;
  k2 *= 4;
  k3 *= 2;
  *stateDot = k1;
  *stateDot += k2;
  *stateDot += k3;
  *stateDot += k4;
  *stateDot *= 1.0 / 6.0;

  // update state
  *newState = *origState;
  *newState += *stateDot;

  if (!setState(*newState, violated)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rungeKutta4::stepForward");
      logPrintf("  setState failed\n");
    }
    return 0;
  }

  return 1;
}
