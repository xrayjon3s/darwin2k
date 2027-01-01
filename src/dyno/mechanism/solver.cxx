//////////////////////////////////////////////////////////////////////
//
// Dyno - dynamic simulation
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
//   $Id: solver.cxx,v 1.32 2003/02/12 01:04:46 xrayjones Exp $
//
// Change history:
//   $Log: solver.cxx,v $
//   Revision 1.32  2003/02/12 01:04:46  xrayjones
//   Added dependent include files
//
//   Revision 1.31  2002/02/11 05:56:37  xrayjones
//   Working on Featherstone stuff
//
//   Revision 1.30  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop
#include <dynoSolver.h>

DEFINE_CLASS_ID(dynoSolver);
DEFINE_CLASS_ID(euler);
DEFINE_CLASS_ID(midpoint);
DEFINE_CLASS_ID(rungeKutta4);

thread_local int USE_OLD_DERIV = 1;
thread_local int USE_VEL_ERROR = 0;

//////////////////////////////////////////////////////////////////////
//
//  static helper functions
//
//////////////////////////////////////////////////////////////////////

static void getBodyVector(dynamicSystem *ds, vector &errorVec) {
  int i, k, j = 0;

  if (errorVec.size() <= 0) {
    // first time; need to compute size
    int vectorSize = 0;

    for (i = 0; i < ds->numMechs(); i++) {
      mechanism *mech = ds->getMech(i);
      vectorSize += 3 * mech->numLinks();
    }
    errorVec.resize(vectorSize);
  }

  for (i = 0; i < ds->numMechs(); i++) {
    mechanism *mech = ds->getMech(i);

    for (k = 0; k < mech->numLinks(); k++) {
      link *l = mech->getLink(k);
      if (USE_VEL_ERROR) {
        errorVec(j++) = l->v(0);
        errorVec(j++) = l->v(1);
        errorVec(j++) = l->v(2);
      } else {
        errorVec(j++) = l->x(0);
        errorVec(j++) = l->x(1);
        errorVec(j++) = l->x(2);
      }
    }
  }
}

static double computeError(vector &errorVec1, vector &errorVec2) {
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

//////////////////////////////////////////////////////////////////////
//
// dynoSolver methods
//
//////////////////////////////////////////////////////////////////////

dynoSolver::dynoSolver(void) {
  currentTime = 0;
  stateSize = 0;
  tol = 1e-5;
  maxSteps = 20;
  maxDt = 0.03;
  lastDt = 0.003;
  minDt = 1e-5;
  useDynamics = 0;
  newState = &state1;
  origState = &state2;
  currentTime = 0;
  numDynamicSteps = 0;
  numTotalSteps = 0;
  ignoreViolations = 0;
  useOldDeriv = 0;
  ds = NULL;
  nextTimerUpdate = -1;
  lastMeasuredDt = -1;
  failed = 0;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoSolver::init(dynamicSystem *ds)
//
//////////////////////////////////////////////////////////////////////
int dynoSolver::init(dynamicSystem *DS) {
  ds = DS;
  updateStateSize();

  lastDt = maxDt / 10.0;
  nextTimerUpdate = -1;
  currentTime = 0;
  numDynamicSteps = 0;
  numTotalSteps = 0;

  newState = &state1;
  origState = &state2;

  return 1;
}

int dynoSolver::cleanup(void) {
  if (verboseLevel >= SO_INFO) {
    logPrintf("numDynamicSteps: %d\n", numDynamicSteps);
  }

  return 1;
}

int dynoSolver::readParams(paramParser *p) {
  p->QGET_QUANTITY(maxDt, "s");
  p->QGET_DOUBLE(tol);
  p->QGET_QUANTITY(minDt, "s");
  p->QGET_INT(USE_OLD_DERIV);
  p->QGET_INT(USE_VEL_ERROR);

  lastDt = maxDt / 10;
  maxSteps = 100;
  p->QGET_INT(maxSteps);
  p->QGET_INT(verboseLevel);

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoSolver::updateStateSize(void)
//
//////////////////////////////////////////////////////////////////////
int dynoSolver::updateStateSize(void) {
  if (ds->stateSize >= 0 && ds->stateSize != stateSize) {
    stateSize = ds->stateSize;

    state1.resize(stateSize);
    state2.resize(stateSize);
    stateDot.resize(stateSize);
    state1 = 0;
    state2 = 0;
    stateDot = 0;
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoSolver::setState(vector &NewState, int &violated)
//
//////////////////////////////////////////////////////////////////////
int dynoSolver::setState(vector &NewState, int &violated, int saveSignState) {
  violated = 0;

  if (saveSignState == -1) {
    ds->saveSignState();
  }
  ds->setState(NewState.elem());

  if (saveSignState == 1) {
    ds->saveSignState();
  }

  if (verboseLevel >= SO_ULTRASPEW) {
    logPrintf("dynoSolver: setting state:\n");
    PRINT_VECTOR(NewState);
  }

  // in ds->updateComponents, we'll only short-circuit if we're not
  // ignoring violations.
  if (!ds->updateComponents(currentTime, violated, ignoreViolations ? 0 : 1)) {
    logError("dynoSolver::updateState");
    logPrintf("  dynamicSystem::updateComponents failed.\n");
    return 0;
  }
  if (violated < 0 && !ignoreViolations) return 1;

  if (violated != -1) {
    violated = ds->checkViolations();
  }

  if (ignoreViolations) {
    // if we're ignoring violations, check to see if this state is ok;
    // if so, start checking violations again.
    if (violated >= 0)
      ignoreViolations = 0;
    else
      violated = 0;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  void solver::computeDerivative(double *deriv) - computes
//    dynamicSystem's state derivative based on commands from
//    controller, and puts into deriv
//
//////////////////////////////////////////////////////////////////////
int dynoSolver::computeDerivative(vector &state, vector &deriv, double dt,
                                  int &restart) {
  restart = 0;
  computeAcc = 1;

  if (ds->useDynamics()) {
    ////////////////////////////////////////
    // dynamic simulation
    ////////////////////////////////////////
    computeAcc |= ds->needAccComputed;

    if (computeAcc) {
      // need to compute acceleration from applied torques
      if (!ds->computeAccelerationFromTorque(state.elem(), deriv.elem(),
                                             restart)) {
        if (verboseLevel >= SO_ERRORS) {
          logError("dynoSolver::computeDerivative");
          logPrintf("dynamicSystem::computeAccelerationFromTorque() failed\n");
        }
        return 0;
      }
      numDynamicSteps++;
    } else {
      // torques will yield desired acceleration, so don't need
      // to use the dynamic equations to compute torque
      ds->setAccelerationFromCommand(deriv.elem());
    }
  } else {
    ////////////////////////////////////////
    // kinematic simulation
    ////////////////////////////////////////

    ds->setAccelerationFromCommand(deriv.elem());
  }
  if (verboseLevel >= SO_DEBUG) {
    LPRINT_VECTOR(state);
    LPRINT_VECTOR(deriv);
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
  double lastGood = -1;
  int restart;

  tempDt = (smallDt + bigDt) / 2;
  stateDot = *newState;
  stateDot -= *origState;
  stateDot /= bigDt;

  do {
    tempDt = (smallDt + bigDt) / 2;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("findLegal: %.4f [%.4f %.4f]\n", tempDt, smallDt, bigDt);
    }

    setState(*origState, violated, 1);

    if (violated < 0) {
      // original state has state violations; ignore violations until
      // there aren't any
      ignoreViolations = 1;

      if (verboseLevel >= SO_DEBUG) {
        logPrintf("findLegal: starting state has violations; bailing\n");
      }

      bigDt = lastDt / 2;
      if (!stepForward(bigDt, restart, violated)) {
        failed = 1;
      }
      return bigDt;  // was tempDt
    }

    if (useOldDeriv) {
      //*newState = *origState + stateDot*tempDt;
      *newState = stateDot;
      *newState *= tempDt;
      *newState += *origState;
      setState(*newState, violated, -1);
    } else {
      if (!stepForward(tempDt, restart, violated)) {
        failed = 1;
      }
      if (!restart) useOldDeriv = 1;
    }

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  findLegal: tempDt after stepForward = %.4f\n", tempDt);
    }

    if (violated == 0) {
      // right on the edge; stop here
      if (verboseLevel >= SO_INFO) {
        logPrintf("** found legal dt: %.4f\n", tempDt);
      }
      return tempDt;
    }

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  findLegal: violated = %d\n", violated);
    }

    if (violated == 1) {
      // need to increase time step
      smallDt = tempDt;

      // also save this timestep, and state if necessary
      lastGood = tempDt;
      if (!useOldDeriv) stateDot = *newState;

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

  if (violated == -1 && lastGood > 0) {
    // if we're giving up and the state is violated, we may as well
    // use the last good time step

    tempDt = lastGood;

    if (useOldDeriv) {
      //*newState = *origState + stateDot*tempDt;
      *newState = stateDot;
      *newState *= tempDt;
      *newState += *origState;
      setState(*newState, violated, -1);
    } else {
      // we saved the state corresponding to lastGood in stateDot,
      // since we weren't using it
      setState(stateDot, violated, -1);
    }
  }

  if (verboseLevel >= SO_INFO) {
    logPrintf("--Legal dt: %.4f  [end of loop]\n", tempDt);
  }
  return tempDt;
}

//////////////////////////////////////////////////////////////////////
//
// double dynoSolver::adaptiveStep(double dt, int *error)
//   tries to step forward by dt, using adaptive stepsizing. returns
//   the actual time.
//
//////////////////////////////////////////////////////////////////////
double dynoSolver::adaptiveStep(double dt, int *foundError) {
  double elapsed = 0;
  double ratio, error = -1, smallDt, saveDt;
  int totalSteps = 0;
  double tr;   // remaining time
  double tcr;  // remaining time til next timer update req'd
  int restart, measureError;
  vector *vtemp;
  int violated = 0;
  int origViolated = 0;
  int takeOneStep = 0;
  // checkTimers = 0 - don't call ds->checkTimers at all
  //             = 1 - take one small step, then call checkTimers
  //             = 2 - take two steps, call checkTimers, and restore lastDt
  //             = 3 - call checkTimers but don't mess with lastDt
  int checkTimers = 0;

  if (foundError) *foundError = 0;

  // Returns whether the state is finite after a step. If not, returns to the
  // state before it. Without this, the time steps would become so small that
  // the simulation doesn't advance any more.
  auto checkState = [&] {
    if (newState->allFinite()) return true;
    if (verboseLevel >= SO_ERRORS) {
      logError("dynoSolver::adaptiveStep");
      logPrintf("  the state isn't finite after a step from t = %g\n",
                currentTime);
    }
    setState(*origState, violated, 1);
    if (foundError) *foundError = dynamicSystem::STEP_STUCK;
    return false;
  };

  if (nextTimerUpdate < 0) {
    ds->checkTimers(currentTime, nextTimerUpdate);
  }

  origViolated = ds->checkViolations();

  while (elapsed < dt && totalSteps < maxSteps) {
    measureError = 1;
    restart = 0;
    takeOneStep = 0;

    tr = dt - elapsed;
    if (tr < minDt && totalSteps > 0) return elapsed;

    // by default, call checkTimers() after taking both steps
    checkTimers = 3;

    ////////////////////////////////////////
    // compute the time step
    ////////////////////////////////////////
    smallDt = lastDt / 2;
    saveDt = lastDt;

    if (smallDt > maxDt) {
      smallDt = maxDt;
      lastDt = 2 * smallDt;
    }
    if (smallDt > tr - minDt) {
      smallDt = tr;
      lastDt = smallDt * 2;
      takeOneStep = 1;
    } else if (lastDt > tr - minDt) {
      lastDt = tr;
      smallDt = lastDt / 2;
    }

    // check timer stuff
    tcr = nextTimerUpdate - currentTime;
    if (tcr > 0 && tcr <= lastDt + minDt) {
      if (tcr < smallDt) {
        // we'll have to call ds->checkTimers() after first step
        checkTimers = 1;
        measureError = 0;
        smallDt = tcr;
      } else {
        // call ds->checkTimers() after second step
        checkTimers = 2;
        smallDt = tcr / 2;
      }
    }
    lastDt = smallDt * 2;

    useOldDeriv = 0;
    ds->getState(origState->elem());

    if (verboseLevel >= SO_INFO) {
      logPrintf("adaptiveStep: t = %.6f  smallDt = %.6f  checkTimers = %d\n",
                currentTime, smallDt, checkTimers);
      // PRINT_VECTOR(*origState);
    }

    if (checkTimers != 1 && !takeOneStep) {
      /////////////////////////////////////////////////
      //
      // take one large step
      //
      /////////////////////////////////////////////////
      const int succeeded = stepForward(lastDt, restart, violated);
      if (!checkState()) break;
      if (!succeeded) {
        if (verboseLevel >= SO_ERRORS) {
          logError("dynoSolver::adaptiveStep");
          logPrintf("%s::stepForward(%g) returned 0.\n", className(), lastDt);
        }
        if (foundError) *foundError = dynamicSystem::STEP_FAILED;
        break;
      }

      useOldDeriv = USE_OLD_DERIV;

      if (restart || violated < 0) {
        // discontinuity or violation; don't use this step for computing error
        measureError = 0;
        // also restore lastDt to previous value
        lastDt = smallDt * 2;
        useOldDeriv = 0;
        if (verboseLevel >= SO_INFO) {
          logPrintf("--restart--: violated = %d  restored lastDt to %.5f\n",
                    violated, lastDt);
        }
      } else {
        getBodyVector(ds, errorVec1);
      }

      setState(*origState, violated, 1);
      origViolated = violated;
    }

    ///////////////////////////////////////////////
    //
    // take one small step from same initial state
    //
    ///////////////////////////////////////////////

    stepForward(smallDt, restart, violated);
    if (!checkState()) break;

    if (violated < 0) {
      if (!ignoreViolations) {
        // must find legal time step
        useOldDeriv = restart ? 0 : USE_OLD_DERIV;
        violated = origViolated;
        smallDt = findLegalTimeStep(smallDt, violated);
      }
      currentTime += smallDt;
      elapsed += smallDt;
      smallDt = lastDt / 2;
      measureError = 0;
    } else {
      currentTime += smallDt;
      elapsed += smallDt;
    }
    if (takeOneStep && checkTimers != 1 && (dt - elapsed) < minDt) {
      return elapsed;
    }

    useOldDeriv = 0;
    origViolated = violated;

    if (restart) {
      measureError = 0;
      smallDt = lastDt / 2;
      if (verboseLevel >= SO_INFO) {
        logPrintf("---restart[1]---- restored smallDt to %.5f\n", smallDt);
      }
    }
    if (ds->useDynamics()) ds->saveConstraintForces();

    if (checkTimers != 1) {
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

      stepForward(smallDt, restart, violated);
      if (!checkState()) break;

      if (violated < 0) {
        if (!ignoreViolations) {
          // need to find legal time step
          useOldDeriv = restart ? 0 : USE_OLD_DERIV;
          violated = origViolated;
          smallDt = findLegalTimeStep(smallDt, violated);
          measureError = 0;
        }
      }

      ////////////////////////////////////////
      // estimate error
      ////////////////////////////////////////

      currentTime += smallDt;
      elapsed += smallDt;

      if (restart) {
        measureError = 0;
        if (verboseLevel >= SO_DEBUG) logPrintf("--restart--\n");
        smallDt = lastDt / 2;
        if (verboseLevel >= SO_INFO) {
          logPrintf("---restart[1]---- restored smallDt to %.5f\n", smallDt);
        }
      } else
        getBodyVector(ds, errorVec2);
    }

  updateStatus:
    if (ds->useDynamics()) ds->saveConstraintForces();

    if (measureError) {
      error = computeError(errorVec1, errorVec2);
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
      lastMeasuredDt = lastDt;
      saveDt = lastDt;
    } else {
      // had an interruption; go ahead and switch back to the
      // last timestep whose error we computed
      if (lastMeasuredDt > 0) {
        lastDt = lastMeasuredDt;
        saveDt = lastMeasuredDt;
      }
    }
    totalSteps++;
    numTotalSteps++;

    if (checkTimers) {
      if (!ds->checkTimers(currentTime, nextTimerUpdate)) {
        logError("dynoSolver::adaptiveStep");
        logPrintf("  dynamicSystem::checkTimers failed\n");
        if (foundError) *foundError = dynamicSystem::STEP_FAILED;
        break;
      }
      lastDt = saveDt;
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("checkTimers: t = %.6f  nextTimer = %.6f  elapsed = %.6f\n",
                  currentTime, nextTimerUpdate, elapsed);
      }
    }
  }

  ds->_currentTime = currentTime;

  if (failed && foundError && !*foundError) {
    *foundError = dynamicSystem::STEP_FAILED;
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
  if (!computeDerivative(*newState, stateDot, dt, restart)) return 0;

  *newState += stateDot * dt;

  setState(*newState, violated, -1);
  return 1;
}

// assumes that origState contains current state
int midpoint::stepForward(double &dt, int &restart, int &violated) {
  restart = 0;
  double dtHalf = dt * 0.5;

  *newState = *origState;

  if (!computeDerivative(*newState, stateDot, dt, restart)) return 0;

  *newState += stateDot * dtHalf;
  setState(*newState, violated, -1);

  if (restart) {
    dt = dtHalf;
    return 1;
  }

  *newState = *origState;
  if (!computeDerivative(*newState, stateDot, dt, restart)) return 0;

  *newState += stateDot * dt;

  setState(*newState, violated, -1);
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// Runge Kutta 4 methods
//
//////////////////////////////////////////////////////////////////////

int rungeKutta4::init(dynamicSystem *Ds) {
  int retval = 1;

  retval = dynoSolver::init(Ds);

  k1.resize(stateSize);
  k2.resize(stateSize);
  k3.resize(stateSize);
  k4.resize(stateSize);
  k1save.resize(stateSize);

  k1 = 0;
  k2 = 0;
  k3 = 0;
  k4 = 0;
  k1save = 0;

  return retval;
}

int rungeKutta4::updateStateSize(void) {
  int retval = 1;

  if (ds->stateSize >= 0 && ds->stateSize != stateSize) {
    retval = dynoSolver::updateStateSize();

    k1.resize(stateSize);
    k2.resize(stateSize);
    k3.resize(stateSize);
    k4.resize(stateSize);
    k1save.resize(stateSize);
  }
  return retval;
}

// assumes that origState contains current state
int rungeKutta4::stepForward(double &dt, int &restart, int &violated) {
  restart = 0;

  ////////////////////////////////////////
  // compute derivative at start state
  ////////////////////////////////////////
  *newState = *origState;

  if (verboseLevel >= SO_ULTRASPEW) logPrintf("stepForward: dt = %.5f\n", dt);

  if (useOldDeriv) {
    k1 = k1save;
  } else {
    if (!computeDerivative(*newState, k1, dt, restart)) {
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
  if (verboseLevel >= SO_ULTRASPEW) PRINT_VECTOR(k1);
  *newState += k1;
  if (!setState(*newState, violated, -1)) {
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
  if (!computeDerivative(*newState, k2, dt, restart)) return 0;

  // update state
  k2 *= dt * 0.5;  // note: factor of 0.5 here
  if (verboseLevel >= SO_ULTRASPEW) PRINT_VECTOR(k2);
  if (restart) {
    // update the current state and return
    *newState += k2;
    if (!setState(*newState, violated, 1)) {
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
  if (!setState(*newState, violated, 1)) {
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
  if (!computeDerivative(*newState, k3, dt, restart)) return 0;

  // update state
  k3 *= dt;
  if (verboseLevel >= SO_ULTRASPEW) PRINT_VECTOR(k3);
  if (restart) {
    // halve this step and update state before returning; we've moved
    // dt/2 along k2, and dt/2 along k3, so total elapsed is dt
    k3 *= 0.5;
    *newState += k3;
    if (!setState(*newState, violated, 1)) {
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
  if (!setState(*newState, violated, 1)) {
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
  if (!computeDerivative(*newState, k4, dt, restart)) return 0;

  k4 *= dt;
  if (verboseLevel >= SO_ULTRASPEW) PRINT_VECTOR(k4);
  if (restart) {
    // update the state with newState to fix the state for any impulses,
    // and return now
    if (!setState(*newState, violated, 1)) {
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
  // stateDot = (k1*2 + k2*4 + k3*2 + k4) * (1.0/6.0);
  k1 *= 2;
  k2 *= 4;
  k3 *= 2;
  stateDot = k1;
  stateDot += k2;
  stateDot += k3;
  stateDot += k4;
  stateDot *= 1.0 / 6.0;
  if (verboseLevel >= SO_ULTRASPEW) PRINT_VECTOR(stateDot);

  // update state
  *newState = *origState;
  *newState += stateDot;

  if (!setState(*newState, violated, -1)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rungeKutta4::stepForward");
      logPrintf("  setState failed\n");
    }
    return 0;
  }

  return 1;
}

#if 0

// NOTE: this code is more similar to the old Darwin2K code. I'm leaving
// it in here in case we need to revert to it.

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

  tempDt = (smallDt + bigDt)/2;
  do {
    tempDt = (smallDt+bigDt)/2;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("findLegal: %.4f [%.4f %.4f]\n", tempDt, smallDt, bigDt);
    }

#if 0
    if (!useOldDeriv) setState(*origState, violated);
    else violated = 0;
#endif
    setState(*origState, violated);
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

    if (checkTimers && ds->commandUsesDt()) {
      // we're computing a command this time step, and the controller	
      // needs to know dt to compute the command.  thus, we can't
      // use old derivative information, which will change with the
      // command
      useOldDeriv = 0;
    }

    stepForward(tempDt, restart, violated);
    
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  findLegal: tempDt after stepForward = %.4f\n", tempDt);
    }

    if (violated == 0) {
      // right on the edge; stop here
      if (verboseLevel >= SO_INFO) {
	logPrintf("** found legal dt: %.4f\n", tempDt);
      }
      return tempDt;
    }

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  findLegal: violated = %d\n", violated);
    }
    if (restart) {
      // an impulse was required; thus, at least one constraint was
      // active or on the edge, and tempDt is an upper bound. So, assign
      // it to bigDt
      if (tempDt/bigDt < 0.9) {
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
  } while (bigDt-smallDt > minDt);
  if (verboseLevel >= SO_INFO) {
    logPrintf("--Legal dt: %.4f  [end of loop]\n", tempDt);
  }
  return tempDt;
}

#endif

#if 0
//////////////////////////////////////////////////////////////////////
//
// int dynoSolver::getCommand(double dt)
//
//////////////////////////////////////////////////////////////////////
int dynoSolver::getCommand(double dt) {
  computeAcc = 0;

  if (ds->useDynamics()) {
    ////////////////////////////////////////
    // dynamic simulation
    ////////////////////////////////////////

    computeAcc = ds->computeTorqueCommand(currentTime, dt);
    lastDSUpdate = currentTime;
    //logPrintf("c: %g 1.5\n", currentTime);
    numControllerCmds++;
  } else {

    ////////////////////////////////////////
    // kinematic simulation
    ////////////////////////////////////////

    // get velocity & acceleration cmds from controller
    ds->computeAccelerationCommand(currentTime, dt);
    lastDSUpdate = currentTime;
    //logPrintf("c: %g 1.5\n", currentTime);
    numControllerCmds++; 
  }
  checkTimers = 0;
  return 1;
}
#endif
