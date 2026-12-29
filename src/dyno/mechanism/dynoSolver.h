//######################################################################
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
//   $Id: dynoSolver.h,v 1.21 2003/02/12 01:04:45 xrayjones Exp $
//
// Change history:
//   $Log: dynoSolver.h,v $
//   Revision 1.21  2003/02/12 01:04:45  xrayjones
//   Added dependent include files
//
//   Revision 1.20  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.19  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

#ifndef INCsolver_hxx
#define INCsolver_hxx

#ifdef D2K_INTERNAL
#include <dyno.h>
#else
#include <darwin2k/dyno.h>
#endif

/** @name dynoSolver.h
 * @memo Class definition for the dynoSolver class.
 * @doc Header file for the dynoSolver class.
 */

//@{

/** The dynoSolver performs numerical integration of differential equations.
 * Users will normally have little or no direct use for dynoSolvers, as
 * they are allocated automatically by dynamicSystems.  Most interaction
 * with a dynoSolver is done through the parsing of a p-file section
 * when a dynamicSystem's readParams() method is called. */
class dynoSolver : public synObject {
  friend class dynamicSystem;

 protected:
  dynoSolver(void);
  vector state1, state2;
  vector *newState;
  vector *origState;
  vector stateDot;
  vector errorVec1, errorVec2;
  int useOldDeriv;
  int computeAcc;
  int maxSteps;
  int failed;
  double lastTimerUpdate;
  double lastMeasuredDt;
  dynamicSystem *ds;
  int useDynamics;
  int stateSize;

  virtual int init(dynamicSystem *ds);
  virtual int cleanup(void);
  virtual int updateStateSize(void);

 public:
  /// the next time dynamicSystem::checkTimers will be called
  double nextTimerUpdate;

  /// the current simulation time
  double currentTime;

  /// indicates whether violations are currently being ignored
  int ignoreViolations;

  /// the upper bound on time stepsizes used by the solver
  double maxDt;

  /// the lower bound on time stepsizes used by the solver
  double minDt;

  /// the acceptable level of error for adaptive stepsizing
  double tol;

  /// the size of the last time step
  double lastDt;

  /// number of times dynamicSystem::computeAccelerationFromTorque was called
  int numDynamicSteps;

  /// total number of steps
  int numTotalSteps;

  MAKE_ABSTRACT_COVER_FUNCTIONS(dynoSolver);
  DECLARE_PARENT_CLASS(synObject);

  virtual ~dynoSolver(void) {}

  /** reads parameter from the parser's current context.  The parameters
   * read by the dynoSolver class are: <ul>
   * <li> double maxDt - the maximum time step to take
   * <li> double minDt - the minimum time step to take
   * <li> double tol - the error tolerance
   * <li> int maxSteps - the maximum number of steps to take before
   * returning control to the dynamicSystem
   * <li> int verboseLevel - the desired level of debugging output
   * </ul>
   */
  virtual int readParams(paramParser *parser);

  /// resets the simulation time and related variables
  virtual int reset(void) {
    currentTime = 0;
    nextTimerUpdate = -1;
    lastDt = maxDt / 10;
    return 1;
  }

  /// returns the order of the integration method (i.e. 4 for runge-kutta 4)
  virtual int order(void) const = 0;

  /** takes a step of size dt using adaptive stepsizing.  If error is
   * non-NULL, its contents will be set to 1 if any error occurs. */
  virtual double adaptiveStep(double dt, int *error = 0);

  void printNumSteps(FILE *fp) const {
    fprintf(fp, "%s statistics:\n", className());
    fprintf(fp, "totalSteps:         %d\n", numTotalSteps);
    fprintf(fp, "dynamicSteps:       %d (%3.1f %%)\n", numDynamicSteps,
            (100.0 * numDynamicSteps) / numTotalSteps);
  }

 protected:
  // note: expects current state in origState, puts new state in newState
  virtual int stepForward(double &dt, int &restart, int &violated) = 0;

  virtual int setState(vector &NewState, int &violated, int saveSignState);
  int computeDerivative(vector &state, vector &deriv, double dt,
                        int &appliedImpulse);
  virtual double findLegalTimeStep(double tooBigDt, int &violated);
};

class midpoint : public dynoSolver {
 public:
  MAKE_COVER_FUNCTIONS(midpoint);
  DECLARE_PARENT_CLASS(dynoSolver);

  virtual int stepForward(double &dt, int &restart, int &violated);
  virtual int order(void) const { return 2; }
};

class euler : public dynoSolver {
 public:
  MAKE_COVER_FUNCTIONS(euler);
  DECLARE_PARENT_CLASS(dynoSolver);

  virtual int stepForward(double &dt, int &restart, int &violated);
  virtual int order(void) const { return 1; }
};

/// a fourth-order dynoSolver using the Runge-Kutta 4 algorithm
class rungeKutta4 : public dynoSolver {
 public:
  vector k1, k2, k3, k4, k1save;

  MAKE_COVER_FUNCTIONS(rungeKutta4);
  DECLARE_PARENT_CLASS(dynoSolver);

  virtual int init(dynamicSystem *ds);
  virtual int stepForward(double &dt, int &restart, int &violated);
  virtual int order(void) const { return 4; }
  virtual int updateStateSize(void);
};

//@}

#endif /* INCsolver_hxx */
