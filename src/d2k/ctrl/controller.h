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
//   $Id: controller.h,v 1.16 2003/02/12 19:15:25 xrayjones Exp $
//
// Change history:
//   $Log: controller.h,v $
//   Revision 1.16  2003/02/12 19:15:25  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.15  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.14  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

#ifndef INCcontroller_h
#define INCcontroller_h

#ifdef D2K_INTERNAL
# include <d2kComponent.h>
# include <dynoUser.h>
#else
# include <darwin2k/d2kComponent.h>
# include <darwin2k/dynoUser.h>
#endif

/**
 * controller - abstract base class for robot controllers.
 * Controllers can generate either acceleration or torque commands depending
 * on whether the dynamicSystem is using kinematic or dynamic simulation,
 * respectively.  Controllers use a dynoTimer to ensure that 
 * computeTorqueCommand (or computeAcclerationCommand) get called at
 * regular intervals by the dynamicSystem; the interval is determined by
 * maxDt.  When dynamic simulation is used, a dofInfluce adds the torque
 * command Tcmd to the mechanism's joint torque vector.  Note that
 * Tcmd will be added at *every* simulation time step, while 
 * commands will be computed only every maxDt() seconds.  Controllers
 * can change their scheduling rate by returning different values from	
 * maxDt(); the new value will be used after computeAccelerationCommand()
 * or computeTorqueCommand().  Note that very small values for maxDt()
 * (say, < 0.005 seconds) may slow the simulation since the numeric 
 * integrator will be forced to take steps < maxDt() in length.  
 * <p>
 * <u>File variables and defaults</u>
 * <ul>
 * <li>int verboseLevel = 1;
 * <li>int alwaysUpdate = 0;
 * <li>double maxDt = 0.03;
 * </ul>
 */
class controller : public d2kComponent {
protected:
  /// protected constructor
  controller(void);

  /// maximum time between command calculations
  double _maxDt;

public:
  /// the acceleration command vector for the robot's DOFs.
  vector accCmd;

  /// the torque command vector for the robot's DOFs
  vector Tcmd;

  /// convenience variable - cfg->mech
  mechanism *mech;

  /**
   * a dynoTimer used to call computeAccelerationCommand or 
   * computeTorqueCommand at regular intervals, determined by maxDt()
   */
  dynoTimer *timer;

  /// a dofInfluece that applies the computed torque command to the mechanism
  dofInfluence *inf;

  /** if non-zero, indicates that the controller's dynoTimer should be
   * activated after each simulation time step.  maxDt() still provides
   * an upper bound on the time between calls. */ 
  int alwaysUpdate;

  MAKE_ABSTRACT_COVER_FUNCTIONS(controller);
  DECLARE_PARENT_CLASS(d2kComponent);

  /// destructor
  ~controller(void);

  /// returns the maximum allowable time between commands
  virtual double maxDt(void) { return _maxDt; }

  /// inherited from d2kComponent  
  //@{

  virtual int init(ptrList *Cfgs);
  virtual int cleanup(void);
  virtual int readParams(paramParser *parser);
  virtual int minCfgs(void) const { return 1; }
  virtual int maxCfgs(void) const { return 1; }

  //@}

  /**
   * computes a torque command. The current simulation time is supplied
   * in currentTime.  If the controller has also computed the acceleration
   * caused by the torque command and has stored it in accCmd, 
   * computeAcc should be set to 1 by the method.
   */
  virtual int computeTorqueCommand(double currentTime,
				   int &computedAcc) = 0;

  /**
   * computes an acceleration command; the current simulation time is supplied
   * in currentTime.
   */
  virtual int computeAccelerationCommand(double currentTime) = 0;

  /** 
   * returns 1 if the mechanism was able to "make progress" towards
   * whatever its goal was.  used by the d2kSimulator to determine whether
   * the simulation should be terminated
   */
  virtual int madeProgress(double currentTime) = 0;

  /**
   * resets any internal controller state for a new simulation of the
   * same configuration.  For example, reset() might set the error integral
   * of a PID controller to 0.  Derived classes should typically call 
   * their parent class's reset() method: for instance, controller::reset
   * sets Tcmd and accCmd to 0, which is probably desirable for derived
   * classes as well.
   */
  virtual int reset(void);

  /// not currently used
  //@{

  virtual int requiresState(void) { return 0; }
  virtual vector *allocState(void) { return NULL; }
  virtual void saveState(vector &state) {}
  virtual void setState(vector &state) {}

  //@}
};


#endif /* INCcontroller_h */



