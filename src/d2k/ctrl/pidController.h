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

#ifndef INCpidController_h
#define INCpidController_h

#ifdef D2K_INTERNAL
# include <controller.h>
#else
# include <darwin2k/controller.h>
#endif

class pidController : public controller {
public:
  vector akp, akd, aki;        // gains for acceleration
  vector kp, kd, ki;           // gains for torque
  vector pos;
  vector vel;
  vector e, edot, esum;
  int size;
  int alwaysUpdate;
  double lastError;

  // constructor
  MAKE_COVER_FUNCTIONS(pidController);
  DECLARE_PARENT_CLASS(controller);

  // inherited from evComponent
  virtual int readParams(paramParser *p);

  // inherited from controller
  virtual int init(configuration *cfg);
  virtual int updateEveryStep(void) { return alwaysUpdate; }
  virtual int requiresState(void) { return 0; }
  virtual int computeTorqueCommand(configuration *cfg, double currentTime,
				   double dt);
  virtual int computeAccelerationCommand(configuration *cfg, 
					 double currentTime, double dt);
  virtual int madeProgress(double currentTime);

  // new for pidController
  virtual int setAccelerationGains(double kp, double kd, double ki);
  virtual int setTorqueGains(double kp, double kd, double ki);
  virtual int setAccelerationGains(double kp);
  virtual int setTorqueGains(double kp);
  virtual int setAccelerationGains(int i, double kp);
  virtual int setTorqueGains(int i, double kp);
};


#endif /* INCpidController_h */
