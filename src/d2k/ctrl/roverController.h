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

#ifndef INCroverController_h
#define INCroverController_h

#ifdef D2K_INTERNAL
# include <controller.h>
#else
# include <darwin2k/controller.h>
#endif

class wheelModule;

class roverController : public controller {
public:
  enum { STOP = 0, DRIVE, TURN, ROTATE, SEEK_GOAL };

  ptrList wheels;
  vector lastCmd;
  vector lastVel;
  vector error;
  vector wheelCmdVel;
  double mass;
  double accMax;
  double kHeading;
  double ka, kv, ks, tc;
  double ka0, kv0, ks0;
  double g, mu;   // nominal values
  int commandMode;
  double speed;   // +ve = forward, -ve = back
  double radius;  // +ve = left, -ve = right
  triple goal;

  // constructor
  MAKE_COVER_FUNCTIONS(roverController);
  DECLARE_PARENT_CLASS(controller);

  // inherited from evComponent
  virtual int readParams(paramParser *p);
  virtual int setVariables(const ptrList *taskParams);

  // inherited from controller
  virtual int init(configuration *cfg);
  virtual int updateEveryStep(void) { return 1; }
  virtual int requiresState(void) { return 0; }
  virtual int computeTorqueCommand(configuration *cfg, double currentTime,
				   double dt);
  virtual int computeAccelerationCommand(configuration *cfg, 
					 double currentTime, double dt);
  virtual int madeProgress(double currentTime);

  // new for roverController
  virtual int computeVelocityCommand(void);

  wheelModule *getWheel(int i) { return (wheelModule *)(wheels.list[i]); }
};


#endif /* INCroverController_h */
