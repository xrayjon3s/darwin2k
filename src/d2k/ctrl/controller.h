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

#ifndef INCcontroller_h
#define INCcontroller_h

#ifdef D2K_INTERNAL
# include <mathClasses.h>
# include <evComponent.h>
#else
# include <darwin2k/mathClasses.h>
# include <darwin2k/evComponent.h>
#endif

class configuration;
class ptrList;

class controller : public evComponent {
protected:
  controller(void);
  double _maxDt;

public:
  vector accCmd;
  vector Tcmd;

  MAKE_ABSTRACT_COVER_FUNCTIONS(controller);
  DECLARE_PARENT_CLASS(evComponent);

  ~controller(void);

  virtual double maxDt(void) { return _maxDt; }
  virtual int requiresState(void) = 0;
  virtual int init(configuration *Cfg);
  virtual int readParams(paramParser *parser);

  // compute a torque command T for cfg.  return value indicates
  // whether DEsolver should compute acceleration (yes if 1).
  // if acceleration is computed here, return 0 and store torque & acc 
  // commands into Tcmd & accCmd.  o/w, return 1 and DE solver will 
  // compute acc
  virtual int computeTorqueCommand(configuration *cfg, double currentTime,
				   double dt) = 0;
  virtual int computeAccelerationCommand(configuration *cfg, 
					 double currentTime, double dt) = 0;
  virtual int updateEveryStep(void) = 0;
  virtual int commandUsesDt(void) { return 0; }

  virtual vector *allocState(void) { return NULL; }
  virtual void saveState(vector &state) {}
  virtual void setState(vector &state) {}
  virtual int madeProgress(double currentTime) = 0;
};


#endif /* INCcontroller_h */



