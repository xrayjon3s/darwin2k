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
//   $Id: antennaEvaluator.h,v 1.4 2002/01/25 23:27:10 xrayjones Exp $
//
// Change history:
//   $Log: antennaEvaluator.h,v $
//   Revision 1.4  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCantennaEvaluator_h
#define INCantennaEvaluator_h

#include <evaluator.h>

class antennaChassis;

class antennaEvaluator : public evaluator {
  virtual void doCleanup(int deletingThis = 0);

 public:
  double terrainAmplitudeL;
  double terrainAmplitudeR;
  double terrainWavelengthL;
  double terrainWavelengthR;
  double *az, *el;
  int numTargets;
  antennaChassis *base;

  antennaEvaluator(void);
  ~antennaEvaluator(void);

  MAKE_COVER_FUNCTIONS(antennaEvaluator);

  int readParams(const char *filename);
  void setupPaths(void);

  // functions for initializing/cleaning up after each evaluation
  virtual int init(ptrList *Cfgs);

  // class-specific functions
  void evaluateConfiguration(void);

  // display functions
  virtual BodySystem *createBodySystem(void);
  virtual int usingDisplay(void);
  void initDisplay(void);
  void cleanupDisplay(void);
};

void setTerrainParameters(int, double AmpL, double LambdaL, double AmpR,
                          double LambdaR, double Wheelbase, double Radius,
                          double Width);
void computeVehiclePose(double &xl, double &xr, double &roll, double &pitch,
                        double &yaw, double &rollDot, double &pitchDot,
                        double &yawDot, double velocity, double dt);
#endif /* INCantennaEvaluator_h */
