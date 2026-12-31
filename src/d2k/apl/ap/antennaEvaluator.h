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

#ifdef D2K_INTERNAL
#include <pathEvaluator.h>
#else
#include <darwin2k/pathEvaluator.h>
#endif

class antennaChassis;
class terrainVehicle;

/** Measures how well a rover can keep an antenna pointed at a satellite while
 * it turns and drives over rough terrain. The first pathEvaluator::numBasePoses
 * antennaPath components have the targets; each one is a separate drive.
 * <p>
 * The configuration's base has to be an antennaChassis. The evaluator moves it,
 * and an sriController computes the motion of the other joints.
 * <p>
 * <u>File variables</u> (all are optional)
 * <ul>
 * <li> double terrainAmplitudeL = 0.3, terrainAmplitudeR = 0.3: the height of
 * the sinusoidal terrain under the left and right wheels
 * <li> double terrainWavelengthL = 9, terrainWavelengthR = 18
 * <li> double velocity = 0.5: the speed of the rover
 * <li> double turnRate = 12 degrees/s
 * <li> double drivingTime = 30: the length of each drive
 * <li> double pointingTimeout = 6: the time for the first alignment
 * </ul>
 */
class antennaEvaluator : public pathEvaluator {
 public:
  double terrainAmplitudeL;
  double terrainAmplitudeR;
  double terrainWavelengthL;
  double terrainWavelengthR;
  double velocity;
  double turnRate;
  double drivingTime;
  double pointingTimeout;
  antennaChassis *base;

  antennaEvaluator(void);

  MAKE_COVER_FUNCTIONS(antennaEvaluator);
  DECLARE_PARENT_CLASS(pathEvaluator);

  virtual int readParams(const char *filename);
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int evaluateConfiguration(void);

 private:
  void setVehiclePose(const terrainVehicle &vehicle, double yaw);
  int followTarget(terrainVehicle &vehicle, genericPath *p);
};

#endif /* INCantennaEvaluator_h */
