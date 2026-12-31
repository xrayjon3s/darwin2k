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
//   $Id: sineTerrain.h,v 1.4 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: sineTerrain.h,v $
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCsineTerrain_h
#define INCsineTerrain_h

/** The profile of the ground under the wheels on one side of a vehicle:
 * height(x) = amplitude*sin(2*pi*x/wavelength). */
class sineProfile {
 public:
  double amplitude;
  double wavelength;

  sineProfile(double Amplitude, double Wavelength)
      : amplitude(Amplitude), wavelength(Wavelength) {}

  double height(double x) const;
  double slope(double x) const;
  /// the derivative of the slope
  double curvature(double x) const;

  /** computes the center of a wheel that touches the ground at x
   * @param dx if non-NULL, gets the derivative of wx with respect to x
   * @param dz if non-NULL, gets the derivative of wz with respect to x
   */
  void wheelCenter(double x, double radius, double &wx, double &wz,
                   double *dx = nullptr, double *dz = nullptr) const;

  /** finds where a wheel touches the ground if it follows another one.
   * @param front where the other wheel touches the ground
   * @param dist the distance between the centers of the wheels; has to be more
   * than twice the radius.
   */
  double findFollower(double front, double dist, double radius) const;
};

/** Computes the roll and pitch of a vehicle whose left and right wheels follow
 * two different profiles. Only considers kinematics: the wheels always touch
 * the ground, and don't slip.
 * The original version was written by Deepak Bapna in 1997, to compare how
 * sensitive the antenna pointing of different vehicles is to the terrain. */
class terrainVehicle {
 public:
  /** <ul>
   * <li> CONVENTIONAL: a rigid chassis on 4 wheels. It has the pitch of the
   * steeper side, and the roll of the rear wheels.
   * <li> NOMAD: the body has the average of the pitch of the two sides, and
   * the roll of the rear wheels
   * <li> ROCKER_BOGIE: 6 wheels; the body averages their heights
   * </ul> */
  enum chassisType { CONVENTIONAL = 0, NOMAD = 1, ROCKER_BOGIE = 2 };

  /** @param Wheelbase the distance between the front and rear wheels
   * @param WheelSep the distance between the left and right wheels */
  terrainVehicle(chassisType Type, const sineProfile &Left,
                 const sineProfile &Right, double Wheelbase, double WheelSep,
                 double WheelRadius);

  /// moves back to the start of the terrain
  void reset(void);

  /// moves along the ground by the given distance, and updates roll and pitch
  void move(double dist);

  /// the angle around the vehicle's y axis, which points forward
  double roll;
  /// the angle around the vehicle's x axis, which points right
  double pitch;

 private:
  void updatePose(void);

  chassisType type;
  sineProfile left, right;
  double wheelbase, wheelSep, wheelRadius;
  double xLeft, xRight;  // where the front wheels touch the ground
};

#endif /* INCsineTerrain_h */
