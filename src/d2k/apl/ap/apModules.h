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
//   $Id: apTypes.h,v 1.3 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: apTypes.h,v $
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCapModules_h
#define INCapModules_h

#ifdef D2K_INTERNAL
#include <bases.h>
#else
#include <darwin2k/bases.h>
#endif

/** The base of a rover that carries an antenna. The antennaEvaluator moves it
 * over the terrain. */
class antennaChassis : public offroadChassis {
 public:
  /// the values are those of terrainVehicle::chassisType
  int whichType;
  MAKE_COVER_FUNCTIONS(antennaChassis);
  DECLARE_PARENT_CLASS(offroadChassis);

  virtual int numParams(void) const { return 3; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int createGeometry(handedness which);
};

#endif /* INCapModules_h */
