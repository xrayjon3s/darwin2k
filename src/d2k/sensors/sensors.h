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
//   $Id: sensors.h,v 1.4 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: sensors.h,v $
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCsensor_h
#define INCsensor_h

#ifdef D2K_INTERNAL
# include <d2kComponent.h>
#else
# include <darwin2k/d2kComponent.h>
#endif

class ptrList;
class paramParser;
class configuration;
class tetherConstraint;

//////////////////////////////////////////////////////////////////////
//
// sensor - an abstract base class for sensors
//
//////////////////////////////////////////////////////////////////////
class sensor : public cfgComponent {
 public:
  sensor(configuration *Cfg, synObject *Owner) : cfgComponent(Cfg, Owner) {} 

  MAKE_COVER_FUNCTIONS_NO_CONS(sensor);
  DECLARE_PARENT_CLASS(cfgComponent);
};

//////////////////////////////////////////////////////////////////////
//
// inclinometer
//
//////////////////////////////////////////////////////////////////////
class inclinometer : public sensor {
 public:
  triple gravity;
  triple v1, v2, down;
  triple v1world, v2world, downWorld;
  double theta1, theta2;
  link *l;

  MAKE_COVER_FUNCTIONS_NO_CONS(inclinometer);
  DECLARE_PARENT_CLASS(sensor);

  inclinometer(configuration *Cfg, synObject *Owner, link *L) : 
    sensor(Cfg, Owner) { 
    gravity = triple(0, 0, -1);
    v1 = triple(1, 0, 0);
    v2 = triple(0, 1, 0);
    l = L;
  }

  void setVectors(const triple &axis1, const triple &axis2,
		  const triple &down);

  virtual int update(int &violated);
};


//////////////////////////////////////////////////////////////////////
//
// tetherAngleSensor class
//
//////////////////////////////////////////////////////////////////////
class tetherAngleSensor : public sensor {
 public:
  triple anchorAxis1, anchorAxis2, anchorZ;
  triple linkAxis1, linkAxis2, linkZ;
  triple linkWorldAxis1, linkWorldAxis2, linkWorldZ;
  tetherConstraint *tc;

  double thetaLink1, thetaLink2;
  double thetaAnchor1, thetaAnchor2;

  MAKE_COVER_FUNCTIONS_NO_CONS(tetherAngleSensor);
  DECLARE_PARENT_CLASS(sensor);

  tetherAngleSensor(configuration *Cfg, synObject *Owner,
		    tetherConstraint *Tc) : sensor(Cfg, Owner) {
    tc = Tc;
  }

  void setVectors(const triple &aa1, const triple &aa2,
		  const triple &la1, const triple &la2);
  virtual int update(int &violated);
};

#endif /* INCsensor_h */
