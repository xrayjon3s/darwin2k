//////////////////////////////////////////////////////////////////////
//
// dyno - dynamic simulation for rigid bodies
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

#ifndef INCdynoInfluence_h
#define INCdynoInfluence_h

class influence : public synObject {
protected:
  influence(void) { ds = NULL; active = 1; }
public:
  dynamicSystem *ds;
  int active;

  MAKE_ABSTRACT_COVER_FUNCTIONS(influence);
  DECLARE_PARENT_CLASS(synObject);
  
  ~influence(void) {
    if (ds) ds->removeInfluence(this);
    ds = NULL;
  }
  virtual int apply(void) = 0;
};

class uniformField : public influence {
public:
  MAKE_COVER_FUNCTIONS(uniformField);
  DECLARE_PARENT_CLASS(influence);

  triple force;

  uniformField(void) { force = 0; }
  uniformField(const triple &Force) { force = Force; }
  int apply(void);
};

class dampedSpring : public influence {
public:
  MAKE_COVER_FUNCTIONS(dampedSpring);
  DECLARE_PARENT_CLASS(influence);

  double kp, kv;
  double restLength;

  link *l1, *l2;
  triple bodyPt1, bodyPt2;
  triple lastForce;

  dampedSpring(void) { active = 0; }

  dampedSpring(link *L1, const triple &bodyPoint, const triple &worldPt,
	       double restLength = -1);
  dampedSpring(link *L1, const triple &bodyPoint1, 
	       link *L2, const triple &bodyPoint2,
	       double restLength = -1);
  int apply(void);
};



#endif /* INCdynoInfluence_h */
