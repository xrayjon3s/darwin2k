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

#ifndef INCcollision_h
#define INCcollision_h

#ifdef D2K_INTERNAL
# include <ptrList.h>
# include <d2kComponent.h>
# include <dynoCollision.h>
#else
# include <darwin2k/ptrList.h>
# include <darwin2k/d2kComponent.h>
# include <darwin2k/dynoCollision.h>
#endif

class Shape;
class configuration;

//////////////////////////////////////////////////////////////////////
//
// collision detection stuff
//
//////////////////////////////////////////////////////////////////////

class collisionDetector : public d2kComponent {
public:
  dynoContactor *dc;
  int numCollisions;
  int addCfgLinks;
  int createITris;
  int checkSelfCollisions;
  int checkJointLimits;
  int onlyFirst;
  ptrList obstacles;

  MAKE_COVER_FUNCTIONS(collisionDetector);
  DECLARE_PARENT_CLASS(d2kComponent);

  collisionDetector(void);
  ~collisionDetector(void);

  ////////////////////////////////////////
  // from d2kComponent
  ////////////////////////////////////////
  int readParams(paramParser *p);
  int init(configuration *cfg);
  int cleanup(void);

  ////////////////////////////////////////
  // new methods for collisionDetector
  ////////////////////////////////////////
  int checkCollisions(void);
#if 0
  ptrList *computeIntersections(void);
#endif
};

#endif /* INCcollision_h */
