//######################################################################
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
//######################################################################

/*MAKEDOC++*/

#ifndef INCinteractivePath_h
#define INCinteractivePath_h

#ifdef D2K_INTERNAL
# include <path.h>
#else
# include <darwin2k/path.h>
#endif

class interactivePath : public path {
public:
  MAKE_COVER_FUNCTIONS(interactivePath);
  DECLARE_PARENT_CLASS(path);

  triple goal;
  quaternion goalQ;

  //##############################
  // from d2kComponent
  //##############################

  int init(configuration *cfg);

  //##############################
  // from path
  //##############################
  virtual int getTargetPoint(const triple &pos, const quaternion &q,
			     triple &targetPos, quaternion &targetQ);

  //##############################
  // new methods
  //##############################
  int relativeMove(const triple &dir);
};

#endif /* INCinteractivePath_h */
