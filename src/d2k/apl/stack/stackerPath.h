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
//   $Id: stackerPath.h,v 1.5 2002/01/25 23:27:10 xrayjones Exp $
//
// Change history:
//   $Log: stackerPath.h,v $
//   Revision 1.5  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCstackPath_h
#define INCstackPath_h

#include <path.h>

class stackerPath : public path {
public:
  int usingGantry;
  double armCost;
  
  MAKE_COVER_FUNCTIONS(stackerPath);

  ////////////////////////////////////////
  // functions from d2kComponent
  ////////////////////////////////////////
  virtual int init(ptrList *Cfgs);
  virtual int simInit(d2kSimulator *ev);
  virtual int readParams(paramParser *parser);
  virtual int setVariables(const ptrList *taskParams);

  ////////////////////////////////////////
  // functions from path
  ////////////////////////////////////////
  virtual void getPoint(int i, triple &pos, quaternion &q);

  ////////////////////////////////////////
  // new methods for stackerPath
  ////////////////////////////////////////

  // returns 1 if moving towards next bin/goal approach point
  int movingToNextBin(void);
};

#endif /* INCstackPath_h */
