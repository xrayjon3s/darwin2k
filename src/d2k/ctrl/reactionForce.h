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
//   $Id: reactionForce.h,v 1.7 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: reactionForce.h,v $
//   Revision 1.7  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.6  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCreactionForce_h
#define INCreactionForce_h

#ifdef D2K_INTERNAL
#include <d2kComponent.h>
#include <configuration.h>
#include <path.h>
#else
#include <darwin2k/d2kComponent.h>
#include <darwin2k/configuration.h>
#include <darwin2k/path.h>
#endif

//////////////////////////////////////////////////////////////////////
//
// reactionForceCalculator - computes reaction forces cause by one
//   tool, applied to another
//
//////////////////////////////////////////////////////////////////////
class reactionForceCalculator : public d2kComponent {
 public:
  int endPtNum1, endPtNum2;
  endPointRec *apply, *react;
  genericPath *p;
  const char *pathLabel;

  MAKE_COVER_FUNCTIONS(reactionForceCalculator);
  DECLARE_PARENT_CLASS(d2kComponent);

  reactionForceCalculator(void) {
    endPtNum1 = endPtNum2 = -1;
    apply = react = NULL;
    p = NULL;
    pathLabel = NULL;
  }

  ~reactionForceCalculator(void) {
    if (pathLabel) delete[] pathLabel;
  }

  // inherited from d2kComponent
  virtual int readParams(paramParser *parser);
  virtual int simInit(d2kSimulator *ev);
  virtual int init(std::vector<configuration *> *cfgs);
  virtual int update(int &violated);
};

#endif /* INCreactionForce_h */
