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
//   $Id: hexController.h,v 1.7 2003/02/12 19:24:36 xrayjones Exp $
//
// Change history:
//   $Log: hexController.h,v $
//   Revision 1.7  2003/02/12 19:24:36  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.6  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.5  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INChexController_h
#define INChexController_h

#ifdef D2K_INTERNAL
#include <d2kComponent.h>
#else
#include <darwin2k/d2kComponent.h>
#endif

class ffController;
class relativePath;
class hexapodBase;

class hexController : public d2kComponent {
 public:
  MAKE_COVER_FUNCTIONS(hexController);
  DECLARE_PARENT_CLASS(d2kComponent);

  hexapodBase *base;
  ffController *ffc;
  relativePath *paths[6];
  int cycleComplete;
  int moveToNext;
  int reachedInitialPose;

  double stride;
  double bodyHeight, stepHeight, stepWidth;
  double vel, acc;
  double omega, omegaDot;
  double tol, vtol;
  double angleTol;
  double baseLength, baseWidth;
  double KImultiplier;

  hexController(void);

  // inherited from d2kComponent
  virtual int init(std::vector<configuration *> *cfgs);
  virtual int readParams(paramParser *parser);
  virtual int simInit(d2kSimulator *Ev);
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);

  virtual int update(int &violated);
};

#endif /* INChexController_h */
