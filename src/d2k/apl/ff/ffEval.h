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
//   $Id: ffEval.h,v 1.6 2002/01/25 23:27:10 xrayjones Exp $
//
// Change history:
//   $Log: ffEval.h,v $
//   Revision 1.6  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCffEval_h
#define INCffEval_h

#ifdef D2K_INTERNAL
#include <pathEvaluator.h>
#else
#include <darwin2k/pathEvaluator.h>
#endif

class ffController;

class ffEvaluator : public pathEvaluator {
 public:
  ffController *ffc;
  double initTime;
  int numKinematicPaths;
  int useLock;

  ffEvaluator(void);
  ~ffEvaluator(void);

  MAKE_COVER_FUNCTIONS(ffEvaluator);
  DECLARE_PARENT_CLASS(pathEvaluator);

  ////////////////////////////////////////
  // methods inheritied from pathEvaluator()
  ////////////////////////////////////////
  virtual int readParams(const char *fname);
  virtual int postComponentCreationHook(void);
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int evaluateConfiguration(void);
};

#endif /* INCffEval_h */
