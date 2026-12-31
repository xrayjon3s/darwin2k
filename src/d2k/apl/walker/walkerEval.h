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
//   $Id: walkerEval.h,v 1.7 2002/01/25 23:27:10 xrayjones Exp $
//
// Change history:
//   $Log: walkerEval.h,v $
//   Revision 1.7  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.6  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCwalkerEval_h
#define INCwalkerEval_h

#include "trussWalker.h"

class panelSection;

/** Walks to the corner of a panelSection, moves on to the next side, and
 * inspects the corner. */
class walkerEvaluator : public trussWalker {
 public:
  double inspectionStandoff;
  int stopAfterWalking;
  panelSection *panel;

  walkerEvaluator(void);
  ~walkerEvaluator(void);

  MAKE_COVER_FUNCTIONS(walkerEvaluator);
  DECLARE_PARENT_CLASS(trussWalker);

  ///////////////////////////////////////////////////////
  // virtual functions - these should call base class's
  // corresponding member functions before body of function
  ///////////////////////////////////////////////////////

  // reads evaluator-specific parameters from fname
  virtual int readParams(const char *fname);

  // allocates memory, sets initial configuration state
  virtual int init(std::vector<configuration *> *cfgs);

  // setVariables is called after init(cfgs)
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);

  // evaluates the configuration set by init()
  virtual int evaluateConfiguration(void);

  virtual payload *findTruss(void);

  //////////////////////////////
  // new methods
  //////////////////////////////
  int initializeRotationPath(relativePath *p);
  int initializeInspectionPath(relativePath *p);
  int initializeInspectionPath2(relativePath *p);
};

#endif /* INCwalkerEval_h */
