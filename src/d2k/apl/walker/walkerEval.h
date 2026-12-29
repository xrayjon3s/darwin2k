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

#ifdef D2K_INTERNAL
#include <pathEvaluator.h>
#else
#include <darwin2k/pathEvaluator.h>
#endif

class panelSection;
class endPointRec;
class trussPath;
class relativePath;
class ffController;

class walkerEvaluator : public pathEvaluator {
 public:
  double pathTimeout;
  double walkingWeight, transitionWeight;
  double transitionDist;
  double inspectionStandoff;
  double stride, hOffset, vOffset, approachAngle, approachDist;
  double viaTol, tol, vTol, angleTol;
  int firstGraspPoint, phase;
  int stopAfterWalking;
  int computeLinkPath;
  panelSection *truss;
  ffController *ffc;
  relativePath *p;
  triple trussInitialX;
  quaternion trussInitialQ;
  endPointRec *fixedPt, *movingPt, *baseEndPt, *toolEndPt;

  walkerEvaluator(void);
  ~walkerEvaluator(void);

  MAKE_COVER_FUNCTIONS(walkerEvaluator);
  DECLARE_PARENT_CLASS(pathEvaluator);

  ///////////////////////////////////////////////////////
  // virtual functions - these should call base class's
  // corresponding member functions before body of function
  ///////////////////////////////////////////////////////

  // reads evaluator-specific parameters from fname
  virtual int readParams(const char *fname);

  // allocates memory, sets initial configuration state
  virtual int init(ptrList *cfgs);

  // called after evaluateConfiguration to free memory allocated in init()
  virtual int cleanup(void);

  // setVariables is called after init(cfgs)
  virtual int setVariables(const ptrList *taskParams);

  // evaluates the configuration set by init()
  virtual int evaluateConfiguration(void);

  // called at the end of initializeComponents()
  virtual int postComponentCreationHook(void);

  // creates display for panelSection
  /*virtual void initDisplay(void);*/

  //////////////////////////////
  // new methods
  //////////////////////////////
  void updatePhase(int newPhase);
  int walkAlongTruss(trussPath *tp, int doInitialMove);
  int followPath(relativePath *p, int useDynamics = 1, int useMetrics = 1);
  void initializeCfgAndTrussPoses(void);
  void initializePath(relativePath *p, int newPhase);
  int initializeTrussPath(relativePath *p, trussPath *tp, int newPhase);
  int initializeTransitionPath(relativePath *p, int newPhase, int type,
                               int side, int idx, double l, double twist,
                               double roll);
  int initializeRotationPath(relativePath *p);
  int initializeInspectionPath(relativePath *p);
  int initializeInspectionPath2(relativePath *p);
  void convertToRootCoords(triple &p, quaternion &q);
};

#endif /* INCwalkerEval_h */
