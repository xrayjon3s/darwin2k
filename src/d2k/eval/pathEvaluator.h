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

#ifndef INCpathEvaluator_h
#define INCpathEvaluator_h

#ifdef D2K_INTERNAL
# include <evaluator.h>
#else
# include <darwin2k/evaluator.h>
#endif

class collisionDetector;
class motionPlanner;
class sriController;
class DEsolver;

class pathEvaluator : public evaluator {
public:
  collisionDetector *cd;
  motionPlanner *mp;
  sriController *ctrl;
  DEsolver *dynSolver, *kinSolver, *mpSolver;

  int numBasePoses;
  int numEndPoints;
  int doBaseMoves;
  int useDynamicSimulation;

  // fields for finding base poses
  int baseFixed;
  double baseCost;                 // during normal motion
  double simChainCost;             // during normal motion
  double chainCost;                // while finding base pose
  double posThresh[3];
  double orientationThresh[3];
  triple origin;
  quaternion originOrientation;

  vector **startState;
  double **basePose;
  ptrList paths;

  pathEvaluator(void);
  ~pathEvaluator(void);

  MAKE_COVER_FUNCTIONS(pathEvaluator);
  DECLARE_PARENT_CLASS(evaluator);

  ////////////////////////////////////////
  // methods inheritied from evaluator()
  ////////////////////////////////////////
  virtual int readParams(const char *fname);
  virtual int init(configuration *Cfg);
  virtual int postComponentInit(void);
  virtual int cleanup(void);
  virtual int evaluateConfiguration(void);
  virtual int setVariables(const ptrList *taskParams);

  ////////////////////////////////////////
  // class-specific functions
  ////////////////////////////////////////
  int findBasePoses(void);

  ////////////////////////////////////////
  // convenience functions
  ////////////////////////////////////////
  genericPath *getPath(int whichPose, int i) { 
    return (genericPath *)(((ptrList *)(paths.list[whichPose]))->list[i]); 
  }
  int numPaths(int whichPose) {
    return ((ptrList *)(paths.list[whichPose]))->n;
  }
};

#endif /* INCpathEvaluator_h */



