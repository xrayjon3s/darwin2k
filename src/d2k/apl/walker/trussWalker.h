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

#ifndef INCtrussWalker_h
#define INCtrussWalker_h

#ifdef D2K_INTERNAL
#include <pathEvaluator.h>
#else
#include <darwin2k/pathEvaluator.h>
#endif

class endPointRec;
class ffController;
class payload;
class relativePath;
class trussPath;

/** The base class of evaluators for robots that walk on a truss in free fall,
 * hand over hand. One hand always holds on to the truss, while the other one
 * moves. The robot needs a virtualBase whose root is the first hand.
 * <p>
 * If the first hand moves, then the second one is fixed, and moves relative to
 * the root of the robot; the evaluator converts the points of the path for that.
 * <p>
 * Requires an ffController, and a relativePath with the label "gaitPath".
 */
class trussWalker : public pathEvaluator {
 public:
  double pathTimeout = 0;
  double walkingWeight = 1, transitionWeight = 0;
  double transitionDist = 0;
  double stride = 1, hOffset = 0, vOffset = 0;
  double approachAngle = 0, approachDist = 0;
  double viaTol = 0, tol = 0, vTol = 0, angleTol = 0;
  int firstGraspPoint = 0, phase = 0;
  int computeLinkPath = 0;
  /// what the robot walks on
  payload *truss = NULL;
  ffController *ffc = NULL;
  /// the path of the hand that moves
  relativePath *p = NULL;
  triple trussInitialX;
  quaternion trussInitialQ;
  /// the hand that holds on to the truss, and the one that moves
  endPointRec *fixedPt = NULL, *movingPt = NULL;
  /// the hand at the root of the robot, and the other one
  endPointRec *baseEndPt = NULL, *toolEndPt = NULL;
  /// indicates that the hand that moves isn't on the truss yet
  int movingHandIsFree = 0;
  /// how much of the last tube the robot walked along (0-1)
  double walkCompletion = 0;

  MAKE_COVER_FUNCTIONS(trussWalker);
  DECLARE_PARENT_CLASS(pathEvaluator);

  virtual int init(std::vector<configuration *> *cfgs);
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);
  virtual int postComponentCreationHook(void);

  /// returns the component to walk on
  virtual payload *findTruss(void) { return NULL; }

  /// the first hands of the robot are for walking
  virtual int numWalkingHands(void) const;

  /// reads the parameters of this class from the current context
  int readWalkingParams(void);

  /// finds a path relative to the truss, or returns NULL
  relativePath *findPath(const char *label);

  /// call these at the start and end of evaluateConfiguration()
  void startEvaluation(void);
  void finishEvaluation(int success);

  void updatePhase(int newPhase);
  /** walks to the end of a tube.
   * @param doInitialMove indicates whether to put the second hand on the truss
   * first, without simulating it */
  int walkAlongTruss(trussPath *tp, int doInitialMove);
  int followPath(relativePath *p, int useDynamics = 1, int useMetrics = 1);
  void initializeCfgAndTrussPoses(void);
  void initializePath(relativePath *p, int newPhase);
  int initializeTrussPath(relativePath *p, trussPath *tp, int newPhase);
  /** plans how to move a hand from where it holds on to the truss to another
   * pose, which is relative to the truss */
  int initializeTransitionPath(relativePath *p, const tmatrix &goal);
  void convertToRootCoords(triple &p, quaternion &q);
};

#endif /* INCtrussWalker_h */
