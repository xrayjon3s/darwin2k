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
//   $Id: pathEvaluator.h,v 1.3 2003/02/12 21:16:56 xrayjones Exp $
//
// Change history:
//   $Log: pathEvaluator.h,v $
//   Revision 1.3  2003/02/12 21:16:56  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.2  2002/01/29 08:10:15  xrayjones
//   Reorganization
//
//   Revision 1.1  2002/01/29 07:16:23  xrayjones
//   Reorganizing
//
//   Revision 1.9  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/*MAKEDOC++*/

#ifndef INCpathEvaluator_h
#define INCpathEvaluator_h

class genericPath;

#ifdef D2K_INTERNAL
#include <array>
#include <evaluator.h>
#else
#include <darwin2k/evaluator.h>
#endif

class collisionDetector;
class motionPlanner;
class sriController;
class stabilityMetric;

// FINISH
/** evaluator for tasks consisting of a series of cartesian-space
 * end-effector trajectories.
 * Each trajectory is represented by a path (or derived class) object,
 * and the paths are organized into groups.  Within each group, there
 * can be 0 or 1 paths for each of the robot's end effectors, and
 * the pathEvaluator switches to the next group of paths after all
 * paths in the current group have been successfully followed to their
 * ends.
 * <p>
 * The pathEvaluator expects to find an sriController (or derived object)
 * to generate joint-space commands from the cartesian space paths.
 */
class pathEvaluator : public evaluator {
 public:
  collisionDetector *cd;
  sriController *ctrl;
  motionPlanner *mp;

  int numBasePoses;
  int numEndPoints;
  /** whether the base drives from the end of each path to the start of the
   * next one, on a way that the motionPlanner finds; otherwise, the robot jumps
   * there. The joints move to their next position at the same time. This motion
   * is always kinematic, even in a dynamic simulation. */
  int doBaseMoves;
  /// speeds of the base for doBaseMoves
  double baseVel, baseOmega;

  // fields for finding base poses
  int baseFixed;
  int findPosesForPaths;
  double baseCost;      // during normal motion
  double simChainCost;  // during normal motion
  double chainCost;     // while finding base pose
  double posThresh[3];
  double orientationThresh[3];
  triple origin;
  quaternion originOrientation;
  /** where the joints are when the search for the base poses starts, in radians
   * or meters. Optional: some robots are singular in the middle of their
   * joints' ranges. */
  std::vector<double> initialJointPos;

  // the state of the mechanism and the kinematic state of the base for each
  // base pose
  std::vector<vector> startState;
  std::vector<std::array<double, 6>> basePose;
  std::vector<std::vector<genericPath *>> paths;

  pathEvaluator(void);

  MAKE_COVER_FUNCTIONS(pathEvaluator);
  DECLARE_PARENT_CLASS(evaluator);

  ////////////////////////////////////////
  // methods inheritied from evaluator()
  ////////////////////////////////////////
  virtual int readParams(const char *fname);
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int postComponentCreationHook(void);
  virtual int cleanup(void);
  virtual int evaluateConfiguration(void);
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);

  ////////////////////////////////////////
  // class-specific functions
  ////////////////////////////////////////
  int findBasePoses(void);

  /** Drives to the start of a path. Returns 0 if there is no way, or if the
   * robot tips over or runs out of time. */
  int moveBase(int nextPath, stabilityMetric *sm);

  ////////////////////////////////////////
  // convenience functions
  ////////////////////////////////////////
  genericPath *getPath(int whichPose, int i) { return paths[whichPose][i]; }
  int numPaths(int whichPose) { return isize(paths[whichPose]); }
};

#endif /* INCpathEvaluator_h */
