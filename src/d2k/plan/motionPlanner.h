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

#ifndef INCmotionPlanner_h
#define INCmotionPlanner_h

#ifdef D2K_INTERNAL
#include <d2kComponent.h>
#else
#include <darwin2k/d2kComponent.h>
#endif

#include <vector>

class baseModule;

/// a polygonal obstacle for the motionPlanner
struct planarObstacle {
  double height = 0;
  std::vector<triple> pts;
};

/** Plans motions of a mobile base on a plane between obstacles. It searches a
 * map of the positions and headings with the base's own commands, so that the
 * path respects the steering of the base. A potential field guides the search
 * between the obstacles.
 * <p>
 * The base must have commands: see baseModule::computeCommands().
 * <p>
 * <u>File variables</u>:
 * <ul>
 * <li>triple center; the center of the map
 * <li>double size; the length of its sides
 * <li>double resolution; the size of its cells. The planner may choose a
 * smaller one.
 * <li>double angularResolution;
 * <li>string obstacleFilename; optional. The file has the number of obstacles,
 * and for each of them the number of points, its height, and the points.
 * </ul>
 */
class motionPlanner : public d2kComponent {
 public:
  /// the most cells in each direction, and headings
  enum { MAX_CELLS = 512, MAX_ANGLES = 256 };

  std::vector<planarObstacle> obstacles;
  triple center;
  double size;
  double res, angleRes;
  /// weight of the potential
  double pwt;
  /// weight of the number of maneuvers
  double nmwt;

  MAKE_COVER_FUNCTIONS(motionPlanner);
  DECLARE_PARENT_CLASS(d2kComponent);

  motionPlanner(void);

  virtual int init(std::vector<configuration *> *cfgs);
  virtual int cleanup(void);
  virtual int readParams(paramParser *p);

  int readObstacles(const char *filename);

  /** finds a path from one state to another; a state is x, y, and the heading.
   * This doesn't move the base.
   * @param cmds receives the indices of the base's commands, in the order to
   * execute them. The last one leads into the cell of the goal.
   * @return 1 if there is a path */
  int planPath(const double *start, const double *goal, std::vector<int> &cmds);

  /// computes the state after one of the base's commands
  void integrateCommand(int cmd, const double *state, double *newState);

  /// moves the base; its height stays the same
  void setState(const double *state);
  void getState(double *state) const;

  /// checks if the base touches an obstacle where it is
  int checkIntersections(void);

 private:
  struct cell2 {
    int x, y;
  };
  /// for each cell of the plane
  typedef std::vector<int> workspaceMap;

  baseModule *base;
  /// cells in each direction, and headings
  int numCells, numAngles;
  double cellSize, angleSize;
  /// one for each of the base's control points
  std::vector<workspaceMap> potential;
  std::vector<triple> goalControlPts;

  int isInMap(int x, int y) const {
    return x >= 0 && x < numCells && y >= 0 && y < numCells;
  }
  int index(int x, int y) const { return x * numCells + y; }
  int findCell(double x, double y, cell2 &c) const;
  /// returns the index in the map of all states, or -1 if it is outside
  int findStateCell(const double *state) const;

  void allocateMaps(void);
  std::vector<cell2> drawObstacles(workspaceMap &dist) const;
  void computeSkeleton(workspaceMap &dist, workspaceMap &skeleton) const;
  int computePotentialMap(const workspaceMap &dist,
                          const workspaceMap &skeleton, const triple &goal,
                          workspaceMap &map) const;
  int computeWorkspacePotentials(void);
  double computePotential(void);
};

#endif /* INCmotionPlanner_h */
