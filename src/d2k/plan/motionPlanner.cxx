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

#define D2K_INTERNAL
#include <globals.h>

#include <dyno.h>
#include <configuration.h>
#include <motionPlanner.h>
#include <paramParser.h>

#include <algorithm>
#include <cstdio>
#include <deque>
#include <memory>
#include <queue>

DEFINE_CLASS_ID(motionPlanner);

namespace {

/// labels of the maps
enum { FREE = 0, SKELETON = -1 };

/// a state that the search has reached
struct searchNode {
  double state[3];
  double dist;
  int numManeuvers;
  int cmd;
  int cell;
  /// was the previous node in the same cell?
  bool sameCell;
  const searchNode *prev;
};

struct queueEntry {
  double cost;
  /// the first one of the nodes with the same cost goes first
  int order;
  const searchNode *node;

  bool operator<(const queueEntry &other) const {
    return cost > other.cost || (cost == other.cost && order > other.order);
  }
};

double cross(const triple &o, const triple &a, const triple &b) {
  return (a(0) - o(0)) * (b(1) - o(1)) - (a(1) - o(1)) * (b(0) - o(0));
}

/// is the point inside the polygon, regardless of the orientation of that?
bool isInside(const triple &p, const std::vector<triple> &poly) {
  bool inside = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const triple &a = poly[i], &b = poly[j];
    if ((a(1) > p(1)) != (b(1) > p(1)) &&
        p(0) < (b(0) - a(0)) * (p(1) - a(1)) / (b(1) - a(1)) + a(0)) {
      inside = !inside;
    }
  }
  return inside;
}

bool edgesIntersect(const triple &a, const triple &b, const triple &c,
                    const triple &d) {
  return cross(a, b, c) * cross(a, b, d) < 0 &&
         cross(c, d, a) * cross(c, d, b) < 0;
}

bool polygonsIntersect(const std::vector<triple> &p,
                       const std::vector<triple> &q) {
  if (p.empty() || q.empty()) return false;
  if (isInside(p[0], q) || isInside(q[0], p)) return true;
  for (size_t i = 0; i < p.size(); i++) {
    for (size_t j = 0; j < q.size(); j++) {
      if (edgesIntersect(p[i], p[(i + 1) % p.size()], q[j],
                         q[(j + 1) % q.size()])) {
        return true;
      }
    }
  }
  return false;
}

/// the smallest power of 2 that isn't less than n, up to a maximum
int roundUp(double n, int max) {
  int i = 1;
  while (i < max && i < n) i <<= 1;
  return i;
}

}  // namespace

motionPlanner::motionPlanner(void)
    : center(10.0, 10.0, 10.0),
      size(12.0),
      res(0.25),
      angleRes(12.0 * M_PI / 180.0),
      pwt(1),
      nmwt(1),
      base(NULL),
      numCells(0),
      numAngles(0),
      cellSize(0),
      angleSize(0) {
  cfg = NULL;
}

int motionPlanner::cleanup(void) {
  potential.clear();
  return d2kComponent::cleanup();
}

int motionPlanner::init(std::vector<configuration *> *Cfgs) {
  if (!d2kComponent::init(Cfgs)) return 0;

  base = cfg ? cfg->getBase() : NULL;
  if (!base) {
    logError("motionPlanner::init");
    logPrintf("  no base module.\n");
    return 0;
  }
  if (size <= 0 || res <= 0 || angleRes <= 0) {
    logError("motionPlanner::init");
    logPrintf("  the size and the resolution of the map must be positive.\n");
    return 0;
  }
  allocateMaps();

  base->setCommandDistance(cellSize, angleSize);
  if (base->numCommands() == 0) {
    logError("motionPlanner::init");
    logPrintf("  the base (class %s) has no commands.\n", base->className());
    return 0;
  }
  return 1;
}

int motionPlanner::readParams(paramParser *p) {
  int retval = d2kComponent::readParams(p);
  std::string obstacleFilename;

  retval &= p->GET_QUANTITY(center, "m");
  retval &= p->GET_QUANTITY(size, "m");
  retval &= p->getQuantity("resolution", "m", res);
  retval &= p->getQuantity("angularResolution", "rad", angleRes);
  if (p->QGET_STRING(obstacleFilename)) {
    retval &= readObstacles(obstacleFilename.c_str());
  }
  return retval;
}

int motionPlanner::readObstacles(const char *filename) {
  const std::unique_ptr<FILE, int (*)(FILE *)> fp(fopen(filename, "r"), fclose);
  int num = 0;

  obstacles.clear();
  bool ok = fp && fscanf(fp.get(), "%d", &num) == 1 && num >= 0;
  for (int i = 0; ok && i < num; i++) {
    planarObstacle obs;
    int np = 0;
    ok = fscanf(fp.get(), "%d %lf", &np, &obs.height) == 2 && np >= 3;
    for (int j = 0; ok && j < np; j++) {
      double x, y, z;
      ok = fscanf(fp.get(), "%lf %lf %lf", &x, &y, &z) == 3;
      obs.pts.push_back(triple(x, y, z));
    }
    obstacles.push_back(obs);
  }
  if (!ok) {
    logError("motionPlanner::readObstacles");
    logPrintf("  couldn't read the obstacles from file %s\n", filename);
    obstacles.clear();
  }
  return ok;
}

void motionPlanner::allocateMaps(void) {
  numCells = roundUp(size / res, MAX_CELLS);
  cellSize = size / numCells;
  numAngles = roundUp(2 * M_PI / angleRes, MAX_ANGLES);
  angleSize = 2 * M_PI / numAngles;
}

int motionPlanner::findCell(double x, double y, cell2 &c) const {
  c.x = (int)floor((x - (center(0) - size / 2)) / cellSize);
  c.y = (int)floor((y - (center(1) - size / 2)) / cellSize);
  return isInMap(c.x, c.y);
}

int motionPlanner::findStateCell(const double *state) const {
  cell2 c;
  if (!findCell(state[0], state[1], c)) return -1;
  // numAngles is a power of 2
  const int angle = (int)floor(state[2] / angleSize) & (numAngles - 1);
  return index(c.x, c.y) * numAngles + angle;
}

//////////////////////////////////////////////////////////////////////
// the base
//////////////////////////////////////////////////////////////////////

void motionPlanner::setState(const double *state) {
  link *root = cfg->mech->root;
  root->x(0) = state[0];
  root->x(1) = state[1];
  root->Q = quaternion(cos(state[2] / 2), sin(state[2] / 2) * triple(0, 0, 1));
  root->r = matrix3(root->Q);
}

void motionPlanner::getState(double *state) const {
  const link *root = cfg->mech->root;
  state[0] = root->x(0);
  state[1] = root->x(1);
  state[2] = computeOmega(quaternion(1, 0, 0, 0), root->Q, 1)(2);
}

void motionPlanner::integrateCommand(int cmd, const double *state,
                                     double *newState) {
  double command[6];
  double oldState[6] = {state[0], state[1], state[2]};
  base->getCommand(cmd, command);
  base->integrateCommand(command, oldState, newState);
}

int motionPlanner::checkIntersections(void) {
  base->computeBoundingPoints();
  std::vector<triple> basePts;
  for (const bodyPoint &pt : base->boundingPts) basePts.push_back(pt.xworld);

  for (const planarObstacle &obs : obstacles) {
    if (polygonsIntersect(basePts, obs.pts)) return 1;
  }
  return 0;
}

//////////////////////////////////////////////////////////////////////
// potential field
//////////////////////////////////////////////////////////////////////

/** labels the cells of the outlines of the obstacles, and those of the map's
 * border, with 1, and returns them */
std::vector<motionPlanner::cell2> motionPlanner::drawObstacles(
    workspaceMap &dist) const {
  std::vector<cell2> cells;
  auto draw = [&](int x, int y) {
    int &label = dist[index(x, y)];
    if (label != FREE) return;
    label = 1;
    cells.push_back({x, y});
  };

  for (const planarObstacle &obs : obstacles) {
    for (size_t j = 0; j < obs.pts.size(); j++) {
      const triple &p1 = obs.pts[j];
      const triple d = obs.pts[(j + 1) % obs.pts.size()] - p1;
      const int steps = 1 + (int)(2 * hypot(d(0), d(1)) / cellSize);
      for (int i = 0; i <= steps; i++) {
        cell2 c;
        const triple p = p1 + ((double)i / steps) * d;
        if (findCell(p(0), p(1), c)) draw(c.x, c.y);
      }
    }
  }
  for (int i = 0; i < numCells; i++) {
    draw(i, 0);
    draw(i, numCells - 1);
    draw(0, i);
    draw(numCells - 1, i);
  }
  return cells;
}

/** computes the distance of each cell from the obstacles, and a skeleton of the
 * free space: the cells where the waves from different obstacles meet */
void motionPlanner::computeSkeleton(workspaceMap &dist,
                                    workspaceMap &skeleton) const {
  const int numTotal = numCells * numCells;
  dist.assign(numTotal, FREE);
  skeleton.assign(numTotal, FREE);
  // the cell of an obstacle that each wave comes from
  std::vector<cell2> source(numTotal);

  std::deque<cell2> wave;
  for (const cell2 &c : drawObstacles(dist)) {
    source[index(c.x, c.y)] = c;
    wave.push_back(c);
  }
  const int dirs[4][2] = {{-1, 0}, {0, -1}, {0, 1}, {1, 0}};
  for (; !wave.empty(); wave.pop_front()) {
    const cell2 c = wave.front();
    const int i = index(c.x, c.y);
    const int d = dist[i];
    for (const auto &dir : dirs) {
      const cell2 c2 = {c.x + dir[0], c.y + dir[1]};
      if (!isInMap(c2.x, c2.y)) continue;
      const int i2 = index(c2.x, c2.y);
      if (dist[i2] == FREE) {
        dist[i2] = d + 1;
        source[i2] = source[i];
        wave.push_back(c2);
      } else if (dist[i2] == d + 1 || (dist[i2] == d && d > 1)) {
        const int dx = source[i2].x - source[i].x;
        const int dy = source[i2].y - source[i].y;
        // far enough apart to be different obstacles, or sides of one
        if (dx * dx + dy * dy >= 36 && skeleton[i] == FREE) {
          skeleton[i2] = SKELETON;
        }
      }
    }
  }
}

/** computes the distance of each cell to the goal: from the cell to the
 * skeleton, and then along that */
int motionPlanner::computePotentialMap(const workspaceMap &dist,
                                       const workspaceMap &skeleton,
                                       const triple &goal,
                                       workspaceMap &map) const {
  cell2 start;
  if (!findCell(goal(0), goal(1), start)) {
    logError("motionPlanner::computePotentialMap");
    logPrintf("  the goal is outside of the map.\n");
    return 0;
  }

  // Connect the goal to the skeleton, along the steepest way from the
  // obstacles.  This ends at the latest where it meets itself.
  map = skeleton;
  for (cell2 c = start; map[index(c.x, c.y)] == FREE;) {
    map[index(c.x, c.y)] = SKELETON;
    double best = -HUGE_VAL;
    cell2 next = c;
    for (int dx = -1; dx <= 1; dx++) {
      for (int dy = -1; dy <= 1; dy++) {
        if ((!dx && !dy) || !isInMap(c.x + dx, c.y + dy)) continue;
        const double slope =
            (dist[index(c.x + dx, c.y + dy)] - dist[index(c.x, c.y)]) /
            hypot(dx, dy);
        if (slope > best) {
          best = slope;
          next = {c.x + dx, c.y + dy};
        }
      }
    }
    c = next;
  }

  // Label the skeleton from the goal on.  The labels start from 1 here, as FREE
  // is 0.
  std::vector<cell2> wave(1, start);
  map[index(start.x, start.y)] = 1;
  for (size_t i = 0; i < wave.size(); i++) {
    const cell2 c = wave[i];
    for (int dx = -1; dx <= 1; dx++) {
      for (int dy = -1; dy <= 1; dy++) {
        if (!isInMap(c.x + dx, c.y + dy)) continue;
        int &label = map[index(c.x + dx, c.y + dy)];
        if (label != SKELETON) continue;
        label = map[index(c.x, c.y)] + 1;
        wave.push_back({c.x + dx, c.y + dy});
      }
    }
  }
  // the rest of the skeleton isn't connected to the goal
  std::replace(map.begin(), map.end(), (int)SKELETON, (int)FREE);

  // expand it to all cells
  const int dirs[4][2] = {{-1, 0}, {0, -1}, {0, 1}, {1, 0}};
  for (size_t i = 0; i < wave.size(); i++) {
    const cell2 c = wave[i];
    for (const auto &dir : dirs) {
      const cell2 c2 = {c.x + dir[0], c.y + dir[1]};
      if (!isInMap(c2.x, c2.y)) continue;
      int &label = map[index(c2.x, c2.y)];
      if (label != FREE) continue;
      label = map[index(c.x, c.y)] + 1;
      wave.push_back(c2);
    }
  }
  for (int &label : map) label--;
  return 1;
}

int motionPlanner::computeWorkspacePotentials(void) {
  potential.clear();
  // without obstacles, computePotential() uses the distance
  if (obstacles.empty()) return 1;

  workspaceMap dist, skeleton;
  computeSkeleton(dist, skeleton);
  potential.resize(goalControlPts.size());
  for (size_t i = 0; i < potential.size(); i++) {
    if (!computePotentialMap(dist, skeleton, goalControlPts[i], potential[i])) {
      return 0;
    }
  }
  return 1;
}

/// the potential of the base where it is
double motionPlanner::computePotential(void) {
  base->computeControlPoints();
  const int n = isize(base->controlPts);

  if (obstacles.empty()) {
    double sum = 0;
    for (int i = 0; i < n; i++) {
      const triple d = goalControlPts[i] - base->controlPts[i].xworld;
      sum += d * d;
    }
    return sqrt(sum / n);
  }

  // a point outside of the map is farther away than any other
  double min = HUGE_VAL, max = 0;
  for (int i = 0; i < n; i++) {
    const triple &x = base->controlPts[i].xworld;
    cell2 c;
    const double p = findCell(x(0), x(1), c) ? potential[i][index(c.x, c.y)]
                                             : numCells * numCells;
    min = std::min(min, p);
    max = std::max(max, p);
  }
  return (min + 0.1 * max) * cellSize;
}

//////////////////////////////////////////////////////////////////////
// search
//////////////////////////////////////////////////////////////////////

int motionPlanner::planPath(const double *start, const double *goal,
                            std::vector<int> &cmds) {
  cmds.clear();
  const int startCell = findStateCell(start);
  const int goalCell = findStateCell(goal);
  if (startCell < 0 || goalCell < 0) {
    if (verboseLevel >= SO_ERRORS) {
      logError("motionPlanner::planPath");
      logPrintf("  the %s is outside of the map.\n",
                startCell < 0 ? "start" : "goal");
    }
    return 0;
  }
  if (base->controlPts.empty()) {
    logError("motionPlanner::planPath");
    logPrintf("  the base (class %s) has no control points.\n",
              base->className());
    return 0;
  }

  link *root = cfg->mech->root;
  const triple savedX = root->x;
  const quaternion savedQ = root->Q;

  setState(goal);
  int found = !checkIntersections();
  base->computeControlPoints();
  goalControlPts.clear();
  for (const bodyPoint &pt : base->controlPts) {
    goalControlPts.push_back(pt.xworld);
  }
  found = found && computeWorkspacePotentials();

  if (found && startCell != goalCell) {
    found = 0;

    // Maneuvers cost nothing for a holonomic base.  Any other one has to
    // maneuver close to the goal, where the potential would be misleading.
    double potentialWeight = base->isHolonomic() ? 1 : pwt;
    const double maneuverWeight = base->isHolonomic() ? 0 : nmwt;

    std::vector<char> visited((size_t)numCells * numCells * numAngles, 0);
    std::deque<searchNode> nodes;  // it doesn't move its elements
    std::priority_queue<queueEntry> queue;
    auto add = [&](const searchNode &node) {
      nodes.push_back(node);
      queue.push(
          {node.dist * potentialWeight + node.numManeuvers * maneuverWeight,
           (int)nodes.size(), &nodes.back()});
    };

    setState(start);
    searchNode first = {{start[0], start[1], start[2]},
                        computePotential(),
                        0,
                        -1,
                        startCell,
                        false,
                        NULL};
    visited[startCell] = 1;
    add(first);

    while (!found && !queue.empty()) {
      const searchNode *current = queue.top().node;
      queue.pop();
      if (!base->isHolonomic() && current->dist < base->maneuverRadius()) {
        potentialWeight = 0;
      }
      for (int i = 0; i < base->numCommands() && !found; i++) {
        double state[6];
        integrateCommand(i, current->state, state);
        const int cell = findStateCell(state);
        if (cell < 0) continue;
        // a command may be too short to leave the cell, but not two of them
        const bool sameCell = cell == current->cell;
        if (visited[cell] && (!sameCell || current->sameCell)) continue;

        setState(state);
        if (checkIntersections()) continue;
        visited[cell] = 1;
        found = cell == goalCell;
        add({{state[0], state[1], state[2]},
             computePotential(),
             current->numManeuvers + (i != current->cmd),
             i,
             cell,
             sameCell,
             current});
      }
    }

    if (found) {
      for (const searchNode *n = &nodes.back(); n->prev; n = n->prev) {
        cmds.push_back(n->cmd);
      }
      std::reverse(cmds.begin(), cmds.end());
    }
    if (verboseLevel >= SO_INFO) {
      logPrintf("motionPlanner: %s after %d states.\n",
                found ? "found a path" : "no path", isize(nodes));
    }
  }

  root->x = savedX;
  root->Q = savedQ;
  root->r = matrix3(root->Q);
  cfg->updatePose();
  return found;
}
