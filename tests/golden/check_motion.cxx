// Runs a simulator demo without a display, and checks that its robots move
// plausibly. The motion of robots on terrain is chaotic, so that after a while
// it can't be compared with recorded results.
//
// usage: check_motion <parameter file> <time> <limits>... -- <cfg>...
//
// The limits apply to each robot, and have the form name=number:
//   minDistance, maxDistance  horizontal distance from the start at the end [m]
//   maxTilt                   largest angle between the root and the vertical
//                             compared with the start [deg]
//   maxClimb, maxFall         changes of the height of the root [m]
//   maxStretch                change of the largest distance of a link from the
//                             root [m]; large if a connection breaks
//   maxSpeed                  of any link [m/s]

#include "demo_sim.h"

#include <math.h>
#include <string.h>

#include <map>
#include <string>

namespace {

double Extent(const mechanism *m) {
  double extent = 0;
  for (int i = 0; i < m->numLinks(); i++) {
    extent = std::max(extent, abs(m->getLink(i)->x - m->root->x));
  }
  return extent;
}

triple Up(const link *l, const quaternion &initialQ) {
  // the direction that was vertical at the start
  return l->Q * (~initialQ) * triple(0, 0, 1) * initialQ * (~l->Q);
}

struct Robot {
  triple x;
  quaternion q;
  double extent;
  std::map<std::string, double> values;
};

}  // namespace

int main(int argc, char *argv[]) {
  std::map<std::string, double> limits;
  int i = 3;
  for (; i < argc && strcmp(argv[i], "--"); i++) {
    const std::string arg = argv[i];
    const size_t eq = arg.find('=');
    if (eq == std::string::npos) return 2;
    limits[arg.substr(0, eq)] = atof(arg.c_str() + eq + 1);
  }
  if (i + 1 >= argc) {
    fprintf(stderr, "usage: check_motion <file> <time> <limits> -- <cfg>...\n");
    return 2;
  }
  DemoSim demo;
  if (!demo.init(argv[1], argv + i + 1, argc - i - 1)) return 1;
  dynamicSystem *ds = demo.sim->ds;

  std::vector<Robot> robots;
  for (const configuration *cfg : demo.cfgs) {
    const link *root = cfg->mech->root;
    robots.push_back({root->x, root->Q, Extent(cfg->mech), {}});
  }

  const double endTime = std::min(demo.sim->simTimeout, atof(argv[2]));
  while (ds->currentTime() < endTime - 1e-6) {
    int error = 0;
    ds->stepForward(demo.sim->dt, &error);
    if (error == dynamicSystem::STEP_STUCK) {
      fprintf(stderr, "the simulation failed\n");
      return 1;
    }
    for (int r = 0; r < isize(robots); r++) {
      const mechanism *m = demo.cfgs[r]->mech;
      Robot &robot = robots[r];
      auto record = [&](const char *name, double value) {
        double &largest = robot.values[name];
        // also keeps NaN, for which each comparison is false
        if (!(value <= largest)) largest = value;
      };
      const triple dx = m->root->x - robot.x;
      robot.values["Distance"] = hypot(dx(0), dx(1));
      const double c = Up(m->root, robot.q)(2);
      record("Tilt", acos(std::max(-1.0, std::min(1.0, c))) * 180 / M_PI);
      record("Climb", dx(2));
      record("Fall", -dx(2));
      record("Stretch", fabs(Extent(m) - robot.extent));
      for (int k = 0; k < m->numLinks(); k++) {
        record("Speed", abs(m->getLink(k)->v));
      }
    }
  }

  int failures = 0;
  for (int r = 0; r < isize(robots); r++) {
    printf("robot %d after %.2f s:", r, ds->currentTime());
    for (const auto &[name, value] : robots[r].values) {
      printf(" %s %.3f", name.c_str(), value);
    }
    printf("\n");
    for (const auto &[name, limit] : limits) {
      const bool isMin = !name.compare(0, 3, "min");
      const auto it = robots[r].values.find(name.substr(3));
      if (it == robots[r].values.end()) {
        fprintf(stderr, "unknown limit %s\n", name.c_str());
        return 2;
      }
      const bool ok = isMin ? it->second >= limit : it->second <= limit;
      if (!ok) {
        printf("FAILED: %s=%g\n", name.c_str(), limit);
        failures++;
      }
    }
  }
  return failures ? 1 : 0;
}
