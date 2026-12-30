// Runs a simulator demo without a display and writes the state of the system
// at regular intervals, for comparison with recorded results.
//
// usage: golden_sim <parameter file> <output file> <configuration file>...

#include "demo_sim.h"

static const int numSnapshots = 8;

int main(int argc, char *argv[]) {
  if (argc < 5) {
    fprintf(stderr,
            "usage: golden_sim <parameter file> <output> <time> <cfg>...\n");
    return 2;
  }

  DemoSim demo;
  if (!demo.init(argv[1], argv + 4, argc - 4)) return 1;
  d2kSimulator *sim = demo.sim.get();

  FILE *out = fopen(argv[2], "w");
  if (!out) return 1;
  daWriteState(sim->ds, out);
  const double endTime = std::min(sim->simTimeout, atof(argv[3]));
  for (int i = 1; i <= numSnapshots; i++) {
    const double until = i * endTime / numSnapshots;
    // the tolerance keeps rounding from adding a step
    while (sim->ds->currentTime() < until - 1e-6) {
      int error = 0;
      sim->ds->stepForward(sim->dt, &error);
      if (error == dynamicSystem::STEP_STUCK) return 1;
    }
    daWriteState(sim->ds, out);
  }
  fclose(out);
  return 0;
}
