#include <configuration.h>
#include <antennaEvaluator.h>
#include <synIvDisp.h>

int antennaEvaluator::usingDisplay(void) { return 0; }

BodySystem *antennaEvaluator::createBodySystem(void) {
  return new BodySystem;
}

void antennaEvaluator::initDisplay(void) {
}

void antennaEvaluator::cleanupDisplay(void) {
}
