#include <systemIncs.h>
#include <configuration.h>
#include <evaluator.h>
#include <bases.h>
#include <apTypes.h>
#include <antennaEvaluator.h>

#include <evaluatorDisp.h>
#include <synIvDisp.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>

int antennaEvaluator::usingDisplay(void) { return 1; }

BodySystem *antennaEvaluator::createBodySystem(void) {
  return (BodySystem *)(new IvBodySystem);
}

void antennaEvaluator::initDisplay(void) {
  IvBodySystem *ibs = (IvBodySystem *)bs;

  ibs->createDisplays();
  ibs->addWorldAxes();

  restoreViewpoint(ibs);

  initGUI();
}

void antennaEvaluator::cleanupDisplay(void) {
  IvBodySystem *ibs = (IvBodySystem *)bs;

  saveViewpoint(ibs);
  ibs->destroyDisplays();
}


