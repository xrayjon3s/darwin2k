#include <globals.h>
#include <evComponent.h>
#include <paramParser.h>
#include <configuration.h>
#include <metric.h>
#include <path.h>
#include <skyEval.h>
#include <skyComponents.h>
#include <synDB.h>
#include <path.h>
#include <dynoSolver.h>
#include <collision.h>
#include <ffController.h>
#include <matrixAux.h>
#include <time.h>
#include <bases.h>
#include <cint.h>


void skyEvaluator::initDisplay(void) {
  int i;
  IvBodySystem *ibs = (IvBodySystem *)bs;
  /*
  for (i = 0; i < evComponents.n; i++) {
    evComponent *c = getEvComponent(i);
    if (IS_OF_TYPE(c, panelSection, 1)) {
      new payloadDisplay((payload *)c, ibs);
    }
  }
  */
  pathEvaluator::initDisplay();
}
