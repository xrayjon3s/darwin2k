#include <globals.h>
#include <d2kComponent.h>
#include <paramParser.h>
#include <configuration.h>
#include <metrics.h>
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
  for (i = 0; i < d2kComponents.n; i++) {
    d2kComponent *c = getComponent(i);
    if (IS_OF_TYPE(c, panelSection, 1)) {
      new payloadDisplay((payload *)c, ibs);
    }
  }
  */
  pathEvaluator::initDisplay();
}
