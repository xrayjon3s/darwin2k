#include <systemIncs.h>
#include <mechanism.h>
#include <mathClasses.h>
#include <geometry.h>
#include <paramParse.h>
#include <synIvDisp.h>
#include <walkerComponents.h>
#include <walkerEval.h>
#include <synDB.h>

int main(int argc, char *argv[]) {
  walkerEvaluator ev;

  initializeDB(initializeEvalDB);

  if (!ev.initializeAll(argv[1])) {
    printf("initializeAll(%s) failed.\n", argv[1]);
    exit(-1);
  }
  ev.bs = ev.createBodySystem();
  IvBodySystem *ibs = (IvBodySystem *)(ev.bs);
  panelSection *section = 
    (panelSection *)ev.getEvComponentByClassName(panelSection);

  ev.initDisplay();
  new payloadDisplay(section, ibs);
  while (1) {
    ibs->updateDisplay();
  }
}
