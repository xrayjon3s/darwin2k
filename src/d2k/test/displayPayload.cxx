#include <time.h>
#include <systemIncs.h>
#include <configuration.h>
#include <synDB.h>
#include <parseCfg.h>
#include <path.h>
#include <visPath.h>
#include <sriController.h>
#include <matrixAux.h>
#include <payload.h>
#include <synIvDisp.h>
#include <evaluator.h>
#include <pathEvaluator.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/nodes/SoEventCallback.h>

int initializeUserEvalDB(void) {
  return 1;
}

void main(int argc, char *argv[]) {
  evaluator *ev;
  payload *p;

  initializeDB(initializeEvalDB);
  if (argc > 1) {
    ev = evaluator::createEvaluatorFromFile(argv[1]);
    if (ev) {
      if (!ev->initializeAll(argv[1])) {
	printf("ev->initializeAll failed.\n");
	exit(-1);
      }
    } else {
      printf("couldn't create evaluator from pfile %s\n", argv[1]);
      exit(-1);
    }
  }

  if (argc == 2) {
    p = (payload *)(ev->getEvComponentByClassName(payload, 1));   
    if (!p) {
      printf("no payloads.\n");
      exit(-1);
    }
  } else if (argc == 3) {
    p = (payload *)ev->getEvComponentByLabel(argv[2]);
    if (!p) {
      printf("no payload named %s\n", argv[2]);
      exit(-1);
    }
  } else {
    printf("usage: %s eval-pfile <payload label>\n", argv[0]);
    exit(-1);
  }
  synIvDisplay *synDisp = new synIvDisplay;
  new payloadDisplay(p, synDisp);

  synDisp->drawScene();
  synDisp->viewer->viewAll();
  synDisp->drawScene();

  SoXt::mainLoop();
}
