#include <configuration.h>
#include <parseCfg.h>
#include <matrixAux.h>
#include <synIvDisp.h>
#include <synDB.h>
#include <svals.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>

void main(int argc, char *argv[]) {
  IvBodySystem bs;

  initializeDB();

  FILE *fp = fopen(argv[1], "r");
  if (!fp) {
    printf("couldn't open %s for input\n", argv[1]);
    exit(-1);
  }
  
  componentDB *compDB = parseComponentFile("componentDB");
  configuration *cfg = readConfigurationFile(fp, compDB);
  if (!cfg) {
    printf("couldn't read cfg\n");
    exit(-1);
  }
  cfg->init(&bs);

  cfg->getEndPoint(0)->tipForce = triple(0, 0, 10*9.8);
  cfg->getEndPoint(0)->usePayload = 0;
  
  (*cfg->pos)(0) = M_PI/2;
  (*cfg->pos)(1) = -M_PI/2;
  (*cfg->acc)(0) = -M_PI/6;
  (*cfg->acc)(1) = M_PI/6;
  (*cfg->vel)(0) = 0;
  (*cfg->vel)(1) = 0;

  serialChain *c = cfg->getChain(0);
  
  cfg->updatePose(quaternion(0), triple(0, 0, 0));

  cfg->computeTorques();

  cfg->computeDeflections();
  
  cfg->initializeDynamics();
  cfg->computeDynamics();
  printf("\n\n========================================\n");
  for (int i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i);
    c->sv->printCollapsed(*cfg->acc);
  }

  bs.createDisplays();
  bs.addWorldAxes();
  bs.drawScene();
  bs.viewer->viewAll();
  bs.viewer->setDrawStyle(SoXtViewer::STILL, SoXtViewer::VIEW_HIDDEN_LINE);
  bs.viewer->setDrawStyle(SoXtViewer::INTERACTIVE, 
			  SoXtViewer::VIEW_SAME_AS_STILL);
  
  while (1) {
    bs.handleXEvents();
  }
}




