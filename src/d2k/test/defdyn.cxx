#include <systemIncs.h>
#include <time.h>
#include <configuration.h>
#include <svals.h>
#include <svOps.h>
#include <parseCfg.h>
#include <synDB.h>
#include <synIvDisp.h>

#define USE_DISPLAY 1
#if USE_DISPLAY
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#endif

void main(int argc, char *argv[]) {
  componentDB *compDB = NULL;
  serialChain *c;
#if USE_DISPLAY
  IvBodySystem bs;
#else
  BodySystem bs;
#endif
  int i, j;
  FILE *fp = fopen(argv[1], "r");

  if (!fp) {
    printf("bad filename loser\n");
    exit(-1);
  }

  initializeDB();

  compDB = parseComponentFile("componentDB");
  configuration *cfg = readConfigurationFile(fp, compDB);
  if (!cfg) {
    printf("readCfgFile failed\n");
    exit(-1);
  }
  cfg->init(&bs);


#if USE_DISPLAY
  bs.createDisplays();
  bs.addWorldAxes();
  bs.drawScene();
  bs.viewer->viewAll();
  bs.viewer->setDrawStyle(SoXtViewer::STILL, SoXtViewer::VIEW_HIDDEN_LINE);
  bs.viewer->setDrawStyle(SoXtViewer::INTERACTIVE, 
			  SoXtViewer::VIEW_SAME_AS_STILL);
#endif

  cfg->updatePose();

  cfg->computeTorques();
  
  for (i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i);
    for (j = 0; j < c->numJoints(); j++) {
      printf("torque[%d] = %g\n", j, c->torque[j]);
    }
  }
  cfg->computeDeflections();

  printf("linearDeflection: %g\n", cfg->linearDeflection);
  printf("angularDeflection: %g\n", cfg->angularDeflection);

  printf("\n\n========================================\n");

  cfg->initializeDynamics(); 
  cfg->computeDynamics();
  (*cfg->accCmd) = 0;

  for (i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i);
    for (j = 0; j < c->numJoints(); j++) {
      double t = c->sv->torque[j]->collapse(*cfg->accCmd);
      printf("torque[%d] = %g\n", j, c->torque[j]);
    }
  }
  
  cfg->computeDeflections();

  printf("linearDeflection: %g\n", cfg->linearDeflection);
  printf("angularDeflection: %g\n", cfg->angularDeflection);
  fflush(stdout);
}
