//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
// 
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
// 
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
// 
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330, 
// Boston, MA  02111-1307, USA.
//
//////////////////////////////////////////////////////////////////////

#include <globals.h> 
#include <time.h>
#include <configuration.h>
#include <dynoSvals.h>
#include <dynoSvOps.h>
#include <parseCfg.h>
#include <synDB.h>
#include <evComponent.h>
#include <synIvDisp.h>
#include <svd.h>
#include <ffController.h>
#include <dynoSolver.h>
#include <payload.h>
#include <matrixAux.h>
#include <path.h>
#include <paramParser.h>
#include <visPath.h>

#define USE_DISPLAY 1

#if USE_DISPLAY
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#endif

void main(int argc, char *argv[]) {
  paramParser parser;
  componentDB *compDB = NULL;
  configuration *cfg;
  payload *pl;
  serialChain *c;
  relativePath *p;
  double mass;
  triple cg, cg2;
#if USE_DISPLAY
  IvBodySystem bs;
#else
  BodySystem bs;
#endif
  int i, j, k, m;

  extern int initializeUserEvalDB(void);

  const char *compDBFilename = "componentDB";
  const char *cfgFilename = "freeflyer.l";
  const char *payloadFilename = "ffpayload";

  initializeDB(initializeUserEvalDB);

  if (argc == 4) {
    cfgFilename = argv[1];
    compDBFilename = argv[2];
    payloadFilename = argv[3];
  } else if (argc == 2) {
    cfgFilename = argv[1];
  } else if (argc != 1) {
    printf("usage: %s cfgFile compDBFile payloadFile\n", argv[0]);
    printf("  if all arguments are omitted, the following files are used:\n");
    printf("  %s %s %s\n", compDBFilename, cfgFilename, payloadFilename);
    exit(-1);
  }

  printf("reading files...\n");
  fflush(stdout);
  compDB = parseComponentFile(compDBFilename);
  if (!compDB) {
    printf("Error: error(s) reading componentDB file %s\n", argv[1]);
    exit(-1);
  }
  cfg = readConfigurationFile(fopen(cfgFilename, "r"), compDB);
  if (!cfg) exit(-1);

  ////////////////////////////////////////
  // create evComponents
  ////////////////////////////////////////

  // payload
  pl = new payload;
  pl->initFromFile(payloadFilename);

  // solver
  dynoSolver *s = new rungeKutta4;
  s->tol = 1e-5;

  // controller 
  ffController *ff = new ffController;
  parser.parseFile("ff.p", "ffController");
  ff->readParams(&parser);

  // path 
  p = new relativePath;
  //parser.parseFile("ff.p", "relativePath");
  parser.parseFile("ff.p", "basePath");
  p->readParams(&parser);
  p->relPayload = NULL;

  ////////////////////////////////////////
  // initialize cfg & evComponents
  ////////////////////////////////////////
  cfg->init(&bs);
  cfg->computeCG(mass, cg);
  printf("configuration mass: %g\n", mass);

  s->init(cfg); 
  ff->init(cfg);
  pl->init(cfg);
  p->init(cfg);
  p->l = cfg->mech->root;

  s->setController(ff);
  s->useDynamics = 1;

  cfg->gravity = 0;
  cfg->updatePose();

  pl->alignConnectorToPose(cfg->getEndPoint(0)->xworld,
			   cfg->getEndPoint(0)->qworld, 0);

  cfg->getEndPoint(0)->usePayload = 1;
  cfg->getEndPoint(0)->pl = pl;
  p->usePayload = 1;
  p->pl = pl;
  cfg->setToolPath(0, p);
  //cfg->setLockFromEndpoint(0, 1);

  cfg->updatePose();
  
  cfg->initializeDynamics(); 
  cfg->computeDynamics();

  double t = 0;
  double actualDt;


#if USE_DISPLAY
  bs.createDisplays();

  new payloadDisplay(pl, &bs);

  pathDisplay pdisp(p);
  bs.scene->addChild(pdisp.sep);

  bs.addWorldAxes();
  bs.drawScene();
  bs.viewer->viewAll();
  bs.viewer->setDrawStyle(SoXtViewer::STILL, SoXtViewer::VIEW_HIDDEN_LINE);
  bs.viewer->setDrawStyle(SoXtViewer::INTERACTIVE, 
			  SoXtViewer::VIEW_SAME_AS_STILL);
#endif

  triple *startx = new triple[cfg->mech->links->n];
  double *startAng = new double[cfg->mech->joints->n];

  cfg->computeCG(mass, cg);
  printf("COM: %.16f %.16f %.16f\n", cg(0), cg(1), cg(2));

  startx[0] = cfg->mech->root->x;
  k = 1;
  m = 0;
  for (i = 0; i < cfg->chains->n; i++) {
    c = cfg->getChain(i);
    for (j = 1; j < c->numLinks(); j++) {
      startx[k++] = c->getLink(j)->x;
    }
    for (j = 0; j < c->numJoints(); j++) {
      startAng[m++] = c->getJoint(j)->val;
    }
  }

  while (t < 3.0) {
    cfg->computeCG(mass, cg2);
    printf("diff %.3f %.16f\n", t, abs(cg2-cg));

    actualDt = s->adaptiveStep(0.03);
    t = simTime;

    pdisp.update();

    bs.handleXEvents();
    bs.drawScene();
  }
  cfg->computeCG(mass, cg2);
  printf("COM: %.16f %.16f %.16f\n", cg2(0), cg2(1), cg2(2));
  printf("diff2 %.3f %.16f\n", t, abs(cg2-cg));

  exit(-1);
  s->cleanup();
  ff->cleanup();
  
  delete s;
  delete ff;
  delete cfg;
  delete compDB;

  freeSVDList();
}
