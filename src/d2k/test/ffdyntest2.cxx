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
#include <evaluator.h>
#include <evComponent.h>
#include <synIvDisp.h>
#include <svd.h>
#include <pidController.h>
#include <dynoSolver.h>
#include <payload.h>
#include <matrixAux.h>
#include <path.h>
#include <paramParser.h>
#include <visPath.h>

#define USE_PAYLOAD 1
#define USE_DISPLAY 1
#define USE_PATH 0

#if USE_DISPLAY
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#endif
 
char *cfgStr2[] = {
  "(testBase ((var 0 0.4 3 2)"
  "(var 0 0.4 3 2)"
  "(var 0 0.4 3 2))"
  "((var 0 (1 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (2 0 left (var 0 270 2 1)))))",
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 5)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (3 0 left (var 0 270 2 0)))))",
  "(simpleTool ((const 0.05 0.1 3 0)) nil)",
  NULL
};

char *cfgStr[] = {
  "(fixedBase ((var 0 2 5 0)"
  "(var 0 1.5 5 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0.1 0.8 3 2)"
  "(const 0.1 0.8 3 2)"
  "(var 0.01 1 3 1))"
  "((var 0 (1 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (2 0 left (var 0 270 2 1)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (3 0 left (var 0 270 2 0)))))",
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 5)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (4 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (5 0 left (var 0 270 2 1)))))",
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 5)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (6 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (7 0 left (var 0 270 2 1)))))",
  "(simpleTool ((const 0.05 0.1 3 0)) nil)",
  NULL
};

char *cfgStr3[] = {
  "(fixedBase ((var 0 2 5 0)"
  "(var 0 1.5 5 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0 1 1 0)"
  "(const 0.1 0.8 3 2)"
  "(const 0.1 0.8 3 2)"
  "(var 0.01 1 3 1))"
  "((var 0 (1 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (2 0 left (var 0 270 2 0)))))",
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 5)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (3 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (4 0 left (var 0 270 2 1)))))",
  "(hollowTube hollowTube ((var 0 1 2 0)"
  "(var 0.1 1.0 3 0)"
  "(var 0.1 0.4 3 0)"
  "(var 0.003 0.1 3 1))"
  "((var 1 (5 0 left (var 0 270 2 0)))))",
  "(elbowJoint2 revoluteJoint ((var 0 1 2 0)" 
  "(var 0 1 2 0)"
  "(var 0 1 2 0))"
  "((var 1 (6 0 left (var 0 270 2 1)))))",
  "(simpleTool ((const 0.05 0.1 3 0)) nil)",
  NULL
};

void printDynamics(configuration *cfg, int j) {
  printf("\n\n\n****************************************\n");
  printf("printValues: %d\n", j);
  printf("****************************************\n");
  // print eqns		
  if (j == 2) {
    cfg->getBase()->sv->printFlags();
  } else {
    cfg->getBase()->sv->print(j);
  }
  
  for (int i = 0; i < cfg->chains->n; i++) {
    serialChain *c = cfg->getChain(i);
    if (j == 2) {
      c->sv->printFlags();
    } else {
      c->sv->print(j);
    }
  }
}

void computeCGAcceleration(configuration *cfg, double t) {
  triple vcdot = 0;
  triple Ldot = 0;
  triple L = 0;
  vector &acc = *cfg->accCmd;

  if (cfg->baseIsMobile()) {
    svBaseContext *svb = cfg->getBase()->sv;

    vcdot += svb->m*svb->xDotDot->collapse(acc);
    Ldot += svb->N->collapse(acc);
    L += *svb->I * cfg->getBase()->root->omega;
  }
  for (int i = 0; i < cfg->chains->n; i++) {
    serialChain *c = cfg->getChain(i);
    svContext *sv = c->sv;

    for (int j = 1; j < c->numLinks(); j++) {
      link *l = c->getLink(j);
      vcdot += sv->vcDot[j]->collapse(acc)*l->mass;
      Ldot += sv->N[j]->collapse(acc);
      L += sv->omega[j]*l->I;
    }
  }
  printf("L %g %.12f\n", t, abs(L));
  printf("Ldot %g %.12f\n", t, abs(Ldot));
  printf("vcdot %g %.12f\n", t, abs(vcdot));
}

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
  int initializeFirst;

  if (!strcmp(argv[0], "baddyntest")) {
    initializeFirst = 1;
  } else initializeFirst = 0;
  printf("initializeFirst: %d\n", initializeFirst);

  parser.parseFile("ff.p", "relativePath");

  const char *compDBFilename = "componentDB";
  const char *cfgFilename = "fftest.l";
  const char *payloadFilename = "ffpayload";

  initializeDB(NULL);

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

#if USE_PAYLOAD
  pl = new payload;
  pl->initFromFile(payloadFilename);
#endif
  printf("done\n");

  // create evComponents
  dynoSolver *s = new rungeKutta4;
  pidController *pid = new pidController;

  // initialize stuff
  cfg->init(&bs);
  s->maxSteps = 20;
  s->init(cfg);
  s->tol = 1e-5;
  pid->init(cfg);
#if USE_PAYLOAD
  pl->init(cfg);
#endif
  
  //
  // path stuff
  //
#if USE_PATH
  p = new relativePath;
  p->readParams(&parser);
  p->relPayload = pl;
#endif


  s->setController(pid);
  s->useDynamics = 1;

  cfg->gravity = 0;

  if (initializeFirst == 1) {
    cfg->initializeDynamics(); 
  }

#if USE_PAYLOAD
  cfg->updatePose();

  cfg->setLockFromEndpoint(1, 1);
  cfg->getEndPoint(0)->useAppliedForce = 0;
  cfg->getEndPoint(0)->tipForce = 0;
  cfg->getEndPoint(0)->tipTorque = 0;
  cfg->setPayload(0, pl);

  pl->alignConnectorToPose(cfg->getEndPoint(0)->xworld,
			   cfg->getEndPoint(0)->qworld, 0);
#endif
  cfg->updatePose();
  
  if (initializeFirst == 0) {
    cfg->initializeDynamics(); 
  }

  /*
  joint *jt = cfg->getChain(0)->getJoint(0);
  cfg->getChain(0)->getLink(0)->Ibody *= 0.001;
  cfg->getChain(0)->getLink(1)->Ibody *= 0.001;
  cfg->getChain(0)->getLink(0)->I *= 0.001;
  cfg->getChain(0)->getLink(1)->I *= 0.001;	
  */

  cfg->computeDynamics();
  PRINT_MATRIX(*cfg->M);
  PRINT_VECTOR(*cfg->V);
  printDynamics(cfg, 0);
  printDynamics(cfg, 1);
  printState(cfg, 6);

  for (i = 0; i < 6; i++) {
    pid->setTorqueGains(i, 0);
  }
  for (j = 0; j < cfg->numChains(); j++) {
    c = cfg->getChain(j);

    for (k = 0; k < c->numJoints(); k++) {
      joint *jt = c->getJoint(k);
      i = c->offset + k;

      pid->pos(i) = (jt->min*7 + jt->max*3)/10;
      pid->vel(i) = 0.0;

      printf("joint %d  min: %.3f max: %.3f pos: %.3f\n", i,
	     jt->min, jt->max, pid->pos(i));
      if (jt->type == joint::REVOLUTE) {
	pid->setTorqueGains(i, 100.0);
      } else {
	pid->setTorqueGains(i, 10.0);
      }
      pid->kd(i) *= 5;
    }
  }

  double t = 0;
  double actualDt;


#if USE_DISPLAY
  bs.createDisplays();

#if USE_PAYLOAD
  new payloadDisplay(pl, &bs);
#endif

#if USE_PATH
  pathDisplay pdisp(p);
  bs.scene->addChild(pdisp.sep);
#endif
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

  printf("\n\n\n\############################################################\n\n\n\n");
  while (t < 0.1) {
    //computeCGAcceleration(cfg, t);

    link *b = cfg->mech->getLink(0);
    link *l = cfg->mech->getLink(1);
    link *l2 = cfg->mech->getLink(2);
    joint *jt = cfg->mech->getJoint(0);
    svBaseContext *svb = cfg->getBase()->sv;
    svContext *sv = cfg->getChain(0)->sv;
    PRINT_VECTOR(pid->Tcmd);

    cfg->computeCG(mass, cg2);
    printf("diff %.3f %.16f\n", t, abs(cg2-cg));
    fflush(stdout);
    printDynamics(cfg, 0);
    printDynamics(cfg, 1);
    printDynamics(cfg, 2);
    printState(cfg, 9);
    actualDt = s->adaptiveStep(0.03);
    t = s->currentTime;
    double ang = abs(computeOmega(0, cfg->mech->root->Q, 1));
    /*
    printf("ang0 %g %g\n", t, ang);
    printf("x0 %g %g\n", t, b->x(2) - startx[0](2));
    printf("xdot0 %g %g\n", t, b->v(2));
    printf("xdotdot0 %g %g\n", t, svb->xDotDot->collapse(*cfg->accCmd)(2));

    k = 1;
    m = 0;
    for (i = 0; i < cfg->chains->n; i++) {
      c = cfg->getChain(i);
      for (j = 1; j < c->numLinks(); j++) {
	l = c->getLink(j);
	triple acc = c->sv->vcDot[j]->collapse(*cfg->accCmd);
	printf("x%d %g %g\n", k, t, c->getLink(j)->x(2) - startx[k](2));
	printf("xdotdot%d %g %g\n", k, t, acc(2));
	k++;
      }
      for (j = 0; j < c->numJoints(); j++) {
	printf("a%d %g %g\n", m, t, c->getJoint(j)->val - startAng[m]);
	double jointAcc = c->sv->thetaDotDot[j]->collapse(*cfg->accCmd);
	printf("adot%d %g %g\n", m, t, c->getJoint(j)->dval);
	printf("adotdot%d %g %g\n", m, t, jointAcc);
	m++;
      }
    }
    */
    if (t > 10) {
      cfg->computeDynamics();
      printDynamics(cfg, 0);
      printDynamics(cfg, 1);
      cfg->computeAccelerationFromTorque(pid->Tcmd, NULL);
      printState(cfg, 6);
      cfg->getBase()->sv->printCollapsed(*cfg->accCmd);
      for (j = 0; j < cfg->numChains(); j++) {
	cfg->getChain(j)->sv->printCollapsed(*cfg->accCmd);
      }
      exit(-1);
    }

#if 0
    triple bacc = svb->xDotDot->collapse(*cfg->accCmd);
    triple lacc = sv->vcDot[1]->collapse(*cfg->accCmd);
    triple sum = lacc*l->mass + bacc*b->mass;
    printf("sum %g %g\n", t, abs(sum));

    triple lacc2 = sv->vcDot[2]->collapse(*cfg->accCmd);
    printf("zcom %g %g\n", t, cg2(2));
    printf("x %g %g\n", t, b->x(2));
    printf("x2 %g %g\n", t, l->x(2));
    printf("v %g %g\n", t, b->v(2));
    printf("xdot %g %g\n", t, svb->xDot(2));
    printf("xdotdot %g %g\n", t, bacc(2));
    printf("lacc %g %g\n", t, lacc(2));
    printf("lacc2 %g %g\n", t, lacc2(2));
    printf("val %g %g\n", t, jt->val);
    printf("dval %g %g\n", t, jt->dval);
    printf("dval2 %g %g\n", t, sv->thetaDot[0]);

    double ddval = sv->thetaDotDot[0]->collapse(*cfg->accCmd);
    printf("ddval %g %g\n", t, ddval);

    triple vDot = sv->vDot[0]->collapse(*cfg->accCmd);
    triple omegaDot = sv->omegaDot[1]->collapse(*cfg->accCmd);
    triple vcDot = vDot + (omegaDot ^ sv->pc[1]) + 
      (sv->omega[1] ^ (sv->omega[1] ^ sv->pc[1]));
    triple vDot2 = svb->omega ^ (svb->omega ^ svb->chainPos[0]) + 
      svb->xDotDot->collapse(*cfg->accCmd) + 
      ((ddval * jt->axis) ^ (l->x - jt->pos));

    printf("vcDot: %g %g\n", t, vcDot(2));
    printf("vDot: %g %g\n", t, vDot(2));
    printf("vDot2: %g %g\n", t, vDot2(2));
    printf("vDotTerms: %g %g\n", t, sv->vDotTerms[0](2));

    triple L1 = b->I*b->omega;
    triple L2 = l->I*sv->omega[1];
    triple L3 = l2->I*sv->omega[2];
    double L = abs(L1+L2+L3);
    printf("L: %g %g\n", t, L);
#endif

#if USE_DISPLAY

#if USE_PATH
    pdisp.update();
#endif

    bs.handleXEvents();
    bs.drawScene();
#endif
  }
  cfg->computeCG(mass, cg2);
  printf("COM: %.16f %.16f %.16f\n", cg2(0), cg2(1), cg2(2));
  printf("diff2 %.3f %.16f\n", t, abs(cg2-cg));
  fflush(stdout);

  exit(-1);
  s->cleanup();
  pid->cleanup();

  delete s;
  delete pid;
  delete cfg;
  delete compDB;

  freeSVDList();
}
