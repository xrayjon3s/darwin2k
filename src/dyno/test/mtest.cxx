#define D2K_INTERNAL
#include <systemIncs.h>
#include <ddglobals.h>
#include <dynoUser.h>
#include <dynoGLDisp.h>
#include <paramParser.h>

paramParser parser;
dynamicSystem ds;
quaternion initQ;
triple initPos;
int solverVerboseLevel = 1;
int mechVerboseLevel = 1;
int dsVerboseLevel = 1;
mechanism::baseMotionType baseType = mechanism::FIXED_BASE;

int test0(void) {
  mechanism *m = NULL;
  assembly *as;

  as = new assembly;
  part *p = createSpherePart(0.5, 10, 16, 16, G_BLUE2);
  as->addPart(p);
  as->root = p;
  if ((m = as->connectParts(baseType, SO_DEBUG))) {
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    m->verboseLevel = mechVerboseLevel;

    return ds.addMechanism(m);
  }

  return 0;
}

int test1(void) {
  assembly *as;
  mechanism *m;

  as = makeElbowJoint(NULL, 0.2, 0.2, 0.5, 2700, G_BLUE1, G_BLUE2);
  if ((m = as->connectParts(baseType, SO_DEBUG))) {
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    m->verboseLevel = mechVerboseLevel;
    return ds.addMechanism(m);
  }

  return 0;
}

int test2(void) {
  assembly *as;
  mechanism *m;

  as = makeTelescopingTube(NULL, 1, 1, 1, 0.1, 0.005, 8, 8, 2700,
			   G_BLUE2, G_YELLOW2, G_BLUE2);
  if ((m = as->connectParts(baseType, SO_DEBUG))) {
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    m->verboseLevel = mechVerboseLevel;
    return ds.addMechanism(m);
  }
  return 0;
}

int test3(void) {
  assembly *as1;
  assembly *as2;
  mechanism *m;
  int error;

  as1 = makeElbowJoint(NULL, 0.2, 0.2, 0.5, 2700, G_BLUE1, G_BLUE2);
  as2 = makeElbowJoint(NULL, 0.2, 0.2, 0.5, 2700, G_BLUE1, G_BLUE2);
  as1->getConnector(1)->rotate(tmatrix::y, M_PI);
  as1->getConnector(1)->rotate(tmatrix::z, M_PI/2);
  new connection(as1->getConnector(1), as2->getConnector(0), 0, error);
  as1->merge(as2);
  delete as2;

  if ((m = as1->connectParts(baseType, SO_DEBUG))) {
    m->setPoseFromJoints(initQ, initPos);
    m->dynamicVerboseLevel = dynamicVerboseLevel;
    m->verboseLevel = mechVerboseLevel;
    return ds.addMechanism(m);
  }
  return 0;
}

int test4(void) {
  for (int x = 0; x < 4; x++) {
    for (int y = 0; y < 4; y++) {
      initPos = triple(x, y, 0);
      test3();
    }
  }
  return 1;
}

typedef int (*testfunc)(void);

testfunc testfuncs[] = {
  test0,
  test1,
  test2,
  test3,
  test4
};

int numfuncs = 5;

int main(int argc, char *argv) {
  dynoGLDisplay *disp;
  matrix M;
  vector V;
  int whichTest = numfuncs-1;
  double dt = 0.03;
  triple gravity;
  uniformField *gravityInfluence = NULL;
  int useDisplay = 1;
  int freeBase = 0;

  parser.parseFile("test.p");
  parser.GET_INT(whichTest);
  if (parser.GET_INT(freeBase)) {
    if (freeBase == 0) baseType = mechanism::FIXED_BASE;
    else baseType = mechanism::FREE_BASE;
  }
  parser.QGET_DOUBLE(dt);
  parser.QGET_INT(mechVerboseLevel);
  parser.QGET_INT(solverVerboseLevel);
  parser.QGET_INT(dsVerboseLevel);
  parser.QGET_INT(useDisplay);


  if (parser.QGET_QUATERNION(initQ)) {
    PRINT_QUATERNION(initQ);
  }
  if (parser.QGET_TRIPLE(initPos)) {
    PRINT_TRIPLE(initPos);
  }
  if (parser.QGET_TRIPLE(gravity)) {
    gravityInfluence = new uniformField(gravity);
  }
  
  if (whichTest < 0 || whichTest > numfuncs) {
    logError("main");
    logPrintf("  whichTest must be between 0 and %d, inclusive\n", 0, 
	      numfuncs-1);
    exit(-1);
  }

  if (!(testfuncs[whichTest])()) {
    logError("main");
    logPrintf("  failed to initialize\n");
    exit(-1);
  }

  ds.verboseLevel = dsVerboseLevel;
  ds.addInfluence(gravityInfluence);

  rungeKutta4 solver;
  solver.verboseLevel = solverVerboseLevel;
  solver.init(&ds);

  if (useDisplay) {
    disp = (dynoGLDisplay *)initDisplay(&ds, &parser);
    disp->_paused = 1;

    while (1) {
      disp->updateDisplay();
      logPrintf("calling adaptiveStep\n");
      solver.adaptiveStep(dt);
    }
  } else {
    solver.adaptiveStep(dt);
  }

  return 1;
}
