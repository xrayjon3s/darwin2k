#define D2K_INTERNAL
#include <systemIncs.h>
#include <ddglobals.h>
#include <dynoUser.h>
#include <dynoGLDisp.h>
#include <paramParser.h>

paramParser parser;
dynamicSystem ds;
int freeBase = 1;

mechanism *test0(void) {
  mechanism *m = NULL;
  assembly *as;

  as = new assembly;
  part *p = createSpherePart(0.5, 10, 16, 16, G_BLUE2);
  as->addPart(p);
  as->root = p;
  if ((m = as->connectParts(SO_DEBUG))) {
    if (freeBase) m->setBaseType(mechanism::FREE_BASE);
    else m->setBaseType(mechanism::FIXED_BASE);
  }
  m->dynamicVerboseLevel = SO_SUPER_ULTRA_MEGA_TURBO_SPEW;

  return m;
}

mechanism *test1(void) {
  assembly *as;
  mechanism *m;

  as = makeElbowJoint(NULL, 0.2, 0.2, 0.5, 2700, G_BLUE1, G_BLUE2);
  if ((m = as->connectParts(SO_ULTRASPEW))) {
    if (freeBase) m->setBaseType(mechanism::FREE_BASE);
    else m->setBaseType(mechanism::FIXED_BASE);
  }
  //m->getJoint(0)->vel(0) = 1;
  return m;
}

mechanism *test2(void) {
  assembly *as;
  mechanism *m;

  as = makeTelescopingTube(NULL, 1, 1, 1, 0.1, 0.005, 8, 8, 2700,
			   G_BLUE2, G_YELLOW2, G_BLUE2);
  if ((m = as->connectParts(SO_ULTRASPEW))) {
    if (freeBase) m->setBaseType(mechanism::FREE_BASE);
    else m->setBaseType(mechanism::FIXED_BASE);
  }
  return m;
}

mechanism *test3(void) {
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

  if ((m = as1->connectParts(SO_ULTRASPEW))) {
    if (freeBase) m->setBaseType(mechanism::FREE_BASE);
    else m->setBaseType(mechanism::FIXED_BASE);
  }
  return m;
}

typedef mechanism *(*testfunc)(void);

testfunc testfuncs[4] = {
  test0,
  test1,
  test2,
  test3
};

int numfuncs = 4;

int main(int argc, char *argv) {
  dynoGLDisplay *disp;
  mechanism *m;
  matrix M;
  vector V;
  int whichTest = numfuncs-1;
  double dt = 0.03;
  triple gravity, initPos;
  uniformField *gravityInfluence = NULL;
  quaternion initQ;
  int solverVerboseLevel;
  int mechVerboseLevel;
  int dsVerboseLevel;

  parser.parseFile("test.p");
  parser.GET_INT(whichTest);
  parser.GET_INT(freeBase);
  parser.QGET_DOUBLE(dt);
  parser.QGET_INT(mechVerboseLevel);
  parser.QGET_INT(solverVerboseLevel);
  parser.QGET_INT(dsVerboseLevel);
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

  m = (testfuncs[whichTest])();
  if (!m) {
    logError("main");
    logPrintf("  failed to create mechanism\n");
    exit(-1);
  }
  if (!ds.addMechanism(m)) {
    logError("main");
    logPrintf("  couldn't add mech\n");
    exit(-1);
  }
  m->setPoseFromJoints(initQ, initPos);
  m->dynamicVerboseLevel = dynamicVerboseLevel;
  m->verboseLevel = mechVerboseLevel;

  ds.verboseLevel = dsVerboseLevel;
  ds.addInfluence(gravityInfluence);

  disp = (dynoGLDisplay *)initDisplay(m, &parser);
  disp->_paused = 1;

  rungeKutta4 solver;
  solver.verboseLevel = solverVerboseLevel;
  solver.init(&ds);

  while (1) {
    disp->updateDisplay();
    logPrintf("calling adaptiveStep\n");
    solver.adaptiveStep(dt);
  }
}
