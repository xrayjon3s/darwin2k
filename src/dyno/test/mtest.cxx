#define D2K_INTERNAL
#include <systemIncs.h>
#include <ddglobals.h>
#include <dyno.h>
#include <dynoGeometry.h>
#include <dynoGLDisp.h>
#include <influence.h>
#include <paramParser.h>

paramParser parser;
dynamicSystem ds;

mechanism *test0(void) {
  mechanism *m = NULL;
  assembly *as;

  as = new assembly;
  part *p = createSpherePart(0.5, 10, 16, 16, G_BLUE2);
  as->addPart(p);
  as->root = p;
  if ((m = as->connectParts(SO_ULTRASPEW))) {
    m->setBaseType(mechanism::FREE_BASE);
  }

  ds.addInfluence(new uniformField(triple(0, 0, -9.8)));
  return m;
}

mechanism *test1(void) {
  assembly *as;
  mechanism *m;

  as = makeElbowJoint(NULL, 0.2, 0.2, 0.5, 2700, G_BLUE1, G_BLUE2);
  if ((m = as->connectParts(SO_ULTRASPEW))) {
    m->setBaseType(mechanism::FREE_BASE);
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
    m->setBaseType(mechanism::FIXED_BASE);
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
  new connection(as1->getConnector(1), as2->getConnector(0), 0, error);
  as1->merge(as2);
  delete as2;

  if ((m = as1->connectParts(SO_ULTRASPEW))) {
    m->setBaseType(mechanism::FIXED_BASE);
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
  dynamicSystem ds;
  matrix M;
  vector V;
  int whichTest = numfuncs-1;

  parser.parseFile("test.p");
  parser.GET_INT(whichTest);
  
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
  m->getDynamicEquations(&M, &V);
  m->printDynamics(0);

  disp = (dynoGLDisplay *)initDisplay(m, &parser);
  disp->_paused = 1;

  while (1) {
    disp->updateDisplay();
  }
}
