#define D2K_INTERNAL
#include <systemIncs.h>
#include <ddglobals.h>
#include <dyno.h>
#include <dynoGeometry.h>
#include <dynoGLDisp.h>
#include <paramParser.h>

paramParser parser;

mechanism *test1(void) {
  mechanism *m = NULL;
  assembly *as;

  as = new assembly;
  part *p = createSpherePart(0.5, 10, 16, 16, G_BLUE2);
  as->addPart(p);
  as->root = p;
  if ((m = as->connectParts(SO_ULTRASPEW))) {
    m->setBaseType(mechanism::FREE_BASE);
  }
  return m;
}

mechanism *test2(void) {
  assembly *as;
  mechanism *m;

  as = makeElbowJoint(NULL, 0.2, 0.2, 0.5, 2700, G_BLUE1, G_BLUE2);
  if ((m = as->connectParts(SO_ULTRASPEW))) {
    m->setBaseType(mechanism::FREE_BASE);
  }
  return m;
}

int main(int argc, char *argv) {
  dynoGLDisplay *disp;
  mechanism *m;
  dynamicSystem ds;

  parser.parseFile("test.p");

  m = test2();
  if (!m) {
    logError("main");
    logPrintf("  failed to create mechanism\n");
    exit(-1);
  }
  m->printPose();
  m->printDynamics(0);
  m->printDynamics(1);

  disp = (dynoGLDisplay *)initDisplay(m, &parser);
  disp->_paused = 1;

  while (1) {
    disp->updateDisplay();
  }
}
