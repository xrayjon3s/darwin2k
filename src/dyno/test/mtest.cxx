#define D2K_INTERNAL
#include <systemIncs.h>
#include <ddglobals.h>
#include <dyno.h>
#include <dynoGeometry.h>
#include <dynoGLDisp.h>

int test1(void) {
  dynoGLDisplay *disp;
  mechanism *m;
  dynamicSystem ds;
  assembly *as;

  as = new assembly;
  part *p = createBlockPart(triple(1, 1, 1), 1, NULL);
  as->addPart(p);
  as->root = p;
  m = as->connectParts(SO_ULTRASPEW);

  if (!m) {
    logError("test1");
    logPrintf("  connectParts failed\n");
    return 0;
  }
  m->printPose();

  disp = new dynoGLDisplay();
  disp->verboseLevel = SO_ULTRASPEW;

  disp->setUpScene();
  disp->addMechanism(m);
  disp->_paused = 1;

  while (1) {
    disp->updateDisplay();
  }
  return 1;
}

int main(int argc, char *argv) {
  test1();
}
