#include <systemIncs.h>
#include <log.h>
#include <synDB.h>
#include <synDisp.h>
#include <evComponent.h>
#include <paramParse.h>

DEFINE_CLASS_ID(synDisplay);
DEFINE_CLASS_ID(objDisplay);

synDisplay::synDisplay(evaluator *Ev, int Xsize, int Ysize) {
  ev = Ev; xsize = Xsize; ysize = Ysize;
  objDisplays = new ptrList(10);
  objDisplaysDirty = 0;
  verboseLevel = SO_WARNINGS;
}

synDisplay::~synDisplay(void) {
  for (int i = objDisplays->n; i >= 0; i--) {
    removeObjDisplay(getObjDisplay(i));
  }
  delete objDisplays;
}

void synDisplay::parseDisplayVariables(paramParser *p) {
  p->QGET_INT(displayPoints);
  p->QGET_INT(displayPaths);
}

void synDisplay::addObjDisplay(objDisplay *obj) {
  objDisplays->addPtr(obj);
  objDisplaysDirty = 1;
}

void synDisplay::removeObjDisplay(objDisplay *obj) {
  objDisplays->removePtr(obj);
}

// use this function to force an evComponent's display to be updated
// (e.g. scene graph or display list to be remade)
int synDisplay::updateObjDisplay(synObject *o) {
  objDisplay *od = getObjDisplay(od);
  if (od) {
    od->dirty = 1;
    objDisplaysDirty = 1;
  } else {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("synDisplay::updateObjDisplay");
      if (IS_OF_TYPE(o, evComponent, 1)) {
	evComponent *evc = (evComponent *)o;
	logPrintf("  no objDisplay found for %s %p (label = %s)\n",
		  o->className(), o, evc->label);
      } else {
	logPrintf("  no objDisplay found for %s %p (label = %s)\n",
		  o->className(), o);
      }
    }
    return 0;
  }

  return 1;
}

void synDisplay::checkObjDisplays(void) {
  if (objDisplaysDirty) {
    for (int i = 0; i < objDisplays->n; i++) {
      if (getObjDisplay(i)->dirty) getObjDisplay(i)->makeDisplay();
    }
  }
}

