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
// CVS ID:
//   $Id: displayCfgGL.cxx,v 1.35 2002/01/27 06:38:34 xrayjones Exp $
//
// Change history:
//   $Log: displayCfgGL.cxx,v $
//   Revision 1.35  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.34  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.33  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <time.h>
#include <globals.h>

#include <dynamicLibs.h>
#include <dyno.h>
#include <configuration.h>
#include <synDB.h>
#include <parseCfg.h>
#include <path.h>
#include <ffController.h>
#include <dynoSolver.h>
#include <matrixAux.h>
#include <synGLDisp.h>
#include <paramParser.h>
#include <guiControl.h>
#include <pathEvaluator.h>
#include <evaluator.h>
#ifdef HAVE_XML
# include "xmlmodule.h"
#endif

int logCount = 0;
int idcount = 0;
ptrList cfgs;

void printStateVars(configuration *cfg) {
  double *state = new double[cfg->mech->stateSize];
  cfg->mech->getState(state, 0);
  logPrintf("cfg state:\n");
  for (int i = 0; i < cfg->mech->stateSize; i++) {
    logPrintf("%g\n", state[i]);
  }
  delete [] state;
}

int readState(configuration *cfg, const char *stateFile) {
  double *state = new double[cfg->mech->stateSize];
  FILE *fp = fopen(stateFile, "r");
  if (!fp) {
    logError("readState");
    logPrintf("couldn't open state file %s\n", stateFile);
    return 0;
  }
  for (int i = 0; i < cfg->mech->stateSize; i++) {
    if (fscanf(fp, "%lf", state+i) != 1) {
      logError("readState");
      logPrintf("couldn't read state variable %d of %d\n", i, 
		cfg->mech->stateSize);
      return 0;
    }
  }
  fclose(fp);
  cfg->mech->setState(state, 0);
  return 1;
}



void readCfgs(char *fname, ptrList *cfgs, componentDB *compDB) {
  int len = strlen (fname);

  if ( len > 4 && ! strcmp(fname+len-4, ".xml") ) {
#ifdef HAVE_XML
    configuration *cfg;
    cfg = d2kReadXMLConfigFile (fname, compDB);
    cfgs->addPtr(cfg);
    cfg->id = idcount++;
#else
    printf ("No support for loading XML files\n");
    exit (1);
#endif
  } else {
    configuration *cfg;
    FILE *fp = fopen(fname, "r");
  
    if (!fp) {
      printf("Couldn't open configuration file %s\n", fname);
      exit(-1);
    }
  
    while ((cfg = readConfigurationFile(fp, compDB))) {
      printf("read configuration:\n");
      writeCfg(cfg, stdout);
      cfgs->addPtr(cfg);
      cfg->id = idcount++;
      break;
    }
    if (cfgs->n == 0) {
      logPrintf("couldn't read configurations.\n");
      exit(-1);
    }
    fclose(fp);
  }
}

serialChain *getChainSelection(configuration *cfg) {
  int i;

  printf("Which chain (0-%d)? ",
	 cfg->chains->n-1);
  scanf("%d", &i);
  if (i < 0 || i >= cfg->chains->n) return NULL;
  return cfg->getChain(i);
}

joint *getJointSelection(serialChain *c) {
  int i;

  printf("Which joint (0-%d)? ",
	 c->joints->n-1);
  scanf("%d", &i);
  if (i < 0 || i >= c->joints->n) return NULL;
  return c->getJoint(i);
}

int done;

#if 0
void keypressCB(void *dummy, SoEventCallback *eventCB) {
  const SoEvent *event = eventCB->getEvent();
  synIvDisplay *bs = (synIvDisplay *)dummy;
  serialChain *c = NULL;
  joint *jt = NULL;
  int i;
  enum {CHAIN, BASE, NONE} mode = NONE;;
  configuration *cfg;
  char str[200];
  
  if (SO_KEY_PRESS_EVENT(event, P)) {
    bs->viewer->setViewing(1);
    bs->handleXEvents();
    if (cfgs.n > 1) {
      printf("Which cfg (0-%d, -1 to abort)? ", cfgs.n-1);
      fflush(stdout);
      scanf("%d", &i);
      if (i < 0 || i >= cfgs.n) return;
    } else i = 0;
    cfg = (configuration *)(cfgs.list[i]);

    if (cfg->numChains() > 0) {
      c = cfg->getChain(0);
      jt = c->getJoint(0);
      mode = CHAIN;
    }

    printf("Enter command (q to quit)\n");
    fflush(stdout);
    for (done = 0; !done; ) {
      switch(getchar()) {
      case 'w':
	sprintf(str, "cfg%d", logCount);
	bs->saveFrame(str);
	sprintf(str, "cfg%d.iv", logCount);
	bs->print(str);
	bs->saveViewpoint();
	bs->printViewpoint(stdout);
	printStateVars(cfg);
	logCount++;
	break;
      case 'x':
	done = 2;
	exit(-1);
	break;
      case 'q':
	done = 1;
	break;
      case 'c':
	if ((c = getChainSelection(cfg))) {
	  if ((jt = getJointSelection(c))) {
	    mode = CHAIN;
	  } else mode = NONE;
	} else mode = NONE;
	break;
      case 'j':
	if ((jt = getJointSelection(c))) {
	  mode = CHAIN;
	} else mode = NONE;
	break;
      case 's':
	if (mode != CHAIN) {
	  printf("Pick a chain first.\n");
	  continue;
	}
	printf("New value (%.1f-%.1f): ", 
	       (jt->type == joint::PRISMATIC ?
		jt->min : jt->min*180.0/M_PI),
	       (jt->type == joint::PRISMATIC ?
		jt->max : jt->max*180.0/M_PI));
	scanf("%lf", &jt->val);
	jt->val *= M_PI/180;
	c->updateCfgVarsFromJoints();
	cfg->updatePose();
	bs->drawScene();
	break;
      case '+':
	if (jt) {
	  jt->val += jt->type == joint::PRISMATIC ? 0.1 : 10*M_PI/180.0;
	  c->updateCfgVarsFromJoints();
	  cfg->updatePose();
	  bs->drawScene();
	} else {
	  printf("Press s to select a serial chain & joint.\n");
	}
	break;
      case '-':
	if (jt) {
	  jt->val -= jt->type == joint::PRISMATIC ? 0.1 : 10*M_PI/180.0;
	  c->updateCfgVarsFromJoints();
	  cfg->updatePose();
	  bs->drawScene();
	} else {
	  printf("Press s to select a serial chain & joint.\n");
	}
	break;
      }	       
    }
  }
}
#endif

int main(int argc, char *argv[]) {
  componentDB *compDB = NULL;
  synDisplay *synDisp;
  const char *dbfilename = "componentDB";
  const char *pfilename = "disp.p";
  const char *stateFile = "cfgState";
  int i;
  int lowDetailDisplay = 0;
  int readStateFromFile = 0;
  int useDisplay = 1;
  int displayWorldAxes = 0, 
    displayFreeAxes = 0, 
    displayPartAxes = 0, 
    displayUsedAxes = 0,
    displayCfgAxes = synDisplay::NONE;
  extern int lowDetailTubeNumSides;
  pathEvaluator *ev;

  theSynDisplay = 0; // just to force linking of libeval.a
  dynamicSystem *ds = new dynamicSystem;

  
  // for some strange and irritating reason, the GNU linker doesn't 
  // want to link in the right objects from libevalDisp.so and libctrl.so
  // even though symbols from those libraries are referenced by 
  // libsynEvalD.so.  So, we have to force it to link them by referencing
  // symbols from those libraries here.  Wonderful.  Anyone have any
  // better ideas?  
  i = pathEvaluator::staticClassID + ffController::staticClassID;

  if (argc < 2 || argc > 4) { 
    printf("usage: %s <cfg file> [<componentDB file>] [<p-file>]\n", argv[0]);
    exit(i);
  }

  // add keybd callback here

  for (i = 2; i < argc; i++) {
    if (strstr(argv[i], ".p")) {
      pfilename = argv[i];
    } else {
      dbfilename = argv[i];
    }
  }

  initializeDB(NULL);

  printf("parsing p-file %s\n", pfilename);
  paramParser ps;
  if (d2kParseFile(&ps, pfilename)) {
    if (!loadDynamicLibs(&ps, INITIALIZE_PM_TYPES)) {
      exit(-1);
    }
    if (ps.GET_DOUBLE(MECHpartConnectionDist)) {
      printf("using MECHpartConnectionDist = %g\n",
	     MECHpartConnectionDist);
    }
    if (ps.GET_DOUBLE(MECHmoduleConnectionDist)) {
      printf("using MECHmoduleConnectionDist = %g\n",
	     MECHmoduleConnectionDist);
    }
    if (ps.GET_DOUBLE(MECHjointConnectionDist)) {
      printf("using MECHjointConnectionDist = %g\n",
	     MECHjointConnectionDist);
    }
    ps.GET_INT(displayWorldAxes);
    ps.GET_INT(displayFreeAxes);
    ps.GET_INT(displayPartAxes);
    ps.GET_INT(displayUsedAxes);
    ps.GET_INT(lowDetailDisplay);
    ps.GET_INT(lowDetailTubeNumSides);
    ps.GET_INT(useDisplay);

    const char *tempStr = NULL;
    if (ps.getString("componentDBFilename", tempStr, 1)) {
      dbfilename = tempStr;
    }
    if (displayFreeAxes != 0) displayCfgAxes |= synDisplay::FREE;
    if (displayPartAxes != 0) displayCfgAxes |= synDisplay::PARTS;
    
    ps.getInt("readState", readStateFromFile);
    
    if (readStateFromFile) {
      ps.GET_STRING(stateFile);
      const char *temp = copyString(stateFile);
      stateFile = temp;
    }
    if (displayFreeAxes != 0) displayCfgAxes |= synDisplay::USED;
  } else {
    logPrintf("warning: couldn't read pfile %s\n", pfilename);
  }

  printf("parsing componentDB %s\n", dbfilename);
  compDB = parseComponentFile(dbfilename);
  if (!compDB) { 
    printf("Error(s) reading componentDB file %s\n", argv[i]);
    printf("(if none of your modules use components, don't worry about it.\n");
  }

  readCfgs(argv[1], &cfgs, compDB);
  printf("-----------done initialization-------------\n");

  for (i = 0; i < cfgs.n; i++) {
    configuration *cfg = (configuration *)(cfgs.list[i]);
    if (!cfg->init(ds)) exit(-1);
    if (readStateFromFile) {
      readState(cfg, stateFile);
    }
    if (useDisplay) {
      synDisp = initDisplay(NULL, &cfgs, &ps, argv[1]);
    }

    cfg->updateStateFromMech();
    printComponents(cfg);
    printLimits(cfg);
    logPrintf("cfg mass: %.3f\n", cfg->computeMass());
    cfg->updatePose(quaternion(0), triple(i*4, 0, 0));
  }
  if (useDisplay) {
    initCfgGUI(argc, argv, 
	       (configuration *)(cfgs.list[0]), argv[1], argv[1], synDisp);

#if 1
    synDisp->mainLoop();
#else
    while (1) {
      synDisp->updateDisplay(); 
    }
#endif
      
  }

  for (i = 0; i < cfgs.n; i++) {
    configuration *cfg = (configuration *)(cfgs.list[i]);
    delete cfg;
  }

  delete ds;

  return 0;
}
