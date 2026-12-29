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
//   $Id: guiControl.cxx,v 1.10 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: guiControl.cxx,v $
//   Revision 1.10  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <configuration.h>
#include <forms.h>
#include <cfgGUI.h>
#include <synDisp.h>

static FD_cfgGui *theCfgGui;
static char printBuf[4000];
static char str[200];
static int initializedDisplay = 0;
static configuration *cfg;
static synDisplay *theDisp;
static char baseName[200];
static int saveCount = 0;
static serialChain *chain = NULL;
static joint *jt = NULL;

// FINISH - guiControl - account for multiple jdims

static void setNumChains(int n) {
  printBuf[0] = 0;

  for (int i = 0; i < n; i++) {
    sprintf(str, "chain %d", i);
    strcat(printBuf, str);
    if (i < n - 1) strcat(printBuf, "|");
  }
  fl_clear_choice(theCfgGui->chainSelector);
  fl_addto_choice(theCfgGui->chainSelector, printBuf);
  fl_set_choice(theCfgGui->chainSelector, 1);
}

static void setNumJoints(int n) {
  printBuf[0] = 0;

  for (int i = 0; i < n; i++) {
    sprintf(str, "joint %d", i);
    strcat(printBuf, str);
    if (i < n - 1) strcat(printBuf, "|");
  }
  fl_clear_choice(theCfgGui->jointSelector);
  fl_addto_choice(theCfgGui->jointSelector, printBuf);
  fl_set_choice(theCfgGui->jointSelector, 1);
}

static void setCfgFilename(const char *name) {
  if (!initializedDisplay) return;
  fl_set_object_label(theCfgGui->cfgFilename, name);
  fl_check_forms();
}

static void setBasename(const char *name) {
  if (!initializedDisplay) return;
  fl_set_input(theCfgGui->basenameInput, name);
  fl_check_forms();
}

static void updateSaveCount(void) {
  sprintf(printBuf, "%d", saveCount);
  fl_set_input(theCfgGui->frameInput, printBuf);
}

static void updateJointInputText(void) {
  if (!jt) return;
  sprintf(printBuf, "%g", jt->pos(0));
  fl_set_input(theCfgGui->jointValueInput, printBuf);
}

static void updateJointSlider(void) {
  if (!jt) return;
  if (jt->limits[0])
    fl_set_slider_bounds(theCfgGui->jointSlider, jt->min(0), jt->max(0));
  else if (jt->type == joint::REVOLUTE) {
    fl_set_slider_bounds(theCfgGui->jointSlider, -M_PI, M_PI);
  }
  fl_set_slider_value(theCfgGui->jointSlider, jt->pos(0));
}

void chainSelectorCB(FL_OBJECT *obj, long) {
  int i = fl_get_choice(obj) - 1;
  if (i < isize(*cfg->chains)) {
    chain = cfg->getChain(i);
    jt = chain->getJoint(0);
    setNumJoints(isize(*chain->joints));
    updateJointSlider();
    updateJointInputText();
  }
}

void jointSelectorCB(FL_OBJECT *obj, long) {
  int i = fl_get_choice(obj) - 1;
  if (i < isize(*chain->joints)) {
    jt = chain->getJoint(i);
    updateJointSlider();
  }
}

void jointValueInputCB(FL_OBJECT *obj, long) {
  if (!jt) return;
  jt->pos(0) = atof(fl_get_input(obj));
  if (jt->limits[0]) {
    if (jt->pos(0) < jt->min(0))
      jt->pos(0) = jt->min(0);
    else if (jt->pos(0) > jt->max(0))
      jt->pos(0) = jt->max(0);
  }
  updateJointSlider();

  cfg->enforceConstraints();
  cfg->updatePose();
  theDisp->drawScene();
}

void jointSliderCB(FL_OBJECT *obj, long) {
  if (!jt) return;
  jt->pos(0) = fl_get_slider_value(obj);
  if (jt->limits[0]) {
    if (jt->pos(0) < jt->min(0))
      jt->pos(0) = jt->min(0);
    else if (jt->pos(0) > jt->max(0))
      jt->pos(0) = jt->max(0);
  }
  updateJointInputText();
  cfg->enforceConstraints();
  cfg->updatePose();
  theDisp->drawScene();
}

void basenameInputCB(FL_OBJECT *obj, long) {
  strcpy(baseName, fl_get_input(obj));
}

void frameInputCB(FL_OBJECT *obj, long) { saveCount = atoi(fl_get_input(obj)); }

void quitButtonCB(FL_OBJECT *obj, long dummy2) { exit(-1); }

void saveButtonCB(FL_OBJECT *obj, long dummy2) {
  extern void printStateVars(configuration * cfg);
  sprintf(printBuf, "%s%d", baseName, saveCount);
  theDisp->saveFrame(printBuf);
  sprintf(printBuf, "%s%d.iv", baseName, saveCount);
  theDisp->print(printBuf);
  printStateVars(cfg);
  saveCount++;
  updateSaveCount();
}

void viewpointButtonCB(FL_OBJECT *obj, long) {
  theDisp->saveViewpoint();
  theDisp->printViewpoint(stdout);
}

void initCfgGUI(int &argc, char *argv[], configuration *Cfg,
                const char *filename, const char *baseName, synDisplay *disp) {
  if (!baseName) baseName = "syn";
  cfg = Cfg;
  theDisp = disp;

  if (!formsInitialized) {
    fl_initialize(&argc, argv, "displayCfg controls", NULL, 0);
    formsInitialized = 1;
  }
  initializedDisplay = 1;

  theCfgGui = create_form_cfgGui();
  fl_show_form(theCfgGui->cfgGui, FL_PLACE_CENTER | FL_FREE_SIZE, FL_FULLBORDER,
               "displayCfg controls");

  setCfgFilename(filename);
  setBasename(baseName);
  updateSaveCount();
  updateJointInputText();
  if (isize(*cfg->chains) > 0) {
    setNumChains(isize(*cfg->chains));
    chain = cfg->getChain(0);
    jt = chain->getJoint(0);
    setNumJoints(isize(*chain->joints));
    updateJointSlider();
  } else {
    setNumChains(0);
    setNumJoints(0);
  }
  fl_check_forms();
}

void checkGUI(void) {
  if (initializedDisplay) fl_check_forms();
}
