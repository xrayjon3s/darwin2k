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
//   $Id: pmdisplay.cxx,v 1.8 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: pmdisplay.cxx,v $
//   Revision 1.8  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <stdarg.h>
#include <pm.h>
#include <forms.h>
#include <pmViewer.h>

static FD_pmViewer *thePmViewer;
static pmObject *thePmObject;
static char label[200];
static int initializedDisplay = 0;
static char printBuf[4000];
static int ngButtonState = 0;

int closeCB(FL_FORM *dummy, void *dummy2) { return -1; }

void setNumericalInputText(FL_OBJECT *obj, const char *fmt, double num) {
  sprintf(label, fmt, num);
  fl_set_input(obj, label);
}

void clearStatusBar(void) {
  if (!initializedDisplay) return;
  fl_set_object_label(thePmViewer->statusBar, "");
  fl_check_forms();
}

void printStatusMessage(const char *fmt, ...) {
  va_list args;

  va_start(args, fmt);
  vsprintf(printBuf, fmt, args);
  logPrintf("%s\n", printBuf);
  fflush(stdout);
  fflush(logFP);

  if (initializedDisplay) {
    fl_set_object_label(thePmViewer->statusBar, printBuf);
    fl_check_forms();
  }
}

double getNumericalInputText(FL_OBJECT *obj) { return atof(fl_get_input(obj)); }

int getIntegerInputText(FL_OBJECT *obj) { return atoi(fl_get_input(obj)); }

void pmParamFilenameCB(FL_OBJECT *obj, long) {}

void evaluateCfgCB(FL_OBJECT *obj, long) {
  int cfgToEvaluate = getIntegerInputText(obj);

  thePmObject->params.evaluateIndividual = cfgToEvaluate;
}

void parameterCrossoverCB(FL_OBJECT *obj, long) {
  double newRate = getNumericalInputText(obj);

  if (newRate < 0) {
    printStatusMessage("Rate should be between 0 and 1.");
    setNumericalInputText(obj, "%.2f", thePmObject->params.xoverRate);
    return;
  }

  if (newRate + thePmObject->params.xoverRate +
          thePmObject->params.cpXoverRate >
      1.0) {
    printStatusMessage("Crossover rates should sum to < 1.0.");
    setNumericalInputText(obj, "%.2f", thePmObject->params.paramXoverRate);
  } else {
    thePmObject->params.paramXoverRate = newRate;
    thePmObject->updateOperatorProbabilities();

    printStatusMessage("Parameter crossover rate set to %.2f.",
                       thePmObject->params.paramXoverRate);
  }
}

void CPCrossoverCB(FL_OBJECT *obj, long) {
  double newRate = getNumericalInputText(obj);

  if (newRate < 0) {
    printStatusMessage("Rate should be between 0 and 1.");
    setNumericalInputText(obj, "%.2f", thePmObject->params.xoverRate);
    return;
  }

  if (newRate + thePmObject->params.xoverRate +
          thePmObject->params.paramXoverRate >
      1.0) {
    printStatusMessage("Crossover rates should sum to < 1.0.");
    setNumericalInputText(obj, "%.2f", thePmObject->params.cpXoverRate);
  } else {
    thePmObject->params.cpXoverRate = newRate;
    thePmObject->updateOperatorProbabilities();

    printStatusMessage("Commanlity-preserving crossover rate set to %.2f.",
                       thePmObject->params.cpXoverRate);
  }
}

void moduleCrossoverCB(FL_OBJECT *obj, long) {
  double newRate = getNumericalInputText(obj);

  if (newRate < 0) {
    printStatusMessage("Rate should be between 0 and 1.");
    setNumericalInputText(obj, "%.2f", thePmObject->params.xoverRate);
    return;
  }

  if (newRate + thePmObject->params.paramXoverRate +
          thePmObject->params.cpXoverRate >
      1.0) {
    printStatusMessage("Crossover rates should sum to < 1.0.");
    setNumericalInputText(obj, "%.2f", thePmObject->params.xoverRate);
  } else {
    thePmObject->params.xoverRate = newRate;
    thePmObject->updateOperatorProbabilities();
    printStatusMessage("Module crossover rate set to %.2f.",
                       thePmObject->params.xoverRate);
  }
}

int updateRate(FL_OBJECT *obj, double &rate) {
  double newRate = getNumericalInputText(obj);

  if (newRate > 1.0 || newRate < 0.0) {
    printStatusMessage("Rate should be between 0 and 1.");
    setNumericalInputText(obj, "%.2f", rate);
    return 0;
  }

  rate = newRate;
  return 1;
}

void deletionRateCB(FL_OBJECT *obj, long) {
  if (updateRate(obj, thePmObject->params.deletionRate)) {
    thePmObject->updateOperatorProbabilities();
    printStatusMessage("Deletion rate set to %.2f.",
                       thePmObject->params.deletionRate);
  }
}

void insertionRateCB(FL_OBJECT *obj, long) {
  if (updateRate(obj, thePmObject->params.insertionRate)) {
    thePmObject->updateOperatorProbabilities();
    printStatusMessage("Insertion rate set to %.2f.",
                       thePmObject->params.insertionRate);
  }
}

void replacementRateCB(FL_OBJECT *obj, long) {
  if (updateRate(obj, thePmObject->params.replacementRate)) {
    thePmObject->updateOperatorProbabilities();
    printStatusMessage("Replacement rate set to %.2f.",
                       thePmObject->params.replacementRate);
  }
}

void parameterMutationCB(FL_OBJECT *obj, long) {
  if (updateRate(obj, thePmObject->params.paramMutationRate)) {
    thePmObject->updateOperatorProbabilities();
    printStatusMessage("Parameter mutation rate set to %.2f.",
                       thePmObject->params.paramMutationRate);
  }
}

void attachmentMutationCB(FL_OBJECT *obj, long) {
  if (updateRate(obj, thePmObject->params.attMutationRate)) {
    thePmObject->updateOperatorProbabilities();
    printStatusMessage("Attachment mutation rate set to %.2f.",
                       thePmObject->params.attMutationRate);
  }
}

void permutationCB(FL_OBJECT *obj, long) {
  if (updateRate(obj, thePmObject->params.permutationRate)) {
    thePmObject->updateOperatorProbabilities();
    printStatusMessage("Permutation rate set to %.2f.",
                       thePmObject->params.permutationRate);
  }
}

void nextGroupButtonCB(FL_OBJECT *obj, long) {
  ngButtonState++;
  if (ngButtonState == 1) {
    printStatusMessage("Click next group button again to confirm");
  } else if (ngButtonState == 2) {
    if (thePmObject->pdb->selectionMode == populationDB::req &&
        thePmObject->pdb->numFeasible > 0) {
      advanceToNextGroup(thePmObject);
    } else {
      printStatusMessage("Not using RP, or no feasible cfgs");
    }
    ngButtonState = 0;
  } else {
    printStatusMessage("Bad status: %d\n", ngButtonState);
    ngButtonState = 0;
  }
}

void previousButtonCB(FL_OBJECT *obj, long) {
  if (isize(*thePmObject->pdb->cfgs) < 1) return;

  cfgRecord *r =
      thePmObject->pdb->getCfgRecByID(thePmObject->params.evaluateIndividual);
  int index;

  if (r)
    index = (r->index - 1) % isize(*thePmObject->pdb->cfgs);
  else
    index = 0;

  r = thePmObject->pdb->getCfgRec(index);
  if (r) thePmObject->params.evaluateIndividual = r->cfg->id;

  setNumericalInputText(thePmViewer->evaluateCfgInput, "%.0f", r->cfg->id);
}

void nextButtonCB(FL_OBJECT *obj, long) {
  if (isize(*thePmObject->pdb->cfgs) < 1) return;

  cfgRecord *r =
      thePmObject->pdb->getCfgRecByID(thePmObject->params.evaluateIndividual);
  int index;

  if (r)
    index = (r->index + 1) % isize(*thePmObject->pdb->cfgs);
  else
    index = 0;

  r = thePmObject->pdb->getCfgRec(index);
  if (r) thePmObject->params.evaluateIndividual = r->cfg->id;

  setNumericalInputText(thePmViewer->evaluateCfgInput, "%.0f", r->cfg->id);
}

void viewFitnessCB(FL_OBJECT *, long) {
  char str[200];
  sprintf(str, "pop%d.l", thePmObject->currentIndividual);
  thePmObject->pdb->writePopulation(str);
  printStatusMessage("wrote %s\n", str);
}

void initDisplay(int argc, char *argv[], pmObject *obj,
                 const char *paramFilename) {
  if (!obj->params.useDisplay) return;

  if (!formsInitialized) {
    fl_initialize(&argc, argv, "PM Viewer", NULL, 0);
    formsInitialized = 1;
  }
  initializedDisplay = 1;

  thePmObject = obj;
  thePmViewer = create_form_pmViewer();

  fl_set_form_atclose(thePmViewer->pmViewer, closeCB, NULL);

  fl_set_object_label(thePmViewer->pmParamFilenameText, paramFilename);

  setNumericalInputText(thePmViewer->CPCrossoverInput, "%.2f",
                        obj->params.cpXoverRate);

  setNumericalInputText(thePmViewer->parameterCrossoverInput, "%.2f",
                        obj->params.paramXoverRate);

  setNumericalInputText(thePmViewer->moduleCrossoverInput, "%.2f",
                        obj->params.xoverRate);

  setNumericalInputText(thePmViewer->deletionRateInput, "%.2f",
                        obj->params.deletionRate);

  setNumericalInputText(thePmViewer->insertionRateInput, "%.2f",
                        obj->params.insertionRate);

  setNumericalInputText(thePmViewer->replacementRateInput, "%.2f",
                        obj->params.replacementRate);

  setNumericalInputText(thePmViewer->attachmentMutationInput, "%.2f",
                        obj->params.attMutationRate);

  setNumericalInputText(thePmViewer->parameterMutationInput, "%.2f",
                        obj->params.paramMutationRate);

  setNumericalInputText(thePmViewer->permutationInput, "%.2f",
                        obj->params.permutationRate);

  fl_show_form(thePmViewer->pmViewer, FL_PLACE_CENTER | FL_FREE_SIZE,
               FL_FULLBORDER, "PM Viewer");
}

void checkDisplay(void) {
  if (initializedDisplay) fl_check_forms();
}
