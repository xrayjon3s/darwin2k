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
//   $Id: d2kSimulatorDisp.cxx,v 1.2 2002/01/27 06:38:34 xrayjones Exp $
//
// Change history:
//   $Log: d2kSimulatorDisp.cxx,v $
//   Revision 1.2  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.1  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.13  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <evlocal.h> 
#pragma hdrstop

#include <metrics.h>
#include <d2kSimulator.h>
#include <evaluator.h>
#include <d2kSimulatorDisp.h>
#include <paramParser.h>
#include <synDisp.h>

static simDisplayGUI *gui = NULL;
static int recordFrames = 0;
static int startingFrame = 0;
static const char *animBaseName = "evalAnim";

void d2kSimulator::initDisplay(void) {
  if (!useDisplay) return;
  theSynDisplay = createSynDisplay(this);

  logPrintf("recordFrames: %d\n", recordFrames);
  if (recordFrames) {
    theSynDisplay->renderFramesToFiles(animBaseName, startingFrame);
    theSynDisplay->recording = 0;
  }

  initGUI();
}

void d2kSimulator::initGUI(void) {
  if (!useDisplay) return;
  // set up GUI
  if (!gui) gui = new simDisplayGUI(this);
  if (IS_OF_TYPE(this, evaluator, 1)) {
    evaluator *eval = (evaluator *)this;
    gui->init(&eval->metrics);
  } else {
    gui->init(NULL);
  }
  if (cfg) gui->setCfgID(cfg->id);
  gui->setPauseState(startPaused);
}

int d2kSimulator::usingDisplay(void) { 
  return useDisplay;
}

int d2kSimulator::updateGUI(void) {
  if (!useDisplay) return 0;
  if (gui) return gui->update(ds ? ds->currentTime() : 0);
  return 0;
}

void d2kSimulator::closeGUI(void) {
  if (!useDisplay) return;
  if (gui) delete gui;
  gui = NULL;
}

void d2kSimulator::setPauseState(int paused) {
  if (!useDisplay) return;
  if (gui) gui->setPauseState(paused);
}

int d2kSimulator::updateDisplay(void) {
  if (!useDisplay) return 0;
  if (updateGUI()) return 1;
  do {
    if (gui->paused) {
      if (recordFrames) theSynDisplay->recording = 0;
    } else {
      if (recordFrames) theSynDisplay->recording = 1;
      else theSynDisplay->recording = 0;
    }
    theSynDisplay->updateDisplay();
    fl_check_forms();
    if (gui->punt) return 1;
  } while (gui->paused);

  return 0;
}

void d2kSimulator::cleanupDisplay(void) {
  if (!useDisplay) return;
  if (!theSynDisplay) return;

  theSynDisplay->saveViewpoint();
  theSynDisplay->printViewpoint(logFP);

  if (verboseLevel >= SO_INFO) {
    logPrintf("deleting displays.\n");
  }
  
  delete theSynDisplay;
}

int d2kSimulator::parseDisplayVariables(paramParser *p) {
  useDisplay = 1;
  p->QGET_INT(useDisplay);
  p->QGET_INT(recordFrames);
  p->QGET_STRING(animBaseName);
  p->QGET_INT(startingFrame);
  if (recordFrames && verboseLevel >= SO_INFO) {
    logPrintf("Recording frames: basename = %s starting frame = %d\n", 
	      animBaseName);
    fflush(stdout);
  }

  if (theSynDisplay) {
    theSynDisplay->parseDisplayVariables(p);
    theSynDisplay->resetViewpoint();
    if (recordFrames) {
      theSynDisplay->renderFramesToFiles(animBaseName, startingFrame);
      theSynDisplay->recording = 0;
    }
  }
  return 1;
}

synDisplay *createSynDisplay(d2kSimulator *ev) {
  theSynDisplay = initDisplay(ev, &ev->cfgs, &theSimParser);
  return theSynDisplay;
}


static void puntButtonCB(FL_OBJECT *obj, long argument) {
  simDisplayGUI *gui = (simDisplayGUI *)argument;
  gui->punt = 1;
}

static void pauseButtonCB(FL_OBJECT *obj, long argument) {
  simDisplayGUI *gui = (simDisplayGUI *)argument;
  gui->paused = fl_get_button(gui->gui->pauseButton);
}

simDisplayGUI::~simDisplayGUI(void) {
  if (gui) {
    fl_hide_form(gui->evalGUI);
    fl_free_form(gui->evalGUI);
  }
}

void simDisplayGUI::init(ptrList *metrics) {
  int n = 1;
  char *dummy = "dummy";
  char str[200];
  int i;

  sdMetrics.clear();
  if (metrics) {
    for (i = 0; i < metrics->n; i++) {
      metric *m = (metric *)(metrics->list[i]);
      if (m->isStateDependent()) sdMetrics.addPtr(m);
    }
  }

  if (!gui) {
    if (!formsInitialized) {
      fl_initialize(&n, &dummy, "D2kSimulator", NULL, 0);
      formsInitialized = 1;
    }
    gui = create_form_evalGUI();
    fl_show_form(gui->evalGUI, FL_PLACE_CENTER|FL_FREE_SIZE,FL_FULLBORDER,
		 "D2kSimulator");
    fl_set_chart_bounds(gui->metricChart, 0.0, 1.0);
    fl_set_object_callback(gui->pauseButton, pauseButtonCB, (long)this);
    fl_set_object_callback(gui->puntButton, puntButtonCB, (long)this);
  } 

  fl_set_chart_maxnumb(gui->metricChart, 0);
  fl_clear_chart(gui->metricChart);
  fl_set_chart_maxnumb(gui->metricChart, sdMetrics.n);


  for (i = 0; i < sdMetrics.n; i++) {
    sprintf(str, "%.3s: 0.0", getMetric(i)->className());
    fl_add_chart_value(gui->metricChart, 0.0, str, i+1);
  }

  setPauseState(0);
  punt = 0;
}

void simDisplayGUI::setCfgID(int id) {
  char str[200];
  sprintf(str, "%d", id);
  fl_set_object_label(gui->cfgIDNumber, str);
  fl_check_forms();
}

int simDisplayGUI::update(double time) {
  char str[200];
  double val, lastVal, dt;
  int changed = 0;
  
  dt = time - lastUpdateTime;
  //fl_freeze_form(gui->evalGUI);
  if (time >= 0.0 && dt > 0.1 || dt < 0) {
    sprintf(str, "%.2f", time);
    fl_set_object_label(gui->timeText, str);
    changed = 1;
  }
  for (int i = 0; i < sdMetrics.n; i++) {
    stateDependentMetric *m = getMetric(i);
    if (m->len > 0) {
      val = m->val[m->len-1];
      val = (val - m->lowLimit)/(m->highLimit - m->lowLimit);
      if (m->len > 1) {
	lastVal = m->val[m->len-2];
	lastVal = (lastVal - m->lowLimit)/(m->highLimit - m->lowLimit);
	if (fabs(lastVal-val) > 0.001) changed = 1;
      } else changed = 1;
    } else {
      val = 0.0;
    }
    
    if (changed) {
      sprintf(str, "%.3s: %10g", m->className(), 
	      m->len > 0 ? m->val[m->len-1] : 0);
      fl_replace_chart_value(gui->metricChart, i+1, val, str, i+1);
    }
  }

  //fl_unfreeze_form(gui->evalGUI);
  if (changed) fl_check_forms();

  return punt;
}

void simDisplayGUI::setPauseState(int Paused) {
  paused = Paused;
  fl_set_button(gui->pauseButton, paused);
}

void simDisplayGUI::close(void) {
}



























