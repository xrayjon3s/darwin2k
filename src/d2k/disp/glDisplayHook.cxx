#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <paramParser.h>
#include <darwin2k.h>
#include <metric.h>
#include <paramParser.h>
#include <glDisplayHook.h>
#include <synDisp.h>

static simDisplayGUI *gui = NULL;
static int recordFrames = 0;
static int startingFrame = 0;
static const char *animBaseName = "evalAnim";

DEFINE_CLASS_ID(glDisplayHook);

int glDisplayHook::readParams(paramParser *p) {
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

void glDisplayHook::setPauseState(int paused) {
  if (gui) gui->setPauseState(paused);
}

synDisplay *createSynDisplay(d2kSimulator *sim) {
  theSynDisplay = initDisplay(sim, &sim->cfgs, &theSimParser);
  return theSynDisplay;
}

int glDisplayHook::init(std::vector<configuration *> *Cfgs) {
  theSynDisplay = createSynDisplay(sim);

  logPrintf("recordFrames: %d\n", recordFrames);
  if (recordFrames) {
    theSynDisplay->renderFramesToFiles(animBaseName, startingFrame);
    theSynDisplay->recording = 0;
  }

  initGUI();
  return 1;
}

int glDisplayHook::update(int &violated) {
  violated = 0;

  if (updateGUI()) {
    violated = 1;
    return 1;
  }
  do {
    if (gui->paused) {
      if (recordFrames) theSynDisplay->recording = 0;
    } else {
      if (recordFrames)
        theSynDisplay->recording = 1;
      else
        theSynDisplay->recording = 0;
    }
    theSynDisplay->updateDisplay();
    fl_check_forms();
    if (gui->punt) return 1;
  } while (gui->paused);

  return 1;
}

int glDisplayHook::cleanup(void) {
  if (!theSynDisplay) return 1;

  theSynDisplay->saveViewpoint();
  theSynDisplay->printViewpoint(logFP);

  if (verboseLevel >= SO_INFO) {
    logPrintf("deleting displays.\n");
  }

  delete theSynDisplay;
  return 1;
}

int glDisplayHook::initGUI(void) {
  // set up GUI
  if (!gui) gui = new simDisplayGUI(sim);
  if (IS_OF_TYPE(this, evaluator, 1)) {
    evaluator *eval = (evaluator *)this;
    gui->init(&eval->metrics);
  } else {
    gui->init(NULL);
  }
  if (cfg) gui->setCfgID(cfg->id);
  gui->setPauseState(startPaused);

  return 1;
}

int glDisplayHook::updateGUI(void) {
  if (gui) return gui->update(sim->ds ? sim->ds->currentTime() : 0);
  return 0;
}

int glDisplayHook::closeGUI(void) { return 1; }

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

void simDisplayGUI::init(std::vector<metric *> *metrics) {
  int n = 1;
  char *dummy = "dummy";
  char str[200];
  int i;

  sdMetrics.clear();
  if (metrics) {
    for (i = 0; i < isize(*metrics); i++) {
      metric *m = (*metrics)[i];
      if (m->isStateDependent()) sdMetrics.push_back(m);
    }
  }

  if (!gui) {
    if (!formsInitialized) {
      fl_initialize(&n, &dummy, "D2kSimulator", NULL, 0);
      formsInitialized = 1;
    }
    gui = create_form_evalGUI();
    fl_show_form(gui->evalGUI, FL_PLACE_CENTER | FL_FREE_SIZE, FL_FULLBORDER,
                 "D2kSimulator");
    fl_set_chart_bounds(gui->metricChart, 0.0, 1.0);
    fl_set_object_callback(gui->pauseButton, pauseButtonCB, (long)this);
    fl_set_object_callback(gui->puntButton, puntButtonCB, (long)this);
  }

  fl_set_chart_maxnumb(gui->metricChart, 0);
  fl_clear_chart(gui->metricChart);
  fl_set_chart_maxnumb(gui->metricChart, isize(sdMetrics));

  for (i = 0; i < isize(sdMetrics); i++) {
    sprintf(str, "%.3s: 0.0", getMetric(i)->className());
    fl_add_chart_value(gui->metricChart, 0.0, str, i + 1);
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
  // fl_freeze_form(gui->evalGUI);
  if (time >= 0.0 && dt > 0.1 || dt < 0) {
    sprintf(str, "%.2f", time);
    fl_set_object_label(gui->timeText, str);
    changed = 1;
  }
  for (int i = 0; i < isize(sdMetrics); i++) {
    stateDependentMetric *m = getMetric(i);
    if (m->len > 0) {
      val = m->val[m->len - 1];
      val = (val - m->lowLimit) / (m->highLimit - m->lowLimit);
      if (m->len > 1) {
        lastVal = m->val[m->len - 2];
        lastVal = (lastVal - m->lowLimit) / (m->highLimit - m->lowLimit);
        if (fabs(lastVal - val) > 0.001) changed = 1;
      } else
        changed = 1;
    } else {
      val = 0.0;
    }

    if (changed) {
      sprintf(str, "%.3s: %10g", m->className(),
              m->len > 0 ? m->val[m->len - 1] : 0);
      fl_replace_chart_value(gui->metricChart, i + 1, val, str, i + 1);
    }
  }

  // fl_unfreeze_form(gui->evalGUI);
  if (changed) fl_check_forms();

  return punt;
}

void simDisplayGUI::setPauseState(int Paused) {
  paused = Paused;
  fl_set_button(gui->pauseButton, paused);
}

void simDisplayGUI::close(void) {}

int glDisplayInitInternal(void) {
  ADD_DB_TYPE(d2kComponent, glDisplayHook, NULL);
  return 1;
}

extern "C" {
int glDisplayInit(void) { return glDisplayInitInternal(); }
}
