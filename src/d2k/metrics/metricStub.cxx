#include <systemIncs.h>
#include <synObject.h>
#include <metric.h>

const char *modeNames[] = {
  "min",
  "max",
  "average",
  "RMS",
  "integral"
};


const char *metricModeName(stateDependentMetric::statMode m) {
  return modeNames[m];
}

DEFINE_CLASS_ID(metric);
DEFINE_CLASS_ID(stateDependentMetric);
DEFINE_CLASS_ID(timeMetric);
DEFINE_CLASS_ID(massMetric);
DEFINE_CLASS_ID(taskCompletionMetric);
DEFINE_CLASS_ID(pathCompletionMetric);
DEFINE_CLASS_ID(dynamicPathCompletionMetric);
DEFINE_CLASS_ID(actuatorSaturationMetric);
DEFINE_CLASS_ID(continuousSaturationMetric);
DEFINE_CLASS_ID(peakTorqueMetric);
DEFINE_CLASS_ID(linkDeflectionMetric);
DEFINE_CLASS_ID(peakVelocityMetric);
DEFINE_CLASS_ID(positionErrorMetric);
DEFINE_CLASS_ID(rotationErrorMetric);
DEFINE_CLASS_ID(powerMetric);
DEFINE_CLASS_ID(stabilityMetric);
DEFINE_CLASS_ID(collisionMetric);

void applyMetrics(ptrList *metrics, evaluator *ev,
		  int applyStatic, int applySD) {}

void resetMetrics(ptrList *metrics) {}
void applySDMetrics(ptrList *metrics, evaluator *ev) {}
void metric::print(FILE *fp) {}
void stateDependentMetric::print(FILE *fp) {}
double metric::getStdVal(void) { return 0; }
stateDependentMetric::stateDependentMetric(void) {}
stateDependentMetric::~stateDependentMetric(void) {}
void stateDependentMetric::addVal(double v, double t) {}
void stateDependentMetric::computeStats(void) {}
double stateDependentMetric::getVal(void) { return 0; }
double stateDependentMetric::getStdVal(void) { return 0; }
void timeMetric::evaluate(evaluator *ev) {}
void massMetric::evaluate(evaluator *ev) {}
void pathCompletionMetric::evaluate(evaluator *ev) {}
double pathCompletionMetric::getVal(void) { return 0; }
double pathCompletionMetric::getStdVal(void) { return 0; }
void peakTorqueMetric::evaluate(evaluator *ev) {}
void peakVelocityMetric::evaluate(evaluator *ev) {}
void powerMetric::evaluate(evaluator *ev) {}
void stabilityMetric::evaluate(evaluator *ev) {}
void rotationErrorMetric::evaluate(evaluator *ev) {}
void positionErrorMetric::evaluate(evaluator *ev) {}
actuatorSaturationMetric::actuatorSaturationMetric(void) {}
actuatorSaturationMetric::~actuatorSaturationMetric(void) {}
void actuatorSaturationMetric::evaluate(evaluator *ev) {}
void actuatorSaturationMetric::computeStats(void) {}
void actuatorSaturationMetric::reset(void) {}
continuousSaturationMetric::continuousSaturationMetric(void) {}
continuousSaturationMetric::~continuousSaturationMetric(void) {}
void continuousSaturationMetric::evaluate(evaluator *ev) {}
void continuousSaturationMetric::computeStats(void) {}
void continuousSaturationMetric::reset(void) {}
void linkDeflectionMetric::evaluate(evaluator *ev) {}
void collisionMetric::evaluate(evaluator *ev) {}

