// The commands of d2k. See docs/agents.md.

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <darwin2k.h>
#include <componentDB.h>
#include <ddRandom.h>
#include <jsonReader.h>
#include <parseCfg.h>

#include <cfgEvaluation.h>
#include <commands.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

using json::Array;
using json::Object;
using json::Reader;
using json::Value;

namespace {

// JSON has no infinity or NaN.
Value number(double d) { return std::isfinite(d) ? Value(d) : Value(); }

Array array(const triple &t) {
  Array a;
  for (int i = 0; i < 3; i++) a.push_back(number(t[i]));
  return a;
}

Array array(const quaternion &q) {
  return {number(q.w()), number(q.x()), number(q.y()), number(q.z())};
}

/// Reads the component database of theSimParser's file, if it has one.
std::unique_ptr<componentDB> readSimComponents(void) {
  const Reader reader = theSimParser.root().optionalChild("componentDB");
  if (!reader.exists()) return nullptr;
  auto db = std::make_unique<componentDB>(reader);
  return theSimParser.reportErrors() ? std::move(db) : nullptr;
}

/** Reads a parameter file, or a file that only has a component database: loads
 * its plugins, and reads the component database and the settings that change
 * robots. */
bool readRequestParams(const Reader &reader, std::unique_ptr<componentDB> *db) {
  std::string name;
  if (!reader.exists()) return true;
  if (!reader.read(&name)) return false;
  bool ok = d2kParseFile(&theSimParser, name.c_str());
  const Reader root = theSimParser.root();
  if (ok && root.optionalChild("libraries").exists()) {
    ok = loadDynamicLibs(&theSimParser, INITIALIZE_EVAL_TYPES);
  }
  if (ok && (root.optionalChild("d2kSimulator").exists() ||
             root.optionalChild("evaluator").exists())) {
    d2kSimulator sim;
    ok = sim.readParams(name.c_str());
  }
  if (ok) {
    *db = readSimComponents();
    ok = theSimParser.ok();
  }
  if (!ok) reader.addError("could not read " + name + "; see the messages");
  return ok;
}

//////////////////////////////////////////////////////////////////////
//
// types
//
//////////////////////////////////////////////////////////////////////

const char *moduleTypeName(const module &m) {
  switch (m.type()) {
    case module::BASE:
      return "base";
    case module::TOOL:
      return "tool";
    case module::LINK:
      return "link";
    case module::JOINT:
      return "joint";
  }
  return "";
}

Object describeModule(const module &m) {
  Object o{{"class", m.className()}, {"type", moduleTypeName(m)}};
  if (m.requiresContext()) o.set("requiresContext", true);
  Array params;
  const paramSpec *spec = m.getParamSpec();
  for (; spec && spec->name; spec++) {
    Object p;
    const std::string unit = spec->unit ? spec->unit : "";
    p.set("name", unit.empty() ? spec->name : spec->name + ("_" + unit));
    if (spec->description) p.set("description", spec->description);
    if (spec->componentClassName) {
      p.set("componentClass", spec->componentClassName);
    } else {
      p.set("default", number(spec->default_val));
    }
    params.push_back(std::move(p));
  }
  o.set("params", std::move(params));
  Array connectors;
  const connectorSpec *c = m.getConnectorSpec();
  for (; c && c->name; c++) {
    connectors.push_back(
        Object{{"name", c->name},
               {"description", c->description ? c->description : ""}});
  }
  o.set("connectors", std::move(connectors));
  return o;
}

Value listModules(const Reader &request) {
  std::unique_ptr<componentDB> db;
  if (!readRequestParams(request.optionalChild("params"), &db)) return Value();
  std::string wanted;
  request.getOptional("class", &wanted);
  Array modules;
  for (int i = 0; i < numModuleTypes(); i++) {
    dbClassEntry *entry = moduleDBList->getEntry(i);
    if (!wanted.empty() && wanted != entry->nameFunc()) continue;
    const std::unique_ptr<module> m((module *)entry->constructorCover());
    modules.push_back(describeModule(*m));
  }
  if (modules.empty()) {
    request.child("class").addError("unknown module class \"" + wanted + "\"");
    return Value();
  }
  return Object{{"modules", std::move(modules)}};
}

Value listTypes(const Reader &request) {
  std::unique_ptr<componentDB> db;
  if (!readRequestParams(request.optionalChild("params"), &db)) return Value();
  Object types;
  for (int i = 0; i < theSynDB.numDBClasses(); i++) {
    dbClassList *list = theSynDB.getClassDB(i);
    Array names;
    for (int j = 0; j < list->numEntries(); j++) {
      names.push_back(list->getEntry(j)->nameFunc());
    }
    types.set(list->objTypeName, std::move(names));
  }
  return types;
}

//////////////////////////////////////////////////////////////////////
//
// configurations
//
//////////////////////////////////////////////////////////////////////

typedef std::vector<std::unique_ptr<configuration>> cfgList;

/** Reads a configuration from a request: either the name of a file, or an
 * object with the same contents. In a file with several configurations, 'id'
 * selects one; otherwise, it is the first. */
std::unique_ptr<configuration> readRequestCfg(const Reader &reader,
                                              const componentDB *db,
                                              const int *id) {
  Value value;
  if (!reader.read(&value)) return nullptr;
  if (!value.isString()) return readCfg(reader, db);

  cfgList cfgs = readConfigurations(value.asString().c_str(), db,
                                    [](const Reader &r, int) {
                                      // in files of the population manager
                                      r.optionalChild("fitness").markUsed();
                                      r.optionalChild("instances").markUsed();
                                    });
  if (cfgs.empty()) {
    reader.addError("could not read " + value.asString() +
                    "; see the messages");
    return nullptr;
  }
  if (!id) return std::move(cfgs.front());
  for (auto &cfg : cfgs) {
    if (cfg->id == *id) return std::move(cfg);
  }
  reader.addError(value.asString() + " has no configuration with the id " +
                  std::to_string(*id));
  return nullptr;
}

Value listComponents(const Reader &request) {
  std::unique_ptr<componentDB> db;
  const Reader params = request.child("params");
  if (!readRequestParams(params, &db)) return Value();
  if (!db) {
    params.addError("the file has no componentDB");
    return Value();
  }
  Array components, contexts;
  for (int i = 0; i < db->numComponents(); i++) {
    const component *c = db->getComponent(i);
    components.push_back(Object{{"class", c->className()}, {"name", c->name}});
  }
  for (int i = 0; i < db->numContexts(); i++) {
    const componentContext *context = db->getContext(i);
    Array lists;
    for (int j = 0; j < context->numLists(); j++) {
      Array names;
      for (const component *c : context->getList(j)->components) {
        names.push_back(c->name);
      }
      lists.push_back(std::move(names));
    }
    contexts.push_back(
        Object{{"name", context->ctxName}, {"choices", std::move(lists)}});
  }
  return Object{{"components", std::move(components)},
                {"contexts", std::move(contexts)}};
}

const char *jointTypeName(const joint &jt) {
  switch (jt.type) {
    case joint::FIXED:
      return "fixed";
    case joint::PRISMATIC:
      return "prismatic";
    case joint::REVOLUTE:
      return "revolute";
    case joint::PLANAR:
      return "planar";
    default:
      return "other";
  }
}

Array describeJoints(const configuration &cfg) {
  Array joints;
  for (int k = 0; k < cfg.mech->numJoints(); k++) {
    const joint *jt = cfg.mech->getJoint(k);
    for (int i = 0; i < jt->dim(); i++) {
      Object o{{"type", jointTypeName(*jt)},
               {"unit", jt->type == joint::REVOLUTE ? "rad" : "m"}};
      if (jt->owner && IS_OF_TYPE(jt->owner, module, 1)) {
        o.set("module", ((module *)jt->owner)->className());
      }
      if (jt->useLimits(i)) {
        o.set("min", number(jt->min(i)));
        o.set("max", number(jt->max(i)));
      }
      o.set("position", number(jt->pos(i)));
      joints.push_back(std::move(o));
    }
  }
  return joints;
}

/// of the robot where it is now
Object boundingBox(const mechanism &mech) {
  triple low(1e30, 1e30, 1e30), high(-1e30, -1e30, -1e30);
  for (int i = 0; i < mech.numLinks(); i++) {
    const link *l = mech.getLink(i);
    for (const mpoly *mp : l->mpolyList) {
      for (const auto &pt : mp->pts) {
        const triple v = l->T(pt);
        for (int k = 0; k < 3; k++) {
          low[k] = std::min(low[k], v[k]);
          high[k] = std::max(high[k], v[k]);
        }
      }
    }
  }
  if (low[0] > high[0]) return Object();
  return Object{{"min_m", array(low)}, {"max_m", array(high)}};
}

triple endPointPosition(const endPointRec &pt) {
  return pt.l->T(pt.tool->xlink);
}

Object describeCfg(const configuration &cfg) {
  Object o;
  if (!cfg.label.empty()) o.set("label", cfg.label);
  double mass;
  triple center;
  cfg.computeCG(mass, center);
  Array modules, endPoints;
  for (int i = 0; i < cfg.numModules(); i++) {
    modules.push_back(cfg.getModule(i)->className());
  }
  for (int i = 0; i < cfg.numEndPoints(); i++) {
    endPoints.push_back(
        Object{{"position_m", array(endPointPosition(*cfg.getEndPoint(i)))}});
  }
  o.set("mass_kg", number(mass));
  o.set("centerOfMass_m", array(center));
  o.set("boundingBox", boundingBox(*cfg.mech));
  o.set("degreesOfFreedom", cfg.numDOFs);
  o.set("links", cfg.mech->numLinks());
  o.set("joints", describeJoints(cfg));
  o.set("endPoints", std::move(endPoints));
  o.set("modules", std::move(modules));
  return o;
}

/// Reads 'configuration' with the help of 'params' and 'id'.
std::unique_ptr<configuration> readOnlyCfg(const Reader &request,
                                           std::unique_ptr<componentDB> *db) {
  if (!readRequestParams(request.optionalChild("params"), db)) {
    return nullptr;
  }
  int id = 0;
  const bool hasId = request.getOptional("id", &id);
  return readRequestCfg(request.child("configuration"), db->get(),
                        hasId ? &id : nullptr);
}

Value readConfiguration(const Reader &request) {
  std::unique_ptr<componentDB> db;
  const auto cfg = readOnlyCfg(request, &db);
  return cfg ? cfgToJson(*cfg) : Value();
}

Value check(const Reader &request) {
  std::unique_ptr<componentDB> db;
  dynamicSystem ds;  // has to outlive the configuration
  const auto cfg = readOnlyCfg(request, &db);
  if (!cfg) return Value();

  if (!cfg->init(&ds)) {
    request.child("configuration")
        .addError("the modules don't make a working robot; see the messages");
    return Value();
  }
  cfg->updatePose();
  return describeCfg(*cfg);
}

//////////////////////////////////////////////////////////////////////
//
// recording of motion
//
//////////////////////////////////////////////////////////////////////

Object robotState(const configuration &cfg, bool links) {
  const mechanism &mech = *cfg.mech;
  const link *root = mech.root;
  double mass;
  triple center;
  cfg.computeCG(mass, center);
  Object o{{"position_m", array(root->x)},
           {"orientation", array(root->Q)},
           {"velocity_m_per_s", array(root->v)},
           {"centerOfMass_m", array(center)}};
  Array positions, velocities, endPoints;
  for (int k = 0; k < mech.numJoints(); k++) {
    const joint *jt = mech.getJoint(k);
    for (int i = 0; i < jt->dim(); i++) {
      positions.push_back(number(jt->pos(i)));
      velocities.push_back(number(jt->vel(i)));
    }
  }
  o.set("jointPositions", std::move(positions));
  o.set("jointVelocities", std::move(velocities));
  for (int i = 0; i < cfg.numEndPoints(); i++) {
    endPoints.push_back(array(endPointPosition(*cfg.getEndPoint(i))));
  }
  o.set("endPoints_m", std::move(endPoints));
  if (links) {
    Array all;
    for (int i = 0; i < mech.numLinks(); i++) {
      const link *l = mech.getLink(i);
      all.push_back(
          Object{{"position_m", array(l->x)}, {"orientation", array(l->Q)}});
    }
    o.set("links", std::move(all));
  }
  return o;
}

/// Samples the state of the robots at regular intervals.
class recorder {
 public:
  double interval = 0;  // 0: don't record
  bool links = false;
  Array samples;

  void readParams(const Reader &request) {
    request.getOptional("interval_s", &interval);
    request.getOptional("links", &links);
    if (interval < 0) {
      request.child("interval_s").addError("must not be negative");
    }
  }

  void update(const d2kSimulator &sim) {
    const double time = sim.ds->currentTime();
    // Evaluators can simulate several times, each from 0.
    if (time < last) {
      next = time;
      run++;
    }
    last = time;
    if (interval <= 0 || time < next - 1e-9) return;
    next = time + interval;
    add(sim);
  }

  void add(const d2kSimulator &sim) {
    Array robots;
    for (const configuration *cfg : sim.cfgs) {
      robots.push_back(robotState(*cfg, links));
    }
    samples.push_back(Object{{"run", run},
                             {"time_s", sim.ds->currentTime()},
                             {"robots", std::move(robots)}});
    last = sim.ds->currentTime();
  }

 private:
  int run = 0;
  double next = 0, last = 0;
};

recorder theRecorder;

}  // namespace

/** Takes the place of the display in parameter files that have one. Evaluators
 * update it after each step. */
class glDisplayHook : public d2kDisplayHook {
 public:
  MAKE_COVER_FUNCTIONS(glDisplayHook);
  DECLARE_PARENT_CLASS(d2kDisplayHook);

  virtual int readParams(paramParser *p) {
    d2kDisplayHook::readParams(p);
    p->markUsed();
    return 1;
  }
  virtual int update(int &violated) {
    violated = 0;
    theRecorder.update(*sim);
    return 1;
  }
  virtual int usingDisplay(void) { return 0; }
};

DEFINE_CLASS_ID(glDisplayHook);

extern "C" {
// Parameter files name this function for lookup at run time.
int glDisplayInit(void) { return 1; }
}

namespace {

//////////////////////////////////////////////////////////////////////
//
// simulation
//
//////////////////////////////////////////////////////////////////////

template <class T>
std::unique_ptr<T> withRecorder(std::unique_ptr<T> sim) {
  if (!sim) return sim;
  if (!sim->display || !IS_OF_TYPE(sim->display, glDisplayHook, 1)) {
    sim->display = std::make_unique<glDisplayHook>();
  }
  sim->display->simInit(sim.get());
  return sim;
}

Value simulate(const Reader &request) {
  std::string params;
  if (!request.get("params", &params)) return Value();
  double time = 10;
  if (request.getOptional("time_s", &time) && !(time >= 0)) {
    request.child("time_s").addError("must not be negative");
  }
  theRecorder.interval = 0.1;
  theRecorder.readParams(request);
  if (!request.ok()) return Value();

  auto sim =
      withRecorder(d2kSimulator::createD2kSimulatorFromFile(params.c_str()));
  if (!sim) {
    request.child("params").addError("could not create a simulator from " +
                                     params + "; see the messages");
    return Value();
  }
  const auto db = readSimComponents();
  cfgList owned;
  std::vector<configuration *> cfgs;
  for (const Reader &r : request.child("configurations").elements()) {
    auto cfg = readRequestCfg(r, db.get(), nullptr);
    if (!cfg) return Value();
    cfgs.push_back(cfg.get());
    owned.push_back(std::move(cfg));
  }
  if (!request.ok()) return Value();
  // init() returns -1 for some errors
  if (sim->init(&cfgs) <= 0) {
    request.addError("could not set up the simulation; see the messages");
    return Value();
  }

  Array robots;
  for (const configuration *cfg : cfgs) robots.push_back(describeCfg(*cfg));
  const char *stopped = "time";
  theRecorder.update(*sim);
  while (sim->ds->currentTime() < time - 1e-9) {
    int error = 0;
    sim->ds->stepForward(std::min(sim->dt, time - sim->ds->currentTime()),
                         &error);
    if (error == dynamicSystem::STEP_STUCK) {
      stopped = "stuck";
      break;
    }
    sim->updateDisplay();
  }
  // the final state is always there
  const Value *last =
      theRecorder.samples.empty()
          ? nullptr
          : theRecorder.samples.back().asObject().find("time_s");
  if (!last || last->asDouble() != sim->ds->currentTime())
    theRecorder.add(*sim);

  Object result{{"stopped", stopped},
                {"time_s", sim->ds->currentTime()},
                {"robots", std::move(robots)},
                {"samples", std::move(theRecorder.samples)}};
  sim->cleanup();
  owned.clear();
  sim->dynoCleanup();
  return result;
}

//////////////////////////////////////////////////////////////////////
//
// evaluation
//
//////////////////////////////////////////////////////////////////////

Value evaluate(const Reader &request) {
  std::string params, metrics;
  request.get("params", &params);
  request.get("metrics", &metrics);
  int id = 0;
  const bool hasId = request.getOptional("id", &id);
  theRecorder.readParams(request);
  if (!request.ok()) return Value();

  auto ev = withRecorder(evaluator::createEvaluatorFromFile(params.c_str()));
  if (!ev) {
    request.child("params").addError("could not create an evaluator from " +
                                     params + "; see the messages");
    return Value();
  }
  if (!ev->readMetricSpecs(metrics.c_str()) || !ev->createMetricsFromSpecs()) {
    request.child("metrics").addError("could not read the metrics in " +
                                      metrics + "; see the messages");
    return Value();
  }
  const auto db = readSimComponents();
  auto cfg = readRequestCfg(request.child("configuration"), db.get(),
                            hasId ? &id : nullptr);
  if (!cfg) return Value();
  if (cfg->numTaskParams() != ev->numTaskParams()) {
    request.child("configuration")
        .addError("has " + std::to_string(cfg->numTaskParams()) +
                  " task parameters, but the evaluator needs " +
                  std::to_string(ev->numTaskParams()));
    return Value();
  }

  evaluationResult r;
  const std::vector<char> useMetric(MAX_METRICS, 1);
  if (!evaluateCfg(ev.get(), *cfg, useMetric.data(), &r)) {
    request.addError("could not evaluate the configuration; see the messages");
    return Value();
  }
  Array values;
  for (int i = 0; i < r.numMetrics; i++) {
    const metricSpecifier &spec = ev->metricSpec.specs[i];
    metric *m = ev->getMetric(spec.idx);
    Object o{{"name", m->className()}};
    if (m->isStateDependent()) o.set("mode", metricModeName(spec.mode));
    o.set("value", number(r.raw[i]));
    o.set("better", m->biggerIsBetter() ? "higher" : "lower");
    // 0 is the best
    o.set("standardized", number(r.std[i]));
    values.push_back(std::move(o));
  }
  Object result{{"metrics", std::move(values)}};
  if (theRecorder.interval > 0) {
    result.set("samples", std::move(theRecorder.samples));
  }
  return result;
}

struct Command {
  const char *name;
  Value (*run)(const Reader &request);
};

const Command kCommands[] = {
    {"types", listTypes},
    {"modules", listModules},
    {"components", listComponents},
    {"read", readConfiguration},
    {"check", check},
    {"simulate", simulate},
    {"evaluate", evaluate},
};

}  // namespace

void initializeCommands(void) {
  initializeDB(initializeEvalDB);
  ADD_DB_TYPE(d2kComponent, glDisplayHook, NULL);
}

Value runCommand(const Reader &request) {
  std::string name;
  if (!request.get("command", &name)) return Value();
  int seed = 0;
  request.getOptional("seed", &seed);
  if (!request.ok()) return Value();
  seedRandom(seed);
  std::string known;
  for (const Command &c : kCommands) {
    if (name == c.name) return c.run(request);
    known += (known.empty() ? "" : ", ") + std::string(c.name);
  }
  request.child("command").addError("unknown command \"" + name +
                                    "\"; known are: " + known);
  return Value();
}
