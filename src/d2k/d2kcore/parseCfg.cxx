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
//   $Id: parseCfg.cxx,v 1.2 2002/01/29 05:52:33 xrayjones Exp $
//
// Change history:
//   $Log: parseCfg.cxx,v $
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.14  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <d2kLocal.h>
#include <components.h>
#include <configuration.h>
#include <jsonInclude.h>
#include <jsonReader.h>
#include <jsonWriter.h>
#include <parseCfg.h>
#include <synDB.h>

#include <map>
#include <optional>

static const json::EnumNames<constEnum> flagNames = {
    {"var", VAR}, {"const", CONST}, {"commp", COMMP}, {"subp", SUBP}};
static const json::EnumNames<module::handedness> sideNames = {
    {"left", module::LEFT},
    {"right", module::RIGHT},
    {"inherit", module::INHERIT}};

template <typename E>
static std::string nameOf(const json::EnumNames<E> &names, E value) {
  for (const auto &entry : names) {
    if (entry.second == value) return std::string(entry.first);
  }
  return "";
}

//////////////////////////////////////////////////////////////////////
//
// parameters
//
//////////////////////////////////////////////////////////////////////

/// Name, unit, and type of a module's parameter.
struct paramInfo {
  std::string name;
  std::string unit;  // empty if it has none
  bool isComponent;

  std::string key(void) const {
    return unit.empty() ? name : name + "_" + unit;
  }
};

static paramInfo getParamInfo(const module &m, int i) {
  const paramSpec *specs = m.getParamSpec();
  if (!specs) return {"param" + std::to_string(i), "", false};
  return {specs[i].name, specs[i].unit ? specs[i].unit : "",
          specs[i].componentClassName != NULL};
}

static json::Object paramToJson(const param &p) {
  json::Object o;
  if (p.constFlag != VAR) o.set("flag", nameOf(flagNames, p.constFlag));
  o.set("min", p.min);
  o.set("max", p.max);
  o.set("bits", p.bits);
  o.set("ival", p.ival);
  return o;
}

/** Reads everything but ival.  'scale' converts the numbers to the unit that
 * the programs use. */
static void readParamRange(const json::Reader &reader, double scale, param *p) {
  p->constFlag = VAR;
  reader.getOptionalEnum("flag", flagNames, &p->constFlag);
  p->min = p->max = 0;
  reader.get("min", &p->min);
  reader.get("max", &p->max);
  p->min *= scale;
  p->max *= scale;
  p->bits = 1;
  if (reader.get("bits", &p->bits) && (p->bits < 1 || p->bits > 30)) {
    reader.child("bits").addError("expected 1 to 30 bits");
    p->bits = 1;
  }
}

static void readParam(const json::Reader &reader, double scale, param *p) {
  readParamRange(reader, scale, p);
  p->ival = 0;
  reader.get("ival", &p->ival);
  p->computeVal();
}

static json::Object moduleParamsToJson(const module &m) {
  json::Object params;
  for (int i = 0; i < isize(m.params); i++) {
    const paramInfo info = getParamInfo(m, i);
    const param *p = m.getParam(i);
    json::Object o = paramToJson(*p);
    if (info.isComponent) {
      o.erase("ival");
      std::vector<component *> choices;
      m.getCompatibleComponents(i, &choices);
      if (p->ival < choices.size()) {
        o.set("component", choices[p->ival]->name);
      } else {
        o.set("component", p->ival);
      }
    }
    params.set(info.key(), std::move(o));
  }
  return params;
}

static void readModuleParams(const json::Reader &reader, module *m) {
  for (int i = 0; i < m->numParams(); i++) {
    m->params.emplace_back(new param);
    param *p = m->getParam(i);
    const paramInfo info = getParamInfo(*m, i);
    double scale = 1;
    const json::Reader r = info.unit.empty()
                               ? reader.child(info.name)
                               : reader.quantity(info.name, info.unit, &scale);
    if (!info.isComponent) {
      readParam(r, scale, p);
      continue;
    }

    readParamRange(r, scale, p);
    p->ival = 0;
    const json::Reader choice = r.child("component");
    json::Value v;
    if (choice.read(&v)) {
      if (v.isString()) {
        std::vector<component *> choices;
        m->getCompatibleComponents(i, &choices);
        size_t c = 0;
        while (c < choices.size() && choices[c]->name != v.asString()) c++;
        if (c < choices.size()) {
          p->ival = c;
        } else {
          std::string known;
          for (const component *each : choices) {
            known += (known.empty() ? "" : ", ") + each->name;
          }
          choice.addError("context " + (m->context ? m->context->ctxName : "") +
                          " has no compatible component \"" + v.asString() +
                          "\" for this parameter; known are: " + known);
        }
      } else {
        // An index past the end stands for the last component.
        choice.read(&p->ival);
      }
    }
    p->computeVal();
  }
}

//////////////////////////////////////////////////////////////////////
//
// modules and attachments
//
//////////////////////////////////////////////////////////////////////

static json::Value attachmentToJson(const attachment &att) {
  json::Object o;
  if (att.constFlag != VAR) o.set("flag", nameOf(flagNames, att.constFlag));
  o.set("connector", att.connectorID);
  if (att.otherModuleRef >= 0) {
    o.set("to", json::Object{{"module", att.otherModuleRef},
                             {"connector", att.otherConnectorID}});
    o.set("side", nameOf(sideNames, att.whichSide));
    o.set("twist_deg", paramToJson(att.twist));
  }
  return o;
}

static json::Value moduleToJson(const module &m) {
  json::Object o;
  o.set("class", const_cast<module &>(m).className());
  if (m.requiresContext() && m.context) o.set("context", m.context->ctxName);
  o.set("params", moduleParamsToJson(m));
  json::Array attachments;
  for (const auto &att : m.attachments) {
    attachments.push_back(attachmentToJson(*att));
  }
  o.set("attachments", std::move(attachments));
  return o;
}

/** Finds the module that an attachment refers to, by position or by its name.
 */
static bool readModuleRef(const json::Reader &reader,
                          const std::map<std::string, int> &names,
                          int numModules, int *ref) {
  json::Value v;
  if (!reader.read(&v)) return false;
  if (v.isString()) {
    const auto found = names.find(v.asString());
    if (found == names.end()) {
      reader.addError("there is no module named \"" + v.asString() + "\"");
      return false;
    }
    *ref = found->second;
    return true;
  }
  if (!reader.read(ref)) return false;
  if (*ref < 0 || *ref >= numModules) {
    reader.addError("expected a module from 0 to " +
                    std::to_string(numModules - 1));
    return false;
  }
  return true;
}

static std::unique_ptr<attachment> readAttachment(
    const json::Reader &reader, const std::map<std::string, int> &names,
    int numModules) {
  auto att = std::make_unique<attachment>();
  att->constFlag = VAR;
  reader.getOptionalEnum("flag", flagNames, &att->constFlag);
  att->connectorID = 0;
  reader.get("connector", &att->connectorID);
  att->otherModuleRef = -1;
  att->otherConnectorID = -1;
  const json::Reader to = reader.optionalChild("to");
  if (to.exists()) {
    readModuleRef(to.child("module"), names, numModules, &att->otherModuleRef);
    to.get("connector", &att->otherConnectorID);
    att->whichSide = module::LEFT;
    reader.getEnum("side", sideNames, &att->whichSide);
    double scale;
    const json::Reader twist = reader.quantity("twist", "deg", &scale);
    readParam(twist, scale, &att->twist);
  }
  return att;
}

/// Reads a module, but not its attachments.  Returns NULL if it can't.
static std::unique_ptr<module> readModule(const json::Reader &reader,
                                          const componentDB *compDB) {
  std::string className;
  if (!reader.get("class", &className)) {
    reader.markUsed();
    return NULL;
  }
  std::unique_ptr<module> m(createModuleByName(className.c_str()));
  if (!m) {
    reader.child("class").addError("unknown module class \"" + className +
                                   "\"");
    reader.markUsed();
    return NULL;
  }

  m->context = NULL;
  if (m->requiresContext()) {
    std::string name;
    if (reader.get("context", &name)) {
      if (compDB) m->context = compDB->getContextByName(name);
      if (!m->context) {
        reader.child("context").addError(
            compDB ? "there is no component context \"" + name + "\""
                   : "a component database is required");
      }
    }
    if (!m->context) {
      reader.markUsed();
      return NULL;
    }
  }
  if (m->numParams() > 0) {
    readModuleParams(reader.child("params"), m.get());
  } else {
    reader.optionalChild("params").members();
  }
  return m;
}

/// Reads an array of modules.  Returns NULL if there are errors.
static std::unique_ptr<std::vector<std::unique_ptr<module>>> readModules(
    const json::Reader &reader, const componentDB *compDB) {
  const size_t numErrors = reader.errors().size();
  const std::vector<json::Reader> elements = reader.elements();

  std::map<std::string, int> names;
  for (int i = 0; i < isize(elements); i++) {
    std::string name;
    if (elements[i].getOptional("name", &name) &&
        !names.emplace(name, i).second) {
      elements[i].child("name").addError("another module has the same name");
    }
  }

  auto modules = std::make_unique<std::vector<std::unique_ptr<module>>>();
  for (int i = 0; i < isize(elements); i++) {
    std::unique_ptr<module> m = readModule(elements[i], compDB);
    if (!m) continue;
    m->ref = i;
    for (const json::Reader &r :
         elements[i].optionalChild("attachments").elements()) {
      m->attachments.push_back(readAttachment(r, names, isize(elements)));
      m->attachments.back()->moduleRef = i;
    }
    modules->push_back(std::move(m));
  }
  if (reader.errors().size() > numErrors) return NULL;
  return modules;
}

//////////////////////////////////////////////////////////////////////
//
// configurations
//
//////////////////////////////////////////////////////////////////////

json::Value cfgToJson(const configuration &cfg) {
  json::Object o;
  if (cfg.id >= 0) o.set("id", cfg.id);
  json::Array modules;
  for (int i = 0; i < cfg.numPrototypes(); i++) {
    modules.push_back(moduleToJson(*cfg.getPrototype(i)));
  }
  o.set("modules", std::move(modules));
  if (cfg.numTaskParams() > 0) {
    json::Array params;
    for (int i = 0; i < cfg.numTaskParams(); i++) {
      params.push_back(paramToJson(*cfg.getTaskParam(i)));
    }
    o.set("taskParams", std::move(params));
  }
  return o;
}

std::unique_ptr<configuration> readCfg(const json::Reader &reader,
                                       const componentDB *compDB) {
  const size_t numErrors = reader.errors().size();
  auto cfg = std::make_unique<configuration>();
  auto modules = readModules(reader.child("modules"), compDB);
  if (modules) {
    if (modules->empty()) {
      reader.child("modules").addError("expected at least one module");
    }
    for (auto &m : *modules) {
      m->cfg = cfg.get();
      cfg->prototypes.push_back(std::move(m));
    }
  }
  reader.getOptional("id", &cfg->id);

  const std::vector<json::Reader> params =
      reader.optionalChild("taskParams").elements();
  if (!params.empty()) {
    cfg->taskParams = std::make_unique<std::vector<std::unique_ptr<param>>>();
    for (const json::Reader &r : params) {
      cfg->taskParams->emplace_back(new param);
      readParam(r, 1, cfg->taskParams->back().get());
    }
  }
  if (reader.errors().size() > numErrors) return NULL;
  return cfg;
}

void writeCfg(const configuration *cfg, FILE *fp) {
  json::Error error;
  const auto text =
      json::write(cfgToJson(*cfg), json::WriteOptions::hjson(), &error);
  if (!text) {
    logError("writeCfg");
    logPrintf("  %s\n", error.toString().c_str());
    return;
  }
  fprintf(fp, "%s\n", text->c_str());
}

static int writeFile(const char *filename, const json::Value &value) {
  json::Error error;
  if (!json::writeFile(filename, value, json::WriteOptions::hjson(), &error)) {
    logError("writeCfg");
    logPrintf("  %s\n", error.toString().c_str());
    return 0;
  }
  return 1;
}

int writeCfg(const configuration *cfg, const char *filename) {
  return writeFile(filename, cfgToJson(*cfg));
}

int writeConfigurations(std::vector<json::Value> cfgs, const char *filename) {
  return writeFile(filename, json::Object{{"configurations", std::move(cfgs)}});
}

std::string cfgToText(const configuration &cfg) {
  return json::write(cfgToJson(cfg), json::WriteOptions(), NULL).value_or("");
}

//////////////////////////////////////////////////////////////////////
//
// files
//
//////////////////////////////////////////////////////////////////////

static int reportMessages(const char *function,
                          const std::vector<json::Error> &errors,
                          const std::vector<json::Error> &warnings) {
  for (const json::Error &e : errors) {
    logError(function);
    logPrintf("  %s\n", e.toString().c_str());
  }
  for (const json::Error &w : warnings) {
    logWarning(function);
    logPrintf("  %s\n", w.toString().c_str());
  }
  return errors.empty();
}

static std::optional<json::Value> loadFile(const char *function,
                                           const char *filename) {
  json::Error error;
  std::vector<json::Error> warnings;
  auto file = json::loadFile(filename, json::ParseOptions(), &error, &warnings);
  reportMessages(
      function,
      file ? std::vector<json::Error>() : std::vector<json::Error>{error},
      warnings);
  return file;
}

std::unique_ptr<configuration> cfgFromText(const std::string &text,
                                           const componentDB *compDB) {
  json::Error error;
  const auto value = json::parse(text, json::ParseOptions::json(), &error);
  if (!value) {
    reportMessages("cfgFromText", {error}, {});
    return NULL;
  }
  const json::Reader reader(*value);
  auto cfg = readCfg(reader, compDB);
  reportMessages("cfgFromText", reader.errors(), {});
  return cfg;
}

std::vector<std::unique_ptr<configuration>> readConfigurations(
    const char *filename, const componentDB *compDB,
    const std::function<void(const json::Reader &, int)> &read) {
  std::vector<std::unique_ptr<configuration>> cfgs;
  const auto file = loadFile("readConfigurations", filename);
  if (!file) return cfgs;

  const json::Reader reader(*file);
  std::vector<json::Reader> elements = {reader};
  if (file->find("configurations")) {
    elements = reader.child("configurations").elements();
  }
  for (const json::Reader &r : elements) {
    auto cfg = readCfg(r, compDB);
    if (!cfg) continue;
    if (read) read(r, isize(cfgs));
    cfgs.push_back(std::move(cfg));
  }
  if (!reportMessages("readConfigurations", reader.errors(), reader.unused())) {
    cfgs.clear();
  }
  return cfgs;
}

std::vector<std::unique_ptr<configuration>> readConfigurations(
    const char *filename, const componentDB *compDB) {
  return readConfigurations(filename, compDB, nullptr);
}

std::unique_ptr<configuration> readConfigurationFile(
    const char *filename, const componentDB *compDB) {
  auto cfgs = readConfigurations(filename, compDB);
  return cfgs.empty() ? NULL : std::move(cfgs.front());
}

std::unique_ptr<std::vector<std::unique_ptr<module>>> readModuleList(
    const char *filename, const componentDB *compDB) {
  const auto file = loadFile("readModuleList", filename);
  if (!file) return NULL;
  const json::Reader reader(*file);
  auto modules = readModules(reader.child("modules"), compDB);
  if (!reportMessages("readModuleList", reader.errors(), reader.unused())) {
    return NULL;
  }
  return modules;
}
