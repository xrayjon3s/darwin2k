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
//   $Id: countTopo.cxx,v 1.5 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: countTopo.cxx,v $
//   Revision 1.5  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

// Counts the topologies in a population: configurations have the same topology
// if they consist of the same types of modules, connected in the same way.
//
// usage: countTopo <parameter file> <configuration file>...
//
// The parameter file is one for the optimizer or the simulator; it provides
// the componentDB, and the plugins with modules. Writes the topologies to the
// standard output, the most frequent one first, each with a configuration that
// has it.

#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <globals.h>
#include <componentDB.h>
#include <configuration.h>
#include <dynamicLibs.h>
#include <jsonReader.h>
#include <paramParser.h>
#include <parseCfg.h>
#include <synDB.h>

namespace {

// Describes a module and those attached to it, one per line. Two strings are
// equal if the topologies are.
std::string Topology(configuration *cfg, module *m, int level = 1) {
  std::string text = std::string(2 * level, ' ') + m->className() + "\n";
  for (int i = 0; i < m->numAttachments(); i++) {
    const attachment *att = m->getAttachment(i);
    text += std::string(2 * level + 2, ' ') + std::to_string(att->connectorID) +
            " -> " + std::to_string(att->otherConnectorID) + ":\n";
    text += Topology(cfg, cfg->getPrototype(att->otherModuleRef),
                     m->numAttachments() > 1 ? level + 1 : level);
  }
  return text;
}

int CountDOFs(configuration *cfg, module *m) {
  int count = 0;
  if (m->type() == module::BASE || m->type() == module::JOINT) {
    count = ((const dofModule *)m)->numDOF();
  }
  for (int i = 0; i < m->numAttachments(); i++) {
    count +=
        CountDOFs(cfg, cfg->getPrototype(m->getAttachment(i)->otherModuleRef));
  }
  return count;
}

}  // namespace

int main(int argc, char *argv[]) {
  if (argc < 3) {
    fprintf(stderr, "usage: %s <parameter file> <configuration file>...\n",
            argv[0]);
    return 2;
  }
  initializeDB(NULL);

  paramParser parser;
  if (!d2kParseFile(&parser, argv[1])) return 1;
  // Plugins for evaluators may have no modules, and then no library for them. If
  // one is really missing, reading the configurations fails.
  loadDynamicLibs(&parser, INITIALIZE_PM_TYPES);
  const componentDB db(parser.root().child("componentDB"));
  if (!parser.reportErrors()) return 1;

  std::vector<std::unique_ptr<configuration>> cfgs;
  for (int i = 2; i < argc; i++) {
    auto read = readConfigurations(argv[i], &db);
    if (read.empty()) return 1;
    for (auto &cfg : read) cfgs.push_back(std::move(cfg));
  }

  std::map<std::string, std::vector<configuration *>> byTopology;
  for (const auto &cfg : cfgs) {
    byTopology[Topology(cfg.get(), cfg->getPrototype(0))].push_back(cfg.get());
  }
  std::vector<std::pair<std::string, std::vector<configuration *>>> sorted(
      byTopology.begin(), byTopology.end());
  std::stable_sort(sorted.begin(), sorted.end(),
                   [](const auto &a, const auto &b) {
                     return a.second.size() > b.second.size();
                   });

  printf("%d configurations, %d topologies\n", isize(cfgs), isize(sorted));
  for (int i = 0; i < isize(sorted); i++) {
    configuration *cfg = sorted[i].second[0];
    printf("* topology %d: %d configurations, %d modules, %d DOFs\n", i,
           isize(sorted[i].second), cfg->numPrototypes(),
           CountDOFs(cfg, cfg->getPrototype(0)));
    printf("%s", sorted[i].first.c_str());
  }
  for (int i = 0; i < isize(sorted); i++) {
    printf("\n# topology %d\n", i);
    writeCfg(sorted[i].second[0], stdout);
  }
  return 0;
}
