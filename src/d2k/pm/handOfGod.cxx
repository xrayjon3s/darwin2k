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
//   $Id: handOfGod.cxx,v 1.6 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: handOfGod.cxx,v $
//   Revision 1.6  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.5  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <pdb.h>
#include <messageLink.h>
#include <messages.h>
#include <synDB.h>
#include <jsonReader.h>
#include <parseCfg.h>
#include <dynamicLibs.h>
#include <paramParser.h>

#include <unistd.h>

int main(int argc, char *argv[]) {
  int numTaskParams;
  std::unique_ptr<componentDB> compDB;
  paramParser parser;

  if (argc != 3) {
    fprintf(stderr, "usage: handOfGod <pm-file> <cfg-file>\n");
    exit(-1);
  }

  initializeDB();

  const char *pmFile = argv[1];
  const char *cfgFile = argv[2];

  //
  // parse .p file
  //
  if (!d2kParseFile(&parser, pmFile)) {
    logError("readFiles");
    logPrintf("  couldn't parse file %s\n", pmFile);
    return 1;
  }
  if (!loadDynamicLibs(&parser, INITIALIZE_PM_TYPES)) {
    logWarning("readFiles");
    logPrintf("  Couldn't load dynamic libraries\n");
    logPrintf("  (This may be OK, but any unknown classes\n");
    logPrintf("  that may occur later are probably caused\n");
    logPrintf("  by this.)\n");
  }

  parser.pushContext("populationManager");

  if (!parser.GET_INT(numTaskParams)) {
    logError("main");
    logPrintf("  couldn't read numTaskParams from %s\n", pmFile);
    exit(-1);
  }

  const json::Reader dbReader = parser.root().optionalChild("componentDB");
  if (dbReader.exists()) {
    compDB = std::make_unique<componentDB>(dbReader);
    if (!parser.reportErrors()) exit(-1);
  }

  const auto cfgs = readConfigurations(cfgFile, compDB.get());
  if (cfgs.empty()) {
    logError("main");
    logPrintf("  couldn't read cfg file %s\n", cfgFile);
    exit(-1);
  }

  for (const auto &cfg : cfgs) {
    if (cfg->numTaskParams() != numTaskParams) {
      logError("main");
      logPrintf("  configuration %d has %d task parameters instead of %d\n",
                cfg->id, cfg->numTaskParams(), numTaskParams);
      exit(-1);
    }
  }

  messageLink link("handOfGod-" + std::to_string(getpid()));
  if (!connectToPM(&link, 10)) return 1;
  for (const auto &cfg : cfgs) {
    cfgMsgData msg = {};
    msg.id = cfg->id;
    msg.text = cfgToText(*cfg);
    if (!link.send(PM_NAME, CFG_MSG_ID, packCfgMessage(msg))) {
      logError("main");
      logPrintf("  failed to send configuration %d\n", cfg->id);
      return 1;
    }
    logPrintf("sent configuration %d\n", cfg->id);
  }
  return 0;
}
