//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
//
// This file was written for use with Darwin2K.
//  Copyright (C) 2001 Christopher H. Lee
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
//   $Id: d2k-xml-test.cxx,v 1.10 2002/01/30 03:21:54 underdog Exp $
//
// Change history:
//   $Log: d2k-xml-test.cxx,v $
//   Revision 1.10  2002/01/30 03:21:54  underdog
//   updated to get compiling to work after code reorganization
//
//   Revision 1.9  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <popt.h>

#define D2K_INTERNAL
#include <systemIncs.h>
#include <ddglobals.h>
#include <dynoUser.h>
#include <dynoAux.h>

#include <paramParser.h>
#include <darwin2k.h>

struct module;
#include "xmlmodule.h"

void list_module_types(void) {
  extern dbClassList *moduleDBList;

  printf("num-entries: %d\n", moduleDBList->numEntries());
  for (int i = 0; i < moduleDBList->numEntries(); i++) {
    dbClassEntry *dce = moduleDBList->getEntry(i);
    printf("%s\n", dce->nameFunc());
  }
}

int main(int argc, char *argv[]) {
  int initializeEvalDB(void);
  double dt = 0.03;
  paramParser parser;
  triple gravity;

  componentDB *compDB = NULL;
  dynamicSystem *ds = NULL;
  configuration *cfg = NULL;

  char *paramfile = NULL;
  char *dbfile = NULL;
  char *cfgfile = NULL;
  char *svcfgfile = NULL;
  char *mod_template = NULL;
  int list_modules = 0;
  int print_components = 0;
  char *config_convert_root = NULL;
  char *const_config_convert_root = NULL;
  char *pm_shared_library = NULL;
  char *eval_shared_library = NULL;

  initializeDB(initializeEvalDB);

  {
    static struct poptOption poptions[] = {
        {"dbfile", 'd', POPT_ARG_STRING, &dbfile, 0, "database file", "<file>"},
        {"cfgfile", 'c', POPT_ARG_STRING, &cfgfile, 0, "configuration file",
         "<file>"},
        {"svcfgfile", 's', POPT_ARG_STRING, &svcfgfile, 0,
         "configuration output file (xml output test)", "<file>"},
        {"template", 't', POPT_ARG_STRING, &mod_template, 0,
         "write xml template for module", "<module>"},
        {"list-modules", 'l', POPT_ARG_NONE, &list_modules, 0,
         "list available modules", NULL},
        {"print-components", 'P', POPT_ARG_NONE, &print_components, 0,
         "print components in module", NULL},
        {"convert-config", 'C', POPT_ARG_STRING, &config_convert_root, 0,
         "convert .l file to .xml file, making all parameters constant", NULL},
        {"const-convert-config", 'N', POPT_ARG_STRING,
         &const_config_convert_root, 0, "convert .l file to .xml file", NULL},
        {"load-pm-lib", 'L', POPT_ARG_STRING, &pm_shared_library, 'L',
         "load pm module library", "<name>"},
        {"load-eval-lib", 'E', POPT_ARG_STRING, &eval_shared_library, 'E',
         "load pm module library", "<name>"},
        POPT_AUTOHELP{NULL, (char)0, 0, NULL, 0, NULL, NULL}};
    int rc;
    poptContext pctx =
        poptGetContext(NULL, argc, (const char **)argv, poptions, 0);

    while ((rc = poptGetNextOpt(pctx)) >= 0) {
      printf("rc = %d\n", rc);
      switch (rc) {
        case 'L':
          if (!loadDynamicLib(pm_shared_library, "initializeUserPMDB_C")) {
            exit(1);
          }
          break;
        case 'E':
          if (!loadDynamicLib(eval_shared_library, "initializeUserEvalDB_C")) {
            exit(1);
          }
          break;
      }
      /* nothing */;
    }
    if (rc < -1) {
      /* an error occurred during option processing */
      fprintf(stderr, "option %s: %s\n",
              poptBadOption(pctx, POPT_BADOPTION_NOALIAS), poptStrerror(rc));
      return 1;
    }

    if (!mod_template && !list_modules && !config_convert_root &&
        !const_config_convert_root && (!dbfile || !cfgfile)) {
      poptPrintHelp(pctx, stderr, 0);
      exit(0);
    }

    poptFreeContext(pctx);
  }

  if (mod_template) {
    d2kWriteXMLModuleTemplate(stdout, mod_template);
    exit(0);
  }
  if (list_modules) {
    list_module_types();
    exit(0);
  }
  if (const_config_convert_root) {
    char tmp[256];
    componentDB *compDB;
    FILE *fp;
    configuration *cfg;
    snprintf(tmp, 255, "%s.l", const_config_convert_root);
    if (!dbfile) {
      fprintf(stderr, "no dbfile specified\n");
      exit(1);
    }
    compDB = parseComponentFile(dbfile);
    if (!compDB) {
      fprintf(stderr, "failed to read dbfile\n");
      exit(1);
    }
    fp = fopen(tmp, "r");
    if (!fp) {
      fprintf(stderr, "failed to open '%s'\n", tmp);
      exit(1);
    }
    cfg = readConfigurationFile(fp, compDB);
    if (!cfg) {
      fprintf(stderr, "failed to read configuration");
      exit(1);
    }
    fclose(fp);
    cfg->init(NULL);
    if (print_components) {
      printComponents(cfg);
    }
    snprintf(tmp, 255, "%s.xml", const_config_convert_root);
    d2kWriteXMLConstConfigFile(tmp, cfg);
    delete cfg;
    exit(0);
  }
  if (config_convert_root) {
    char tmp[256];
    componentDB *compDB;
    FILE *fp;
    configuration *cfg;
    snprintf(tmp, 255, "%s.l", config_convert_root);
    if (!dbfile) {
      fprintf(stderr, "no dbfile specified\n");
      exit(1);
    }
    compDB = parseComponentFile(dbfile);
    if (!compDB) {
      fprintf(stderr, "failed to read dbfile\n");
      exit(1);
    }
    fp = fopen(tmp, "r");
    if (!fp) {
      fprintf(stderr, "failed to open '%s'\n", tmp);
      exit(1);
    }
    cfg = readConfigurationFile(fp, compDB);
    if (!cfg) {
      fprintf(stderr, "failed to read configuration");
      exit(1);
    }
    fclose(fp);
    if (print_components) {
      printComponents(cfg);
    }
    snprintf(tmp, 255, "%s.xml", config_convert_root);
    d2kWriteXMLConfigFile(tmp, cfg);
    delete cfg;
    exit(0);
  }

  compDB = parseComponentFile(dbfile);
  if (!compDB) {
    logError("main");
    logPrintf("  couldn't read db-file '%s'.\n", dbfile);
    exit(-1);
  }

  cfg = d2kReadXMLConfigFile(cfgfile, compDB);
  if (!cfg) {
    return 1;
  }
  if (svcfgfile) {
    d2kWriteXMLConfigFile(svcfgfile, cfg);
  }
  printf("Configuration OK\n");

  return 0;
}
