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
//////////////////////////////////////////////////////////////////////

#include <popt.h>

#define D2K_INTERNAL
#include <systemIncs.h>
#include <ddglobals.h>
#include <dynoUser.h>
#include <dynoAux.h>
#include <dynoDisp.h>

#include <synDB.h>
#include <paramParser.h>
#include <configuration.h>
#include <evaluator.h>

#include <parseCfg.h>
#include <dynamicLibs.h>

struct module;
#include "xmlmodule.h"

int
doEvaluation(evaluator *ev, configuration *cfg, int print_components)
{
  static char *fn = "doEvaluator";
  printf ("%s: checkpoint %d\n", fn, 1);
  if (!ev->init(cfg)) {
    logError("doEvaluation");
    logPrintf("  %s::init() failed.\n", ev->className());
    return 0;
  }
  if ( print_components ) { printComponents(cfg); }

  printf ("%s: checkpoint %d\n", fn, 2);
  double start = getSecs();
  printf ("%s: checkpoint %d\n", fn, 3);
  ev->evaluateConfiguration();
  double end = getSecs();
  
  printf ("%s: checkpoint %d\n", fn, 4);
  if (ev->verboseLevel >= SO_INFO) {
    logPrintf("finished evaluation: %.3f seconds\n", end-start);
  }
    
  for (int i = 0; i < ev->metrics.n; i++) {
    ev->getMetric(i)->print(stdout);
  }
  
  ev->cleanup();
  delete cfg;
  if (ev->ds) delete ev->ds;
  ev->ds = NULL;

  ev->cfg = NULL;
  return 1;
}

void
list_module_types (void)
{
  extern dbClassList *moduleDBList;

  printf ("num-entries: %d\n", moduleDBList->numEntries());
  for (int i = 0; i < moduleDBList->numEntries(); i++ ) {
    dbClassEntry *dce = moduleDBList->getEntry(i);
    printf ("%s\n", dce->nameFunc());
  }
}


#define END_TIME 10.0
int
main(int argc, char *argv[])
{
  int initializeEvalDB(void);
  double dt = 0.03;
  paramParser parser;
  triple gravity;

  componentDB   *compDB = NULL;
  evaluator     *ev     = NULL;
  dynoDisplay   *disp   = NULL;
  dynamicSystem *ds     = NULL;
  configuration *cfg    = NULL;

  char *paramfile  = "test.p";
  char *dbfile     = "newDB";
  char *evfile     = "eval.p";
  char *cfgfile    = "test.l";
  char *svcfgfile  = NULL;
  char *mod_template = NULL;
  int  no_display    = 0;
  int  list_modules  = 0;
  int  print_components = 0;
  char *config_convert_root = NULL;
  char *pm_shared_library = NULL;
  char *eval_shared_library = NULL;

  uniformField *gravityInfluence = NULL;

  initializeDB(initializeEvalDB);

  {
    static struct poptOption poptions[] = {
      { "pfile", 'p',	   POPT_ARG_STRING, &paramfile, 0, 
	"parameter file", "<file>" },
      { "dbfile", 'd',	   POPT_ARG_STRING, &dbfile, 0, 
	"database file",  "<file>" },
      { "evfile", 'e',	   POPT_ARG_STRING, &evfile, 0, 
	"evalution-spec file",  "<file>" },
      { "cfgfile", 'c',	   POPT_ARG_STRING, &cfgfile, 0, 
	"configuration file",  "<file>" },
      { "svcfgfile", 's',  POPT_ARG_STRING, &svcfgfile, 0, 
	"configuration output file (xml output test)",  "<file>" },
      { "template", 't',   POPT_ARG_STRING, &mod_template, 0, 
	"write xml template for module",  "<module>" },
      { "list-modules", 'l', POPT_ARG_NONE, &list_modules, 0, 
	"list available modules", NULL },
      { "print-components", 'P', POPT_ARG_NONE, &print_components, 0, 
	"print components in module", NULL },
      { "convert-config", 'C', POPT_ARG_STRING, &config_convert_root, 0,
	"convert .l file to .xml file", NULL },
      { "load-pm-lib", 'L', POPT_ARG_STRING, &pm_shared_library, 'L',
	"load pm module library", "<name>" },
      { "load-eval-lib", 'E', POPT_ARG_STRING, &eval_shared_library, 'E',
	"load pm module library", "<name>" },
      { "no-display", 'n', POPT_ARG_NONE, &no_display, 0, 
	"turn-off display",  NULL },
      POPT_AUTOHELP
      { NULL, (char)0, 0, NULL, 0, NULL, NULL }
    };
    int rc;
    poptContext pctx = poptGetContext(NULL, argc,
				      (const char**)argv, poptions, 0);

    while ( (rc = poptGetNextOpt (pctx)) >= 0 ) {
      printf ("rc = %d\n", rc);
      switch (rc) {
      case 'L':
	if ( ! loadDynamicLib (pm_shared_library,
			       "initializeUserPMDB_C") ) {
	  exit (1);
	}
	break;
      case 'E':
	if ( ! loadDynamicLib (eval_shared_library,
			       "initializeUserEvalDB_C") ) {
	  exit (1);
	}
	break;
      }
      /* nothing */;
    }
    if ( rc < -1 ) {
      /* an error occurred during option processing */
      fprintf(stderr, "option %s: %s\n",
	      poptBadOption(pctx, POPT_BADOPTION_NOALIAS),
	      poptStrerror(rc));
      return 1;
    }

    poptFreeContext(pctx);
  }

  if ( mod_template ) {
    d2kWriteXMLModuleTemplate (stdout, mod_template);
    exit (0);
  }
  if ( list_modules ) {
    list_module_types ();
    exit (0);
  }
  if ( config_convert_root ) {
    char tmp[256];
    componentDB   *compDB;
    FILE          *fp;
    configuration *cfg;
    snprintf (tmp, 255, "%s.l", config_convert_root);
    if ( !dbfile ) { fprintf (stderr, "no dbfile specified\n"); exit (1); }
    compDB = parseComponentFile(dbfile);
    if ( !compDB ) { fprintf (stderr, "failed to read dbfile\n"); exit (1); }
    fp  = fopen (tmp, "r");
    if ( !fp ) { fprintf (stderr, "failed to open '%s'\n", tmp); exit (1); }
    cfg = readConfigurationFile(fp, compDB);
    if ( !cfg ) { fprintf (stderr, "failed to read configuration"); exit (1); }
    fclose (fp);
    if ( print_components ) { printComponents(cfg); }
    snprintf (tmp, 255, "%s.xml", config_convert_root);
    d2kWriteXMLConfigFile (tmp, cfg);
    delete cfg;
    exit (0);
  }

  printf ("Parsing param file '%s'\n", paramfile);
  if (!parser.parseFile(paramfile)) {
    logError("main");
    logPrintf("  couldn't parse %p.\n", paramfile);
    exit(-1);
  }

  printf ("Evaluator from file '%s'\n", evfile);
  ev = evaluator::createEvaluatorFromFile (evfile);

  compDB = parseComponentFile (dbfile);
  if (! compDB ) {
    logError("main");
    logPrintf("  couldn't read db-file '%s'.\n", dbfile);
    exit(-1);
  }

  cfg = d2kReadXMLConfigFile (cfgfile, compDB);
  if ( !cfg ) {
    return 1;
  }
  if ( svcfgfile ) {
    d2kWriteXMLConfigFile (svcfgfile, cfg);
  }
  writeCfg(cfg, "test-output.l");

  if ( ! ev ) {
    logPrintf ("Quitting because creation of evaluator failed.\n");
    return 1;
  }
  doEvaluation (ev, cfg, print_components);

  return 0;
}

