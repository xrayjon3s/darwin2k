#include <systemIncs.h>
#include <dlfcn.h>
#include <paramParser.h>
#include <dynamicLibs.h>

int loadDynamicLib(const char *lib, char *funcName) {
  char fullpath[1024];
  void *handle;
  int (*init)(void);
  char *error;

#ifdef D2KMODULEDIR  
  snprintf (fullpath, 1024, "%s/%s", D2KMODULEDIR, lib);
  printf("loading %s (%s)\n", lib, fullpath);
#else
  strncpy(fullpath, lib, 1024);
#endif

  handle = dlopen(fullpath, RTLD_NOW);
  if (!handle) {
    logError("loadDynamicLib");
    logPrintf("  dlopen failed for library %s:\n", lib);
    logPrintf("  %s\n", dlerror());
    logPrintf("\n*********************************************\n");
    logPrintf("Make sure you have your LD_LIBRARY_PATH\n");
    logPrintf("set correctly!  See the INSTALL file for\n");
    logPrintf("details\n");
    logPrintf("*********************************************\n\n");
    
    return 0;
  }
  init = (int (*)(void))dlsym(handle, funcName);

  if ((error = dlerror()) != NULL)  {
    logError("loadDynamicLibs");
    logPrintf("  %s\n", error);
    return 0;
  }

  if (!(*init)()) {
    logError("loadDynamicLib");
    logPrintf("  %s failed\n", funcName);
    return 0;
  }

  return 1;
}

int loadDynamicLibs(int numLibs, const char *libs[], 
		    d2kDynamicLibType t) {
  int i;
  char *funcName;

  if (t == INITIALIZE_EVAL_TYPES) {
    funcName = "initializeUserEvalDB_C";
  } else {
    funcName = "initializeUserPMDB_C";
  }

  for (i = 0; i < numLibs; i++) {
    if (!loadDynamicLib(libs[i], funcName)) {
      logError("loadDynamicLibs");
      logPrintf("  loadDynamicLib failed for library %s\n", libs[i]);
      return 0;
    }
  }

  return 1;
}

int loadDynamicLibs(paramParser *p, d2kDynamicLibType t) {
  int i;
  int numLibs;
  char paramName[200];

  const char *libName;
  char *funcName;

  if (t == INITIALIZE_EVAL_TYPES) {
    funcName = "initializeUserEvalDB_C";
  } else {
    funcName = "initializeUserPMDB_C";
  }

  if (p->pushContext("libraries")) {
    if (!p->GET_INT(numLibs)) {
      logError("loadDynamicLibs");
      logPrintf("  Can't read # of libraries.\n");
      return 0;
    }

    for (i = 0; i < numLibs; i++) {
      sprintf(paramName, "libraryName%d", i);
      if (!p->getString(paramName, libName, 0)) {
	logError("loadDynamicLibs");
	logPrintf("  can't read variable %s\n", paramName);
	return 0;
      }

      if (!loadDynamicLib(libName, funcName)) {
	logError("loadDynamicLibs");
	logPrintf("  loadDynamicLib failed for library %s\n", libName);
	return 0;
      }
    }
  } else {
    if (t == INITIALIZE_EVAL_TYPES) {
      logWarning("loadDynamicLibs");
      logPrintf("  no dynamic libraries specified.\n");
      logPrintf("  trying to load libsynEval.so\n");
      loadDynamicLib("libsynEval.so", funcName);
    } else {
      logWarning("loadDynamicLibs");
      logPrintf("  no dynamic libraries specified.\n");
      logPrintf("  trying to load libsynEval.so\n");
      loadDynamicLib("libsynPM.so", funcName);
    }
  }
  return 1;
}

