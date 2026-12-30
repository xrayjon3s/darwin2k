#define D2K_INTERNAL
#include <systemIncs.h>
#include <dlfcn.h>
#include <paramParser.h>
#include <dynamicLibs.h>

int loadDynamicLib(const char *lib, const char *funcName) {
  char fullpath[1024];
  void *handle;
  int (*init)(void);
  char *error;

#ifdef D2KMODULEDIR
  if (lib[0] == '/') {
    // lib is an absolue path name
    strncpy(fullpath, lib, 1024);
  } else {
#if 0
    // FIX ME
    snprintf (fullpath, 1024, "%s/%s", D2KMODULEDIR, lib);
#endif
    sprintf(fullpath, "%s/%s", D2KMODULEDIR, lib);
  }
  printf("loading %s (%s)\n", lib, fullpath);
#else
  strncpy(fullpath, lib, 1024);
#endif

  handle = dlopen(fullpath, RTLD_NOW | RTLD_GLOBAL);
  if (!handle) {
    logError("loadDynamicLib");
    logPrintf("  dlopen failed for library %s:\n", lib);
    logPrintf("  %s\n", dlerror());
    logPrintf("\n*********************************************\n");
    logPrintf("Make sure you have set D2K_MODULE_DIR or\n");
    logPrintf("LD_LIBRARY_PATH correctly!  See README.md\n");
    logPrintf("for details\n");
    logPrintf("*********************************************\n\n");

    return 0;
  }
  init = (int (*)(void))dlsym(handle, funcName);

  if ((error = dlerror()) != NULL) {
    logError("loadDynamicLib");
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

int loadDynamicLibs(int numLibs, const char *libs[], const char *initFuncs[],
                    d2kDynamicLibType t) {
  int i;
  const char *funcName;

  for (i = 0; i < numLibs; i++) {
    if (initFuncs[i]) {
      funcName = initFuncs[i];
    } else {
      if (t == INITIALIZE_EVAL_TYPES) {
        funcName = "initializeUserEvalDB_C";
      } else {
        funcName = "initializeUserPMDB_C";
      }
    }
    logPrintf("  loadDynamicLibs: init function = %s\n", funcName);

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
  const char *funcName;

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

      sprintf(paramName, "initFunc%d", i);
      if (!p->getString(paramName, funcName, 1)) {
        if (t == INITIALIZE_EVAL_TYPES) {
          funcName = "initializeUserEvalDB_C";
        } else {
          funcName = "initializeUserPMDB_C";
        }
      }

      logPrintf("  loadDynamicLibs: init function = %s\n", funcName);

      if (!loadDynamicLib(libName, funcName)) {
        logError("loadDynamicLibs");
        logPrintf("  loadDynamicLib failed for library %s\n", libName);
        return 0;
      }
    }
  }
  return 1;
}
