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

  if (lib) {
    if (lib[0] == '/') {
      // lib is an absolute path name
      snprintf(fullpath, sizeof(fullpath), "%s", lib);
    } else {
      const char *dir = getenv("D2K_MODULE_DIR");
      if (!dir) dir = D2KMODULEDIR;
      snprintf(fullpath, sizeof(fullpath), "%s/%s", dir, lib);
    }
    printf("loading %s (%s)\n", lib, fullpath);
    handle = dlopen(fullpath, RTLD_NOW | RTLD_GLOBAL);
  } else {
    handle = dlopen(NULL, RTLD_NOW | RTLD_GLOBAL);
  }

  if (!handle) {
    logError("loadDynamicLib");
    logPrintf("  dlopen failed for library %s:\n", lib ? lib : "<no-lib>");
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
  int auxFuncs;
  char paramName[200];
  char str[200];

  const char *libName;
  const char *funcName;

  if (p->pushContext("libraries", 1)) {
    //
    // load normal libraries
    //
    for (i = 0;; i++) {
      sprintf(paramName, "libraryName%d", i);
      if (!p->getString(paramName, libName, 1)) {
        break;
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

    //
    // d2k plugins
    //
    for (i = 0;; i++) {
      sprintf(paramName, "plugin%d", i);
      if (!p->getString(paramName, libName, 1)) {
        break;
      }
      if (t == INITIALIZE_EVAL_TYPES) {
        sprintf(str, "libsyn%sEval.so", libName);
        sprintf(paramName, "initializeUser%sEvalDB_C", libName);
      } else {
        sprintf(str, "libsyn%sPM.so", libName);
        sprintf(paramName, "initializeUser%sPMDB_C", libName);
      }
      libName = str;
      funcName = paramName;

      logPrintf("  loadDynamicLibs: plugin %s, init function = %s\n", libName,
                funcName);

      if (!loadDynamicLib(libName, funcName)) {
        logError("loadDynamicLibs");
        logPrintf("  loadDynamicLib failed for library %s\n", libName);
        return 0;
      }
    }

    for (i = 0;; i++) {
      sprintf(paramName, "auxFunc%d", i);
      if (!p->getString(paramName, funcName, 1)) {
        break;
      }
      if (!loadDynamicLib(NULL, funcName)) {
        logError("loadDynamicLibs");
        logPrintf("  failed to execute auxFunc%d %s\n", i, funcName);
      }
    }
  }
  return 1;
}
