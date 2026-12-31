d2k_add_plugin(synwalkerPM SOURCES walkerModules.cxx)
d2k_add_plugin(synwalkerEval
  SOURCES trussPath.cxx trussWalker.cxx walkerComponents.cxx walkerEval.cxx
    walkerModules.cxx)
target_include_directories(synwalkerEval PRIVATE ../path)
