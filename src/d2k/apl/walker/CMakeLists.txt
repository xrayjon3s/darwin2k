d2k_add_plugin(synwalkerPM SOURCES walkerGripper.cxx walkerModules.cxx)
d2k_add_plugin(synwalkerEval
  SOURCES trussPath.cxx trussWalker.cxx walkerComponents.cxx walkerEval.cxx
    walkerGripper.cxx)
target_include_directories(synwalkerEval PRIVATE ../path)
