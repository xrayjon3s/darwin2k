d2k_add_plugin(synffPM SOURCES ffModules.cxx)
d2k_add_plugin(synffEval SOURCES ffModules.cxx ffEval.cxx)
target_include_directories(synffEval PRIVATE ../path)
