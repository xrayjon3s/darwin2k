d2k_add_plugin(synapPM SOURCES apModules.cxx)
d2k_add_plugin(synapEval
  SOURCES antennaEvaluator.cxx antennaPath.cxx apModules.cxx sineTerrain.cxx)
target_include_directories(synapEval PRIVATE ../path)
