# The start of a new plugin: see docs/makingplugins.dxx.
d2k_add_plugin(synskeletonEval
  SOURCES skeletonComponent.cxx skeletonEval.cxx skeletonModules.cxx)
# Only the modules, for the programs of the synthesizer.
d2k_add_plugin(synskeletonPM SOURCES skeletonModules.cxx)
