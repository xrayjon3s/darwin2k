# the robots walk like those of the walker plugin
set(walker ../walker)
d2k_add_plugin(synskyPM
  SOURCES skyModules.cxx skyPM.cxx ${walker}/walkerGripper.cxx)
target_include_directories(synskyPM PRIVATE ${walker})
d2k_add_plugin(synskyEval
  SOURCES skyComponents.cxx skyEval.cxx skyModules.cxx
    ${walker}/trussPath.cxx ${walker}/trussWalker.cxx
    ${walker}/walkerGripper.cxx)
target_include_directories(synskyEval PRIVATE ../path ${walker})
