# pfield.cxx isn't built: see pfield.h
d2k_add_library(plan
  SOURCES motionPlanner.cxx
  HEADERS motionPlanner.h
  DEPENDS d2k)
