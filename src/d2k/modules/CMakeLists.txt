d2k_add_library(modules
  SOURCES
    bases.cxx
    componentJoints.cxx
    joints.cxx
    links.cxx
    locomotion.cxx
    tether.cxx
    tools.cxx
  HEADERS
    bases.h
    componentJoints.h
    joints.h
    links.h
    locomotion.h
    modules.h
    tether.h
    tools.h
  DEPENDS
    d2k
    terrain)
# modules/components.h is an old copy of the header in d2kcore.
target_include_directories(modules BEFORE PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src/d2k/d2kcore>)
