# The plugins are modules, which other programs can't link to; compile their
# sources into the tests.
set(apl ${PROJECT_SOURCE_DIR}/src/d2k/apl)
d2k_add_unit_test(apl_test
  SOURCES
    antenna_test.cxx
    ${apl}/ap/antennaPath.cxx
    ${apl}/ap/apModules.cxx
    ${apl}/ap/sineTerrain.cxx
  DEPENDS synNoDisp d2k_all)
target_include_directories(apl_test PRIVATE ${apl}/ap ${apl}/path)
