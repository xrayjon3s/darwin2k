# The plugins are modules, which other programs can't link to; compile their
# sources into the tests.
set(apl ${PROJECT_SOURCE_DIR}/src/d2k/apl)
d2k_add_unit_test(apl_test
  SOURCES
    antenna_test.cxx
    ${apl}/ap/antennaPath.cxx
    ${apl}/ap/apModules.cxx
    ${apl}/ap/sineTerrain.cxx
    sky_test.cxx
    ${apl}/sky/skyComponents.cxx
    ${apl}/sky/skyModules.cxx
    ${apl}/walker/trussPath.cxx
    ${apl}/walker/walkerGripper.cxx
    stacker_test.cxx
    ${apl}/stack/stackModules.cxx
    ${apl}/stack/stackerPath.cxx
  DEPENDS synNoDisp d2k_all)
target_include_directories(apl_test PRIVATE
  ${apl}/ap ${apl}/path ${apl}/sky ${apl}/stack ${apl}/walker ${PROJECT_SOURCE_DIR}/tests/d2k)
target_compile_definitions(apl_test PRIVATE
  D2K_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/src/d2k/test/demo"
  TRANSLATORS_CFG="${CMAKE_CURRENT_SOURCE_DIR}/data/translators.cfg.hjson")
