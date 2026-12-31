d2k_add_unit_test(d2k_test
  SOURCES
    component_test.cxx
    configuration_test.cxx
    control_test.cxx
    input_test.cxx
    link_force_test.cxx
    metric_test.cxx
    payload_test.cxx
    planner_test.cxx
    terrain_test.cxx
  DEPENDS synNoDisp d2k_all)
target_compile_definitions(d2k_test PRIVATE
  D2K_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/src/d2k/test/demo"
  D2K_MODULES_JSON="${PROJECT_SOURCE_DIR}/scripts/hjson/modules.json"
  D2K_PLANNER_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data"
  D2K_SHORT_ARM="${CMAKE_CURRENT_SOURCE_DIR}/data/short_arm.cfg.hjson"
  D2K_TWO_HANDED="${CMAKE_CURRENT_SOURCE_DIR}/data/two_handed.cfg.hjson")
