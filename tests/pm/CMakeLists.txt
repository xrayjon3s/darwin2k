d2k_add_unit_test(pm_test
  SOURCES genetic_test.cxx selection_test.cxx
  DEPENDS synNoDisp pmcore d2k_all)
target_include_directories(pm_test PRIVATE ../d2k)
target_compile_definitions(pm_test PRIVATE
  D2K_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/src/d2k/test/demo")

add_executable(golden_pm golden_pm.cxx)
target_link_libraries(golden_pm PRIVATE synNoDisp pmcore d2k_all)
