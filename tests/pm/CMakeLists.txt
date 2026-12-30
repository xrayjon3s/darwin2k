d2k_add_unit_test(population_test
  SOURCES genetic_test.cxx selection_test.cxx
  DEPENDS synNoDisp pmCore d2k_all)
target_include_directories(population_test PRIVATE
  ../d2k
  $<TARGET_PROPERTY:pmCore,BINARY_DIR>)  # for df_grammar.h
target_compile_definitions(population_test PRIVATE
  D2K_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/src/d2k/test/demo")

add_executable(golden_pm golden_pm.cxx)
target_link_libraries(golden_pm PRIVATE synNoDisp pmCore d2k_all)

d2k_add_unit_test(pm_test
  SOURCES pm_controls_test.cxx pm_gui_test.cxx pm_stubs.cxx
  DEPENDS pmCore)

# Runs the optimizer without a display for a few configurations. The parameter
# files in p/ssSimp are older than some changes to the simulator, so data/ has
# updated copies of three of them.
set(run_dir ${CMAKE_CURRENT_BINARY_DIR}/run)
file(COPY ${PROJECT_SOURCE_DIR}/p/ssSimp DESTINATION ${run_dir}/p)
foreach(file IN ITEMS pm.hjson ssEval.hjson ssObs)
  configure_file(data/${file} ${run_dir}/p/ssSimp/${file} COPYONLY)
endforeach()
add_test(NAME pm.standalone
  COMMAND pmStandalone p/ssSimp/pm.hjson p/ssSimp/ssEval.hjson
  WORKING_DIRECTORY ${run_dir})
set_tests_properties(pm.standalone PROPERTIES
  ENVIRONMENT "D2K_MODULE_DIR=${PROJECT_BINARY_DIR}/plugins"
  PASS_REGULAR_EXPRESSION "Generated 15 configurations")
