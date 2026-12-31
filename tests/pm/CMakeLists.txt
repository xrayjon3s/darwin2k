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

d2k_add_unit_test(message_link_test
  SOURCES message_link_test.cxx
  DEPENDS pmCore)

# Runs the optimizer without a display for a few configurations; data/pm.hjson
# has a much smaller population than the one in p/ssSimp.
set(run_dir ${CMAKE_CURRENT_BINARY_DIR}/run)
file(COPY ${PROJECT_SOURCE_DIR}/p/ssSimp DESTINATION ${run_dir}/p)
configure_file(data/pm.hjson ${run_dir}/p/ssSimp/pm.hjson COPYONLY)
add_test(NAME pm.standalone
  COMMAND pmStandalone p/ssSimp/pm.hjson p/ssSimp/ssEval.hjson
  WORKING_DIRECTORY ${run_dir})
set_tests_properties(pm.standalone PROPERTIES
  ENVIRONMENT "D2K_MODULE_DIR=${PROJECT_BINARY_DIR}/plugins"
  PASS_REGULAR_EXPRESSION "Generated 15 configurations")

add_test(NAME pm.countTopo
  COMMAND countTopo p/ssSimp/pm.hjson p/ssSimp/embryos.cfg.hjson
    p/ssSimp/embryos.cfg.hjson
  WORKING_DIRECTORY ${run_dir})
set_tests_properties(pm.countTopo PROPERTIES
  ENVIRONMENT "D2K_MODULE_DIR=${PROJECT_BINARY_DIR}/plugins"
  PASS_REGULAR_EXPRESSION "6 configurations, 3 topologies")

add_test(NAME pm.distributed
  COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/distributed.sh ${PROJECT_BINARY_DIR}/bin
  WORKING_DIRECTORY ${run_dir})
set_tests_properties(pm.distributed PROPERTIES
  ENVIRONMENT "D2K_MODULE_DIR=${PROJECT_BINARY_DIR}/plugins"
  TIMEOUT 300)
