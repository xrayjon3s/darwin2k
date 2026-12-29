d2k_add_unit_test(pm_test
  SOURCES pm_controls_test.cxx pm_gui_test.cxx pm_stubs.cxx
  DEPENDS pmCore)

# Runs the optimizer without a display for a few configurations. The parameter
# files in p/ssSimp are older than some changes to the simulator, so data/ has
# updated copies of three of them.
set(run_dir ${CMAKE_CURRENT_BINARY_DIR}/run)
file(COPY ${PROJECT_SOURCE_DIR}/p/ssSimp DESTINATION ${run_dir}/p)
foreach(file IN ITEMS pm.p ssEval.p ssObs)
  configure_file(data/${file} ${run_dir}/p/ssSimp/${file} COPYONLY)
endforeach()
add_test(NAME pm.standalone
  COMMAND pmStandalone p/ssSimp/pm.p p/ssSimp/ssEval.p
  WORKING_DIRECTORY ${run_dir})
set_tests_properties(pm.standalone PROPERTIES
  ENVIRONMENT "D2K_MODULE_DIR=${PROJECT_BINARY_DIR}/plugins"
  PASS_REGULAR_EXPRESSION "Generated 15 configurations")
