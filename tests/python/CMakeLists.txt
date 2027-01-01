find_package(Python3 3.8 COMPONENTS Interpreter)
if(NOT Python3_FOUND)
  message(STATUS "Python 3.8 not found: not testing the Python module")
  return()
endif()

add_test(NAME python.darwin2k
  COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/darwin2k_test.py)
add_test(NAME python.darwin2k_mcp
  COMMAND ${Python3_EXECUTABLE} -B
    ${CMAKE_CURRENT_SOURCE_DIR}/darwin2k_mcp_test.py)
set_tests_properties(python.darwin2k python.darwin2k_mcp PROPERTIES ENVIRONMENT
  "D2K_PROGRAM=$<TARGET_FILE:d2kAgent>;D2K_EV_STANDALONE=$<TARGET_FILE:evStandalone>;D2K_MODULE_DIR=${PROJECT_BINARY_DIR}/plugins;D2K_DEMO_COPY=${PROJECT_BINARY_DIR}/src/d2k/test/demo")
