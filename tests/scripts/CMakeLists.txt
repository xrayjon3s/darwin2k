find_package(Python3 3.8 COMPONENTS Interpreter)
if(NOT Python3_FOUND)
  message(STATUS "Python 3.8 not found: not testing the scripts")
  return()
endif()

add_test(NAME scripts.to_hjson
  COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/to_hjson_test.py)
add_test(NAME scripts.tools
  COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/tools_test.py)
