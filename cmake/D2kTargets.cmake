# Helpers shared by the CMakeLists.txt files under src/.

# d2k_add_library(<name>
#   SOURCES <file>...
#   [HEADERS <file>...]    installed to include/darwin2k
#   [DEPENDS <target>...]) public link dependencies
#
# The library's own directory becomes a public include directory. The libraries
# refer to each other in cycles, so they have to stay static for now.
function(d2k_add_library name)
  cmake_parse_arguments(PARSE_ARGV 1 ARG "" "" "SOURCES;HEADERS;DEPENDS")
  add_library(${name} STATIC ${ARG_SOURCES} ${ARG_HEADERS})
  target_include_directories(${name} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
    $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}>)
  target_link_libraries(${name} PUBLIC ${ARG_DEPENDS})
  # Selects <foo.h> over <darwin2k/foo.h> for our own headers.
  target_compile_definitions(${name} PUBLIC
    $<BUILD_INTERFACE:D2K_INTERNAL=>)
  install(TARGETS ${name}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/darwin2k)
  if(ARG_HEADERS)
    install(FILES ${ARG_HEADERS}
      DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/darwin2k)
  endif()
endfunction()

# d2k_add_program(<name> SOURCES <file>... [DEPENDS <target>...])
#
# Programs export their symbols, since plugins resolve against them.
function(d2k_add_program name)
  cmake_parse_arguments(PARSE_ARGV 1 ARG "" "" "SOURCES;DEPENDS")
  add_executable(${name} ${ARG_SOURCES})
  target_link_libraries(${name} PRIVATE ${ARG_DEPENDS})
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  set_target_properties(${name} PROPERTIES
    ENABLE_EXPORTS ON
    RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/bin)
  install(TARGETS ${name} RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endfunction()

# d2k_add_plugin(<name> SOURCES <file>...)
#
# Builds lib<name>.so, loaded with dlopen() by the evaluators. Plugins only
# take include paths from the darwin2k libraries; the symbols come from the
# program that loads them.
function(d2k_add_plugin name)
  cmake_parse_arguments(PARSE_ARGV 1 ARG "" "" "SOURCES")
  add_library(${name} MODULE ${ARG_SOURCES})
  target_link_libraries(${name} PRIVATE $<COMPILE_ONLY:d2k_all>)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  set_target_properties(${name} PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/plugins)
  install(TARGETS ${name} LIBRARY DESTINATION ${D2K_MODULE_INSTALL_DIR})
endfunction()

# d2k_add_unit_test(<name> SOURCES <file>... [DEPENDS <target>...])
#
# Builds a GoogleTest program and registers each of its tests with CTest as
# unit.<suite>.<test>.
function(d2k_add_unit_test name)
  cmake_parse_arguments(PARSE_ARGV 1 ARG "" "" "SOURCES;DEPENDS")
  add_executable(${name} ${ARG_SOURCES})
  target_link_libraries(${name} PRIVATE
    ${ARG_DEPENDS} GTest::gtest_main GTest::gmock)
  target_include_directories(${name} PRIVATE ${PROJECT_SOURCE_DIR}/tests/support)
  set_target_properties(${name} PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
  gtest_discover_tests(${name} TEST_PREFIX unit. DISCOVERY_MODE PRE_TEST)
endfunction()
