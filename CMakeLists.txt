cmake_minimum_required(VERSION 3.27)

project(darwin2k
  VERSION 0.92
  DESCRIPTION "Simulation and evolutionary design for robotics"
  HOMEPAGE_URL "https://github.com/xrayjon3s/darwin2k"
  LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# The static libraries may end up inside plugins (see src/d2k/apl).
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  message(WARNING "darwin2k is developed with clang; "
    "${CMAKE_CXX_COMPILER_ID} is not tested. Use 'cmake --preset default'.")
endif()

# String literals are passed as "char *" in several hundred places, and "??"
# appears in strings and comments.
add_compile_options(-Wno-writable-strings -Wno-trigraphs)

# RelWithDebInfo is the default build type.
string(REPLACE "-O2" "-O3" CMAKE_C_FLAGS_RELWITHDEBINFO
  "${CMAKE_C_FLAGS_RELWITHDEBINFO}")
string(REPLACE "-O2" "-O3" CMAKE_CXX_FLAGS_RELWITHDEBINFO
  "${CMAKE_CXX_FLAGS_RELWITHDEBINFO}")

option(D2K_NATIVE_ARCH
  "Use all instructions of this computer's processor (the programs may not \
run on others)" ON)
if(D2K_NATIVE_ARCH)
  include(CheckCXXCompilerFlag)
  check_cxx_compiler_flag(-march=native D2K_HAS_MARCH_NATIVE)
  if(D2K_HAS_MARCH_NATIVE)
    add_compile_options(-march=native)
  endif()
endif()
# Without this, some compilers combine multiplications and additions if the
# processor can, so results would depend on the computer.
add_compile_options(-ffp-contract=off)

option(D2K_WITH_XFORMS "Build the XForms/OpenGL displays and GUI programs" OFF)
option(D2K_WITH_VIEWER "Build the displays that use GLFW and Dear ImGui" OFF)
option(D2K_WITH_RTC
  "Build the distributed evaluator and population manager (needs RTC)" OFF)

include(CTest)
include(GNUInstallDirs)
list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
include(D2kTargets)

include(EigenDependency)
find_package(BISON 3.0 REQUIRED)
find_package(FLEX REQUIRED)
if(D2K_WITH_XFORMS)
  find_package(OpenGL REQUIRED COMPONENTS OpenGL GLX)
  find_package(X11 REQUIRED)
  find_package(XForms REQUIRED)
endif()
if(D2K_WITH_VIEWER)
  include(ViewerDependencies)
endif()
if(D2K_WITH_RTC)
  find_package(RTC REQUIRED)
endif()

# Plugins are looked up here at run time unless D2K_MODULE_DIR is set in the
# environment.
set(D2K_MODULE_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/darwin2k)
include(CheckIncludeFile)
check_include_file(string.h HAVE_STRING_H)
check_include_file(strings.h HAVE_STRINGS_H)
check_include_file(unistd.h HAVE_UNISTD_H)
configure_file(cmake/d2kconfig.h.in d2kconfig.h)

add_subdirectory(src)
if(BUILD_TESTING)
  include(GoogleTestDependency)
  add_subdirectory(tests)
endif()

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/d2kconfig.h
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/darwin2k)
