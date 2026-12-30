# Provides Eigen3::Eigen. Only the headers are used, so that Eigen's own
# CMakeLists.txt (tests, documentation, ...) is not included: SOURCE_SUBDIR
# names a directory without one.
include(FetchContent)
FetchContent_Declare(eigen
  URL https://gitlab.com/libeigen/eigen/-/archive/3.4.1/eigen-3.4.1.tar.gz
  URL_HASH SHA256=b93c667d1b69265cdb4d9f30ec21f8facbbe8b307cf34c0b9942834c6d4fdbe2
  SOURCE_SUBDIR Eigen
  SYSTEM)
FetchContent_MakeAvailable(eigen)
add_library(d2k_eigen INTERFACE)
add_library(Eigen3::Eigen ALIAS d2k_eigen)
target_include_directories(d2k_eigen SYSTEM INTERFACE ${eigen_SOURCE_DIR})
