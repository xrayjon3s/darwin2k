# Unit tests, in one directory per library. Each directory with a
# CMakeLists.txt is picked up automatically.
file(GLOB test_dirs CONFIGURE_DEPENDS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}
  */CMakeLists.txt)
foreach(file IN LISTS test_dirs)
  get_filename_component(dir ${file} DIRECTORY)
  add_subdirectory(${dir})
endforeach()
