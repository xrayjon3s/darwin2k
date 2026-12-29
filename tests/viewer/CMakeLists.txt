# None of these tests opens a window.
if(NOT D2K_WITH_VIEWER)
  return()
endif()

d2k_add_unit_test(viewer_core_test
  SOURCES
    image_file_test.cxx
    log_buffer_test.cxx
    mesh_test.cxx
    orbit_camera_test.cxx
    sim_control_test.cxx
  DEPENDS viewerCore)

d2k_add_unit_test(viewer_adapter_test
  SOURCES
    joint_control_test.cxx
    scene_adapter_test.cxx
  DEPENDS synViewer d2k_all)
target_compile_definitions(viewer_adapter_test PRIVATE
  DEMO_DIR="${PROJECT_SOURCE_DIR}/src/d2k/test/demo")
