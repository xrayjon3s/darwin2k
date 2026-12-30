# Displays that use GLFW, Dear ImGui, and OpenGL 3.3. The names of the programs
# are those of the programs without a display, plus View.

# Everything that does not depend on the simulator or a window
d2k_add_library(viewerCore
  SOURCES
    imageFile.cxx
    logBuffer.cxx
    mesh.cxx
    orbitCamera.cxx
    simControl.cxx
  DEPENDS ddmisc)

d2k_add_library(viewer
  SOURCES
    guiWindow.cxx
    renderer.cxx
    sceneAdapter.cxx
    sceneViewer.cxx
  DEPENDS viewerCore dyno imgui glad)

d2k_add_library(dynoViewer
  SOURCES
    ../dyno/dynoDisp/dynoDisp.cxx
    dynoViewerDisplay.cxx
  DEPENDS viewer dyno)
target_include_directories(dynoViewer PUBLIC ../dyno/dynoDisp)

d2k_add_library(synViewer
  SOURCES
    ../d2k/disp/synDisp.cxx
    glDisplayHook.cxx
    jointControl.cxx
    synViewerDisplay.cxx
  DEPENDS viewer d2k_all)
target_include_directories(synViewer PUBLIC ../d2k/disp)

# Parameter files name glDisplayInit() for lookup at run time, so programs have
# to keep the whole library rather than only what they refer to.
add_library(synViewerWhole INTERFACE)
target_link_libraries(synViewerWhole INTERFACE
  $<LINK_LIBRARY:WHOLE_ARCHIVE,synViewer>)

d2k_add_program(d2kSimView
  SOURCES ../d2k/eval/d2kSimMain.cxx
  DEPENDS synViewerWhole d2k_all)
d2k_add_program(evStandaloneView
  SOURCES ../d2k/eval/evstandalone.cxx
  DEPENDS synViewerWhole d2k_all)
foreach(program IN ITEMS d2kSimView evStandaloneView)
  target_include_directories(${program} PRIVATE ../d2k/eval)
endforeach()
d2k_add_program(displayCfgView
  SOURCES ../d2k/test/displayCfgGL.cxx cfgPanel.cxx
  DEPENDS synViewerWhole d2k_all)
target_include_directories(displayCfgView PRIVATE ../d2k/test)
d2k_add_program(ctestView
  SOURCES ../d2k/test/ctest.cxx
  DEPENDS synViewerWhole d2k_all)
d2k_add_program(mtestView
  SOURCES ../dyno/test/mtest2.cxx
  DEPENDS dyno dynoAux dynoViewer)
d2k_add_program(pmStandaloneView
  SOURCES ../d2k/pm/pmeval.cxx pmPanel.cxx
  DEPENDS pmCore viewer)
if(D2K_WITH_RTC)
  d2k_add_program(evaluatorView
    SOURCES ../d2k/eval/evmain.cxx ../d2k/eval/evcomm.cxx
    DEPENDS synViewerWhole d2k_all RTC::RTC)
  target_include_directories(evaluatorView PRIVATE ../d2k/eval ../d2k/pm)
  d2k_add_program(pmView
    SOURCES ../d2k/pm/pmcomm.cxx pmPanel.cxx
    DEPENDS pmCore viewer RTC::RTC)
endif()
