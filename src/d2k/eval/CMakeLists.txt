d2k_add_program(evStandalone
  SOURCES evstandalone.cxx
  DEPENDS synNoDisp d2k_all)
d2k_add_program(d2kSim
  SOURCES d2kSimMain.cxx
  DEPENDS synNoDisp d2k_all)

if(D2K_WITH_XFORMS)
  d2k_add_program(evStandaloneGL
    SOURCES evstandalone.cxx
    DEPENDS synGLDispWhole d2k_all)
  d2k_add_program(d2kSimGL
    SOURCES d2kSimMain.cxx
    DEPENDS synGLDispWhole d2k_all)
endif()

if(D2K_WITH_RTC)
  d2k_add_program(evaluator
    SOURCES evmain.cxx evcomm.cxx
    DEPENDS synNoDisp d2k_all RTC::RTC)
  target_include_directories(evaluator PRIVATE ../pm)
  if(D2K_WITH_XFORMS)
    d2k_add_program(evaluatorGL
      SOURCES evmain.cxx evcomm.cxx
      DEPENDS synGLDispWhole d2k_all RTC::RTC)
    target_include_directories(evaluatorGL PRIVATE ../pm)
  endif()
endif()
