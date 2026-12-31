d2k_add_program(evStandalone
  SOURCES evstandalone.cxx
  DEPENDS synNoDisp d2k_all)
d2k_add_program(d2kSim
  SOURCES d2kSimMain.cxx
  DEPENDS synNoDisp d2k_all)

d2k_add_program(evaluator
  SOURCES evmain.cxx evcomm.cxx
  DEPENDS synNoDisp pmCore d2k_all)
