# Stand-in for programs without graphics
d2k_add_library(synNoDisp
  SOURCES synDisp.cxx
  HEADERS synDisp.h
  DEPENDS ctrl d2k terrain)
