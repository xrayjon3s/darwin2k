# svd-lapack.cxx is left out: svdSupportNew2.cxx does not use LAPACK yet.
d2k_add_library(svd
  SOURCES
    matsvd.cxx
    svdNew.cxx
    types.cxx
  HEADERS
    matsvd.h
  DEPENDS
    ddmisc
    tmatrix)
