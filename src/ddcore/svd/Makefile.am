CXXFLAGS = -g 
if D2K_USE_LAPACK
SVDLAPACK_C = svd-lapack.cxx
SVDLAPACK_H = svd-lapack.cxx
else
SVDLAPACK_C =
SVDLAPACK_H =
endif

d2klib_LIBRARIES = libsvd.a
libsvd_a_SOURCES = types.cxx matsvd.cxx svdNew.cxx $(SVDLAPACK_C)

d2kinclude_HEADERS = matsvd.h $(SVDLAPACK_H)
noinst_HEADERS = svd-core.h

INCLUDES= -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix/

