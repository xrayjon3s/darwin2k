d2kinclude_HEADERS = matrix.h mathClasses.h matrixAux.h svd.h svector.h
noinst_HEADERS = svdconfig.h

d2klib_LIBRARIES = libtmatrix.a

libtmatrix_a_SOURCES = \
 matrix.cxx matrixAux.cxx ludcmp.cxx ludnew.cxx \
 ludSupport.cxx svdSupportNew2.cxx

INCLUDES= -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/svd/ \
 -I$(top_srcdir)/src/d2k/db/
