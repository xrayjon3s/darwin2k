#CXXFLAGS = -g -O6
d2klib_LIBRARIES = libdyno.a
libdyno_a_SOURCES = \
	constraint.cxx\
	mechanism.cxx\
	csolve.cxx\
        slices.cxx\
	link.cxx\
	joint.cxx\
	part.cxx\
	assembly.cxx\
	collision.cxx\
	contactor.cxx\
	dynamicSystem.cxx\
	influence.cxx\
	svals.cxx\
	patch.cxx\
	intersect.cxx\
	solver.cxx\
        mpoly.cxx\
	connections.cxx\
	dynoGlobals.cxx\
	volInt.cxx

d2kinclude_HEADERS = \
	dyno.h\
	dynoConstraint.h\
	dynoGlobals.h\
	dynoSvals.h\
	dynoSvOps.h\
	dynoSolver.h\
	dynoInfluence.h\
	dynoUser.h\
	dynoCollision.h\
	intersect.h\
        slices.h\
	patch.h
noinst_HEADERS = dynoLocal.h 

INCLUDES = -I$(top_srcdir)/src/ddcore/misc \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/ddcore/svd \
 -I$(top_srcdir)/src/rapid

EXTRA_DIST = 

