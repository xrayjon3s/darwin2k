CXXFLAGS = -O2
d2klib_LIBRARIES = libdyno.a
libdyno_a_SOURCES = \
	svals.cxx\
	constraint.cxx\
	contactor.cxx\
	link.cxx\
	assembly.cxx\
	patch.cxx\
	collision.cxx\
	intersect.cxx\
	dynamicSystem.cxx\
	solver.cxx\
	mechanism.cxx\
        mpoly.cxx\
	part.cxx\
	connections.cxx\
	joint.cxx\
	csolve.cxx\
	influence.cxx\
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
	patch.h
noinst_HEADERS = dynoLocal.h contactLocal.h

INCLUDES = -I$(top_srcdir)/src/ddcore/misc \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/ddcore/svd \
 -I$(top_srcdir)/src/rapid

EXTRA_DIST = 

