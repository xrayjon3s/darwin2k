EXTRA_PROGRAMS = displayCfgGL ctestGL wtestGL ttestGL
bin_PROGRAMS = @GLTESTPROGS@

BASELIBS = \
 -lsyndb\
 -lcfg\
 -lcoll\
 -lmechanism\
 -lmetric\
 -lmodules\
 -lplan\
 -lterrain\
 -lctrl\
 -ltmatrix\
 -lsvd

STDGLLIBS = -lddmisc -ld2kmisc -lrapid \
 $(D2K_FORMS_LIBS) $(GLLIB) $(GLULIB) -lm

displayCfgGL_SOURCES = displayCfgGL.cxx guiControl.cxx cfgGUI.cxx
displayCfgGL_LDFLAGS = -export-dynamic
displayCfgGL_LDADD   = -levalDispGL -lsynGLDisp $(BASELIBS) $(STDGLLIBS)

ctestGL_SOURCES = ctest.cxx
ctestGL_LDFLAGS = -export-dynamic
ctestGL_LDADD   = -levalDispGL -lsynGLDisp $(BASELIBS) $(STDGLLIBS)

wtestGL_SOURCES = wtest.cxx
wtestGL_LDFLAGS = -export-dynamic
wtestGL_LDADD   = -levalDispGL -lsynGLDisp $(BASELIBS) $(STDGLLIBS)

ttestGL_SOURCES = ttest.cxx
ttestGL_LDFLAGS = -export-dynamic
ttestGL_LDADD   = -levalDispGL -lsynGLDisp $(BASELIBS) $(STDGLLIBS)


INCLUDES = $(D2K_FORMS_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/cfg \
 -I$(top_srcdir)/src/d2k/mechanism/ \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/eval \
 -I$(top_srcdir)/src/d2k/plan \
 -I$(top_srcdir)/src/d2k/terrain \
 -I$(top_srcdir)/src/d2k/pm \
 -I$(top_srcdir)/src/d2k/disp \
 -I$(top_srcdir)/src/rapid

LDFLAGS = -L$(top_builddir)/src/ddcore/misc \
 -L$(top_builddir)/src/ddcore/matrix \
 -L$(top_builddir)/src/ddcore/svd \
 -L$(top_builddir)/src/d2k/misc/ \
 -L$(top_builddir)/src/d2k/db \
 -L$(top_builddir)/src/d2k/cfg \
 -L$(top_builddir)/src/d2k/mechanism/ \
 -L$(top_builddir)/src/d2k/collision \
 -L$(top_builddir)/src/d2k/modules \
 -L$(top_builddir)/src/d2k/ctrl \
 -L$(top_builddir)/src/d2k/metrics \
 -L$(top_builddir)/src/d2k/eval \
 -L$(top_builddir)/src/d2k/plan \
 -L$(top_builddir)/src/d2k/terrain \
 -L$(top_builddir)/src/d2k/pm \
 -L$(top_builddir)/src/d2k/disp \
 -L$(top_builddir)/src/rapid

EXTRA_DIST = apTest.cxx bushTest.cxx cfg.l cfgGUI.fd cfgGUI.h \
 componentTest.cxx controlTest.cxx controlTest2.cxx countTopo.cxx \
 db.l defdyn.cxx disp.p displayBody.cxx displayPayload.cxx \
 dynSimple.l dynTest.cxx dynTest2.cxx dynTest3.cxx eqtest.cxx evalTest.cxx \
 ffCtrlTest.cxx ffdyntest.cxx ffdyntest2.cxx \
 ffold.cxx ffpayload ffpayload-big ffpayload-small ffpayload2 \
 fftest.l fftest3.l fftest4.l fftest5.l \
 forceTest.cxx forceTest2.cxx forceTest3.cxx \
 genTest2.cxx guiControl.cxx guiControl.h hooks.cxx \
 makeMaps.cxx moduleTest.cxx rover.l stabilityTest.cxx subTest.cxx \
 svdyntest.cxx svdyntest2.cxx svtest.cxx testShapes.cxx testShapes.h

dist-hook:
	mkdir $(distdir)/cfgs
	cp -r $(srcdir)/cfgs $(distdir)
	mkdir $(distdir)/demo
	cp -r $(srcdir)/demo $(distdir)

#
# Inventor targets
#
# InstallBinary(displayCfg,IV_DISP_OBJ,IV_LIBS,STD_IV_LIBS,irix62)
# InstallBinary(ctest,CTEST_OBJ,IV_LIBS,STD_IV_LIBS,irix62)
# InstallBinary(wtest,WTEST_OBJ,IV_LIBS,STD_IV_LIBS,irix62)

# IV_DISP_OBJ = displayCfg guiControl cfgGUI
# OBJ6 = forceTest
# OBJ7 = forceTest3
# OBJ9 = svtest
# OBJ10 = ffdyntest2
# #BJ10 = ffCtrlTest
# #BJ11 = svdyntest
# COMP_OBJ = componentTest
# TOPO_OBJ = countTopo
# PAYLOAD_OBJ = displayPayload

