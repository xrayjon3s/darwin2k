dnl Process this file with autoconf to produce a configure script.

AC_INIT(src/ddcore/misc/ptrList.h)
AM_INIT_AUTOMAKE(darwin2k, 0.91a)
AM_CONFIG_HEADER(d2kconfig.h)

AC_PROG_F77
AC_PROG_CXX
AC_PROG_INSTALL
AC_LIBTOOL_DLOPEN
AC_PROG_LIBTOOL
AC_PROG_YACC
AM_PROG_LEX
AC_PATH_PROG(PERL,perl)

AC_CHECK_LIB(m,sin)
AC_PATH_XTRA
AC_CHECK_LIB(pthread,pthread_create,X_EXTRA_LIBS="$X_EXTRA_LIBS -lpthread")
D2K_X_LIBS="$X_PRE_LIBS $X_LIBS -lXext -lX11 $X_EXTRA_LIBS"
D2K_X_CPPFLAGS="$X_CFLAGS $CPPFLAGS"

dnl Trying to make linking modules somewhat portable....
LIBDL=${lt_cv_dlopen_libs:--ldl}
AC_SUBST(LIBDL)


dnl This is to enable some experimental code and not mess-up the
dnl  production package
AC_ARG_ENABLE(phooey,
 [ --enable-phooey             Experimental code from underdog])
if test "$enable_phooey" = no; then enable_phooey=""; fi
if test "$enable_phooey"; then
  AM_PATH_GLIB(1.2.0)
  if test "$GLIB_LIBS"; then
    AC_DEFINE([HAVE_GLIB],1,[Defined if we can link against glib])
  else
    enable_phooey=""
  fi
  if test "$enable_phooey"; then
    AC_DEFINE([USING_PHOOEY],1,
	      [Defined if we are using experimental underdog code])
  fi
fi
AM_CONDITIONAL(USE_PHOOEY, test "$enable_phooey")
AC_SUBST(PHOOEY_LIBS)
PHOOEY_LIBS="$GLIB_LIBS"
AC_SUBST(PHOOEY_CFLAGS)
PHOOEY_CFLAGS="$GLIB_CFLAGS"


dnl check for some header files
AC_CHECK_HEADERS(string.h bstring.h strings.h unistd.h)

dnl macros AC_PATH_GL and AC_PATH_GLU are defined in acinclude.m4
AC_PATH_GL
AC_PATH_GLU

dnl --- Support for building new XML code: config option and library checks
D2K_XML
# Used in src/d2k/xml/Makefile.am
AM_CONDITIONAL(D2KXML, test "$enable_xml")

dnl --- Can we build the new, experimental GtkGLArea interface code ---
dnl D2K_GTKGL
# Used in src/dyno/dynoDisp/Makefile.am
dnl AM_CONDITIONAL(D2KGTKGL, test "$enable_gtk")

dnl --- Figure-out how to use XFORMS, if it is available --
if test -z "$GLULIB" -o x$enable_xforms '=' xno; then
    AC_MSG_WARN(Not building display targets: they require xforms + GL + GLU)
    enable_xforms=''
else
dnl macro D2K_PATH_XFORMS is defined in acinclude.m4
    D2K_PATH_XFORMS
fi
# Used in src/d2k/disp/Makefile.am,
#         src/d2k/eval/Makefile.am,
#         src/d2k/pm/Makefile.am,
#         src/dyno/dynoDisp/Makefile.am
AM_CONDITIONAL(D2KXFORMS, test "$enable_xforms")
# Used in src/d2k/disp/Makefile.am, src/dyno/dynoDisp/Makefile.am
AM_CONDITIONAL(D2KXFORMS_HASGL, test x$D2K_XFORMS_HAS_GL '!=' xno)

AC_PATH_RTC
# Used in src/d2k/eval/Makefile.am, src/d2k/pm/Makefile.am
AM_CONDITIONAL(D2KRTC, test x$with_rtc '!=' xno)

AC_ARG_ENABLE(lapack,
 [ --enable-lapack             Use Lapack (www.netlib.org)])
AC_SUBST(BLAS_LIBS)
AC_SUBST(LAPACK_LIBS)
BLAS_LIBS=""
LAPACK_LIBS=""
if test "$enable_lapack" = no; then enable_lapack=""; fi
if test "$enable_lapack"; then
  if test "$F77"; then
    AC_F77_LIBRARY_LDFLAGS
    AC_F77_DUMMY_MAIN
    AC_F77_WRAPPERS
    AC_F77_FUNC(dscal, BLASCHECKFN)
    AC_F77_FUNC(dsyev, LAPACKCHECKFN)
    AC_CHECK_LIB(blas,$BLASCHECKFN,BLAS_LIBS="-lblas $FLIBS",,$FLIBS)
    if test "$BLAS_LIBS"; then
	AC_CHECK_LIB(lapack,$LAPACKCHECKFN,LAPACK_LIBS="-llapack $BLASLIBS",,$BLAS_LIBS)
    fi
  fi
fi
AM_CONDITIONAL(D2K_USE_LAPACK, test "$LAPACK_LIBS")
if test "$LAPACK_LIBS"; then
    AC_DEFINE([HAVE_LAPACK],1,[Defined if we can link against Lapack])
fi

# Directory for installing D2K shared-library modules
d2kmoduledir=$libdir/darwin2k
AC_SUBST(d2kmoduledir)
D2KPREFIX=$prefix
if test x$D2KPREFIX = xNONE; then
  D2KPREFIX="/usr/local"
fi
D2KMODULEDIR=`echo $d2kmoduledir | sed -e 's|${exec_prefix}|'"$D2KPREFIX"'|'`
AC_DEFINE_UNQUOTED(D2KMODULEDIR, "$D2KMODULEDIR",
          Where shared libraries will be installed)

# Directory for installing D2K libraries
d2klibdir=$libdir/darwin2k
AC_SUBST(d2klibdir)

# Directory for installing D2K include files
d2kincludedir=$includedir/darwin2k
AC_SUBST(d2kincludedir)

# Directory for installing D2K bin files
D2KBINDIR=`echo $bindir | sed -e 's|${exec_prefix}|'"$D2KPREFIX"'|'`
AC_SUBST(D2KBINDIR)

# Directory for installing D2K data files
d2kdatadir=`echo $datadir | sed -e 's|${exec_prefix}|'"$D2KPREFIX"'|'`
AC_SUBST(d2kdatadir)

# Directory for darwin2k-makemod
d2kmmdatadir=$datadir/darwin2k-makemod
AC_SUBST(d2kmmdatadir)


AC_OUTPUT([darwin2k-config
 makeModule/Makefile
 makeModule/darwin2k-makeplugin
 Makefile
 src/Makefile
 src/ddcore/Makefile
 src/ddcore/matrix/Makefile
 src/ddcore/misc/Makefile
 src/ddcore/svd/Makefile
 src/d2k/Makefile
 src/d2k/misc/Makefile
 src/d2k/d2kcore/Makefile
 src/d2k/db/Makefile
 src/d2k/modules/Makefile
 src/d2k/collision/Makefile
 src/d2k/ctrl/Makefile
 src/d2k/terrain/Makefile
 src/d2k/metrics/Makefile
 src/d2k/sensors/Makefile
 src/d2k/eval/Makefile
 src/d2k/disp/Makefile
 src/d2k/pm/Makefile
 src/d2k/test/Makefile
 src/d2k/apl/Makefile
 src/d2k/apl/path/Makefile
 src/d2k/apl/ff/Makefile
 src/d2k/apl/rover/Makefile
 src/d2k/apl/demos/Makefile
 src/d2k/xml/Makefile
 src/rapid/Makefile
 src/dyno/Makefile
 src/dyno/mechanism/Makefile
 src/dyno/dynoDisp/Makefile
 src/dyno/dynoAux/Makefile
 src/dyno/test/Makefile
 src/dyno/test/dyno-demos
 src/d2k/test/d2k-demos
])

if test "$enable_xforms"; then
    echo "--- Configured to build XForms/OpenGL targets ---"
else
    echo "--- Configured *not* to build XForms/OpenGL targets ---"
fi
if test x$with_rtc '=' xno; then
    echo "--- Configured *not* to build RTC-dependent targets ---"
else
    echo "--- Configured to build RTC-dependent targets ---"
fi
if test -z "$enable_xml"; then
    echo "--- Configured *not* to build XML support ---"
else
    echo "--- Configured to build XML support ---"
fi
if test "$enable_phooey"; then
    echo "--- Cool!  You're got Phooey! ---"
fi
