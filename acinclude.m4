
dnl Usage D2K_PATH_XFORMS: Checks for xforms library and flags
AC_DEFUN(D2K_PATH_XFORMS,[
AC_ARG_ENABLE(xforms,
 [  --enable-xforms         Enable use of xforms (enabled by default)])
AC_SUBST(D2K_FORMS_LIBS)
AC_SUBST(D2K_FORMS_CPPFLAGS)
### Check for xforms library
xforms_ldflags_save=$LDFLAGS
xforms_libs_save=$LIBS
LDFLAGS="$LDFLAGS $X_PRE_LIBS $X_LIBS"
AC_CHECK_LIB(forms, fl_initialize, 
 D2K_FORMS_LIBS="$X_PRE_LIBS $X_LIBS -lforms -lX11 $X_EXTRA_LIBS",
 AC_CHECK_LIB(xforms, fl_initialize,
  D2K_FORMS_LIBS="$X_PRE_LIBS $X_LIBS -lxforms -lX11 $X_EXTRA_LIBS",
  D2K_FORMS_LIBS=none, -lX11 $X_EXTRA_LIBS -lm), -lX11 $X_EXTRA_LIBS -lm)
if test none '!=' "$D2K_FORMS_LIBS"; then 
### Check for xforms headers
xforms_cppflags_save=$CPPFLAGS
CPPFLAGS=$D2K_X_CPPFLAGS
AC_CHECK_HEADER(X11/forms.h,
 changequote(<<, >>)dnl
 D2K_FORMS_CPPFLAGS=`echo $D2K_X_CPPFLAGS \
  | sed 's/\(-I[[^ ]]*\/include\)\(\b\)/\1 \1\/X11\2/g'`,
 changequote([, ])dnl
  AC_CHECK_HEADER(forms.h,
   D2K_FORMS_CPPFLAGS=$D2K_X_CPPFLAGS,
   AC_MSG_ERROR(No header file found for xforms)))
LIBS=$D2K_FORMS_LIBS
AC_CHECK_FUNC(fl_add_glcanvas, D2K_XFORMS_HAS_GL=yes, D2K_XFORMS_HAS_GL=no)
dnl AC_CHECK_FUNC(fl_initialize, D2K_XFORMS_HAS_GL=yes, D2K_XFORMS_HAS_GL=no)
CPPFLAGS=$xforms_cppflags_save
unset xforms_cppflags_save
fi
LDFLAGS=$xforms_ldflags_save
unset xforms_ldflags_save
LIBS=$xforms_libs_save
unset xforms_libs_save
])
dnl Usage AC_PATH_GL
AC_DEFUN(AC_PATH_GL,[
path_gl_ldflags_save=$LDFLAGS
if test '!' -z "$X_PRE_LIBS$X_LIBS"; then
  LDFLAGS="$LDFLAGS $X_PRE_LIBS $X_LIBS"
fi
AC_SUBST(GLLIB)
AC_CHECK_LIB(MesaGL,glBegin,GLLIB="-lMesaGL")
AC_CHECK_LIB(GL,glBegin,GLLIB="-lGL")
LDFLAGS=$path_gl_ldflags_save
unset path_gl_ldflags_save
])
dnl Usage AC_PATH_GLU
AC_DEFUN(AC_PATH_GLU,[
path_glu_ldflags_save=$LDFLAGS
if test '!' -z "$X_PRE_LIBS$X_LIBS"; then
  LDFLAGS="$LDFLAGS $X_PRE_LIBS $X_LIBS"
fi
AC_SUBST(GLULIB)
AC_CHECK_LIB(MesaGLU,gluErrorString,GLULIB="-lMesaGLU",,$GLLIB -lm)
AC_CHECK_LIB(GLU,gluErrorString,GLULIB="-lGLU",,$GLLIB -lm)
LDFLAGS=$path_glu_ldflags_save
unset path_glu_ldflags_save
])
dnl --- Figure-out how to use RTC, if it is available --
AC_DEFUN(AC_PATH_RTC,[
AC_ARG_WITH(rtc,
 [  --with-rtc=<dir>        Look for RTC here (or --without-rtc)])
AC_SUBST(D2K_RTC_LIBS)
AC_SUBST(D2K_RTC_CPPFLAGS)
if test x$with_rtc '!=' xno; then
    if test '!' -z $with_rtc; then
	changequote(<<, >>)dnl
	if echo $with_rtc | egrep -e '^[^\/]' > /dev/null; then
	    AC_MSG_ERROR(RTC directory must be absolute)
	fi
	changequote([, ])dnl
	D2K_RTC_CPPFLAGS="-I$with_rtc/include"
	case $host_os in
	linux-gnu)
	    rtc_ldflags="-L$with_rtc/lib/linux22/" ;;
	irix-sgi)
	    rtc_ldflags="-L$with_rtc/lib/irix62/" ;;
	*)
	    with_rtc=no ;;
	esac
    fi
    if test x$with_rtc '!=' xno; then
	rtc_ldflags_save=$LDFLAGS
	LDFLAGS="$LDFLAGS $rtc_ldflags"
	AC_CHECK_LIB(rtc, rtcConnect,
		     D2K_RTC_LIBS="$rtc_ldflags -lrtc", with_rtc=no)
	LDFLAGS=$rtc_ldflags_save
	unset rtc_ldflags_save
    fi
    if test x$with_rtc '!=' xno; then
	rtc_cppflags_save=$CPPFLAGS
	CPPFLAGS="$CPPFLAGS $D2K_RTC_CPPFLAGS"
	AC_CHECK_HEADER(rtc.h, ,
			AC_MSG_ERROR(rtc library found but not header))
	CPPFLAGS=$rtc_cppflags_save
	unset rtc_cppflags_save
    fi
fi
])
