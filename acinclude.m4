AC_SUBST(D2K_LDFLAGS)
D2K_LDFLAGS="$LDFLAGS"

dnl Usage D2K_XML: Checks for libxml, glib, and popt
AC_DEFUN(D2K_XML,[
AC_SUBST(D2K_XML_CPPFLAGS)
AC_SUBST(D2K_XML_LIBS)
AC_SUBST(D2K_POPT_LIBS)
AC_ARG_ENABLE(xml,
 [ --enable-xml             Enable compilation of XML support])
xml_ldflags_save=$LDFLAGS
xml_cppflags_save=$CPPFLAGS
xml_libs_save=$LIBS
LIBS="$LIBS -lpopt"
if test "$enable_phooey"; then
    enable_xml=yes
fi
if test "$enable_xml" = no; then
    enable_xml=''
fi
AC_CHECK_LIB(popt, poptGetContext, D2K_POPT_LIBS=-lpopt, enable_xml='')
if test "$enable_xml"; then
    D2K_XML_LIBS=$D2K_POPT_LIBS
    AM_PATH_GLIB(1.2.0, , enable_xml='')
fi
if test "$enable_xml"; then
    AC_PATH_PROG(XMLCONF,xml-config,no)
    AC_PATH_PROG(GNOMECONF,gnome-config,no)
    if test $XMLCONF '!=' no; then
        D2K_XML_CPPFLAGS="`$XMLCONF --cflags`"
        D2K_XML_LIBS="`$XMLCONF --libs` $D2K_XML_LIBS"
    elif test $GNOMECONF '!=' no; then
        D2K_XML_CPPFLAGS="`$GNOMECONF --cflags xml`"
        D2K_XML_LIBS="`$GNOMECONF --libs xml` $D2K_XML_LIBS"
    else
        enable_xml=''
    fi
fi
if test "$enable_xml"; then
    AM_PATH_GLIB(1.2.0, , enable_xml='')
fi
if test "$enable_xml"; then
    D2K_XML_CPPFLAGS="$D2K_XML_CPPFLAGS $GLIB_CFLAGS"
    D2K_XML_LIBS="$D2K_XML_LIBS $GLIB_LIBS"
else
    unset D2K_XML_CPPFLAGS
    unset D2K_XML_LIBS
fi
LIBS=$xml_libs_save
unset xml_libs_save
LDFLAGS=$xml_ldflags_save
unset xml_ldflags_save
CPPFLAGS=$xml_cppflags_save
unset xml_cppflags_save
])

dnl Usage D2K_GTKGL: Checks for Gtk, glade, and GtkGLArea
AC_DEFUN(D2K_GTKGL,[
AC_SUBST(D2K_GTKGL_CPPFLAGS)
AC_SUBST(D2K_GTKGL_LIBS)
AC_ARG_ENABLE(gtk,
 [  --enable-gtk            Enable generation of Gtk interface (experimental)])
if test "$enable_gtk" = no; then
    enable_gtk=''
fi
gtkgl_ldflags_save=$LDFLAGS
gtkgl_cppflags_save=$CPPFLAGS
gtkgl_libs_save=$LIBS
if test -z "$GLULIB"; then enable_gtk=''; fi
if test x$enable_gtk '=' xno; then enable_gtk=''; fi
if test "$enable_gtk"; then
    AM_PATH_GTK(1.2.0, , enable_gtk='')
fi

if test "$enable_gtk"; then
    AM_PATH_LIBGLADE( , enable_gtk='')
fi

if test "$enable_gtk"; then
    LIBS="$LIBS $GTK_LIBS $GLLIB $GLULIB"
    AC_CHECK_LIB(gtkgl, gtk_gl_area_new, , enable_gtk='')
fi
if test "$enable_gtk"; then
    D2K_GTKGL_CPPFLAGS="$GTK_CFLAGS $LIBGLADE_CFLAGS"
    D2K_GTKGL_LDFLAGS="$LIBGLADE_LIBS $GTK_LIBS $GLLIB $GLULIB"
else
    D2K_GTKGL_CPPFLAGS=''
    D2K_GTKGL_LDFLAGS=''
fi
LIBS=$gtkgl_libs_save
unset gtkgl_libs_save
LDFLAGS=$gtkgl_ldflags_save
unset gtkgl_ldflags_save
CPPFLAGS=$gtkgl_cppflags_save
unset gtkgl_cppflags_save
])
dnl Usage D2K_PATH_XFORMS: Checks for xforms library and flags
AC_DEFUN(D2K_PATH_XFORMS,[
AC_ARG_ENABLE(xforms,
 [  --enable-xforms         Enable use of xforms (enabled by default)])
AC_SUBST(D2K_FORMS_LIBS)
AC_SUBST(D2K_FORMS_CPPFLAGS)
xforms_ldflags_save=$LDFLAGS
xforms_libs_save=$LIBS
if test -z "$enable_xforms"; then enable_xforms='yes'; fi
if test x$enable_xforms '=' xno; then enable_xforms=''; fi
### Check for xforms library
if test "$enable_xforms"; then
    LDFLAGS="$LDFLAGS $X_PRE_LIBS $X_LIBS"
    AC_CHECK_LIB(Xpm, xpmSetInfo, LIBXPM=-lXpm,, -lXext -lX11 $X_EXTRA_LIBS -lm)
    AC_CHECK_LIB(forms, fl_initialize, 
        D2K_FORMS_LIBS="$X_PRE_LIBS $X_LIBS -lforms -lXext -lX11 $LIBXPM $X_EXTRA_LIBS",
	[AC_CHECK_LIB(xforms, fl_initialize,
            D2K_FORMS_LIBS="$X_PRE_LIBS $X_LIBS -lxforms -lXext -lX11 $LIBXPM $X_EXTRA_LIBS",
	    enable_xforms='', -lXext -lX11 $LIBXPM $X_EXTRA_LIBS -lm)],
	-lXext -lX11 $LIBXPM $X_EXTRA_LIBS -lm)
fi
if test "$enable_xforms"; then 
### Check for xforms headers
    xforms_cppflags_save=$CPPFLAGS
    CPPFLAGS=$D2K_X_CPPFLAGS
    AC_CHECK_HEADER(X11/forms.h,
	D2K_FORMS_CPPFLAGS=`echo $D2K_X_CPPFLAGS \
	  | [[sed 's/\(-I[^ ]*\/include\)\(\b\)/\1 \1\/X11\2/g'`]],
    	[AC_CHECK_HEADER(forms.h,
	    D2K_FORMS_CPPFLAGS=$D2K_X_CPPFLAGS,
	    [AC_MSG_ERROR(No header file found for xforms)])])
    LIBS="$GLLIB $D2K_FORMS_LIBS -lm"
    AC_CHECK_FUNC(fl_add_glcanvas, D2K_XFORMS_HAS_GL=yes, D2K_XFORMS_HAS_GL=no)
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
AC_SUBST(GLLIB)
AC_CHECK_LIB(MesaGL,glBegin,GLLIB="-lMesaGL",,$D2K_X_LIBS)
AC_CHECK_LIB(GL,glBegin,GLLIB="-lGL",,$D2K_X_LIBS)
])
dnl Usage AC_PATH_GLU
AC_DEFUN(AC_PATH_GLU,[
AC_SUBST(GLULIB)
AC_CHECK_LIB(MesaGLU,gluErrorString,GLULIB="-lMesaGLU",,$GLLIB $D2K_X_LIBS -lm)
AC_CHECK_LIB(GLU,gluErrorString,GLULIB="-lGLU",,$GLLIB $D2K_X_LIBS -lm)
])
dnl --- Figure-out how to use RTC, if it is available --
AC_DEFUN(AC_PATH_RTC,[
AC_ARG_WITH(rtc,
 [  --with-rtc=<dir>        Look for RTC here (or --without-rtc)])
AC_SUBST(D2K_RTC_LIBS)
AC_SUBST(D2K_RTC_CPPFLAGS)
if test x$with_rtc '!=' xno; then
    if test '!' -z "$with_rtc"; then
	[if echo $with_rtc | egrep -e '^[^\/]' > /dev/null; then]
	    AC_MSG_ERROR([RTC directory must be absolute])
	fi
	D2K_RTC_CPPFLAGS="-I$with_rtc/include"
        rtc_ld_add="";

	case $host_os in
	solaris2.7)
            rtc_arch_dir="solaris55/";
	    rtc_ld_add="-lsocket -lnsl";;
	linux-gnu)
            rtc_arch_dir="linux24/";;
	irix-sgi)
            rtc_arch_dir="irix62/";;
	*)
	    rtc_arch_dir="default/";;
	esac
        if test "-e $with_rtc/lib/default"; then
	    rtc_arch_dir="default/";
        fi
        echo "Using RTC library dir: $with_rtc/lib/$rtc_arch_dir";
        rtc_ldflags="-L$with_rtc/lib/$rtc_arch_dir $rtc_ld_add";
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
			[AC_MSG_ERROR(rtc library found but not header)])
	CPPFLAGS=$rtc_cppflags_save
	unset rtc_cppflags_save
    fi
fi
])
