#! /bin/sh

export D2K_HOME=`pwd`;

echo "d2k home = $D2K_HOME";

if [ -f ./config/host.def ]; then
echo ""
echo "*******NOTE*******"
  echo "Leaving config/host.def in place"
  echo "If you are updating, please check site.def for new flags"
echo "******************"
echo ""
else
  echo "Creating host.def"
  cp ./config/site.def ./config/host.def
fi

cd ./config
./setup

export _D2K_ARCH=`uname`
export _D2K_RELEASE=`uname -r`

if [ "$_D2K_ARCH" = "Linux" ]; then
  echo "Detected Linux"
  export LIBARCH="lin"
else 
  if [ "$_D2K_ARCH" = "Irix" ]; then 
    echo "Detected Irix"
    if [ $_D2K_RELEASE -gt 6.39 ]; then
      export LIBARCH="irix64"
      echo "Detected 6.4 or higher"
    else
      export LIBARCH="irix62"
      echo "Using Irix 6.2 configuration"
    fi
  fi
fi

echo ""
echo "*******NOTE*******"
echo "You should edit host.def if your GL/MesaGL or Forms libraries"
echo "and include files are not in /usr/X11R6/lib and /usr/X11R6/include"
echo "respectively."
echo ""
echo "You should also add these lines to your .cshrc, .tcshrc, or .bashrc:"
echo ""
echo "csh/tcsh users:"
echo "  setenv D2K_HOME $D2K_HOME"
echo "  setenv LD_LIBRARY_PATH $D2K_HOME/lib/$LIBARCH"
echo ""
echo "bash users:"
echo "  export D2K_HOME=$D2K_HOME"
echo "  export LD_LIBRARY_PATH=$D2K_HOME/lib/$LIBARCH"
echo
