#!/bin/sh

export D2K_HOME=`pwd`;

echo "d2k home = $D2K_HOME";

export _D2K_ARCH=`uname`
export _D2K_RELEASE=`uname -r`

if [ "$_D2K_ARCH" = "Linux" ]; then
  echo "Detected Linux"
  export LIBARCH="lin"
else 
  if [ "$_D2K_ARCH" = "IRIX64" ]; then 
    export LIBARCH="irix64"
    echo "Detected 6.4 or higher"
  else 
    if [ "$_D2K_ARCH" = "IRIX" ]; then
      export LIBARCH="irix62"
      echo "Using Irix 6.2 configuration"
    else
      exit;
    fi
  fi
fi

echo "cd to source"
cd $D2K_HOME/src
echo "configuring"
$D2K_HOME/config/configure -r
gmake install.incs.$LIBARCH
gmake install.libs.$LIBARCH
#echo "making symlinks"
#perl $D2K_HOME/scripts/makeSynLinks.pl FFW
gmake install.$LIBARCH

export LD_LIBRARY_PATH=$D2K_HOME/lib/$LIBARCH:$LD_LIBRARY_PATH
echo "set LD_LIBRARY_PATH to $LD_LIBRARY_PATH"

cd $D2K_HOME/src/d2k/test/demo
./walkerDemo

echo ""
echo "*************************************************************"
echo "***                         HEY!                          ***"
echo "*************************************************************"
echo "If you haven't done so already, you should add these lines to"
echo "your .cshrc, .tcshrc, or .bashrc as appropriate:"
echo ""
echo "csh/tcsh users:"
echo "  setenv D2K_HOME $D2K_HOME"
echo "  setenv LD_LIBRARY_PATH $D2K_HOME/lib/$LIBARCH"
echo ""
echo "bash users:"
echo "  export D2K_HOME=$D2K_HOME"
echo "  export LD_LIBRARY_PATH=$D2K_HOME/lib/$LIBARCH"
echo ""
echo "*************************************************************"
echo "*************************************************************"


