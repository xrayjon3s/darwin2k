#!/usr/bin/perl

$d2khome = $ENV{D2K_HOME};
$bindir = "$d2khome/bin";
$uname = `uname`;
$release = `uname -r`;

$rtchost = $ARGV[0];
$display = $ARGV[1];
$arch = `perl $d2khome/scripts/whichArch.pl`;
chomp($arch);

if ($arch eq unknown) {
  print "Unknown architecture $uname.\n";
  print "Run the command:\n";
  print "$bindir/<arch>/evaluator @ARGV\n";
  exit(-1);
}

$font = '-*-fixed-*-*-*-*-*-90-*-*-*-*-*-*';
$hostname = `hostname`;
$hostname =~ s/\n//;

$title = "evaluator\@$hostname";

$ENV{RTCHOST} = $rtchost;
$ENV{DISPLAY} = $display;
#$ENV{LD_LIBRARY_PATH} = "/home/cleger/darwin2k/lib/lin";
$evalName = "$d2khome/bin/$arch/evtemp";

#$iconic = "-iconic";

$xtermCmd = "xterm $iconic -title $title -geom 80x80 -font $font -e \'$evalName\'";
print "$xtermCmd";
system("($xtermCmd) &");





