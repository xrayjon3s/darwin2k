#!/usr/bin/perl

$d2khome = $ENV{D2K_HOME};

$rtchost = $ARGV[0];
$display = $ARGV[1];

$evalName = "perl $d2khome/scripts/runBinary.pl evaluator";

$font = '-*-fixed-*-*-*-*-*-90-*-*-*-*-*-*';
$hostname = `hostname`;
$hostname =~ s/\n//;

$title = "evaluator\@$hostname";

$ENV{RTCHOST} = $rtchost;
$ENV{DISPLAY} = $display;

$xtermCmd = "xterm -iconic -title $title -geom 60x10 " .
    "-font $font -e \'$evalName\'";
system("($xtermCmd) &");





