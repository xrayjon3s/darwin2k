#!/usr/local/bin/perl 

$os = `/bin/uname`;
$version = `/bin/uname -r`;
$cpu = `hinv -t cpu`;

$rtchost = $ARGV[0];
$display = $ARGV[1];

if (grep(/IRIX/, $os)) {
  if ($version == "5.3" || grep(/R4000|R4400/, $cpu)) {
    $evalName = "evaluator.irix53";
  } elsif ($version >= 6) {
    $evalName = "evaluator.irix62";
  }
} else {
  print "unknown OS: '$os'\n";
  exit(0);
}

$font = '-*-fixed-*-*-*-*-*-90-*-*-*-*-*-*';
$hostname = `hostname`;
$hostname =~ s/\n//;

$title = "evaluator\@$hostname";

$ENV{RTCHOST} = $rtchost;
$ENV{DISPLAY} = $display;

$xtermCmd = "xterm -iconic -title $title -geom 60x10 " .
    "-font $font -e \'$evalName\'";
system("($xtermCmd) &");




