#!/usr/bin/perl

$d2khome = $ENV{D2K_HOME};
if (!$d2khome) {
  die "D2K_HOME environment variable is not set.";
}

$bindir = "$d2khome/bin";

$exe = shift(@ARGV);
$uname = `uname`;
$release = `uname -r`;

if ($uname =~ /linux/i) {
  $arch = "lin";   
} elsif ($uname =~ /irix/i) {
  $arch = "irix62";
  if ($release > 6.39) {
    if (-d "$bindir/irix64") {
      $arch = "irix64";
    }    
  }
} else {
  print "Unknown architecture $uname.\n";
  print "Run the command:\n";
  print "$bindir/<arch>/$exe @ARGV\n";
}

print "Running command: $bindir/$arch/$exe @ARGV\n";
if (!-x "$bindir/$arch/$exe") {
  print "couldn't execute $bindir/$arch/$exe.\n";
}
system("$bindir/$arch/$exe @ARGV");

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




