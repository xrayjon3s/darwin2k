#!/usr/bin/perl

if (@ARGV < 1 || @ARGV > 3) {
  die "usage: best.pl <metric-index> [<pm.log file>] [-<minCfg>] [-cwd]";
}

$useCWD = 0;
$minCfg = 0;
$logfile = "pm.log";
$whichMetric = $ARGV[0];

if (@ARGV > 1) {
  for $i (1..$#ARGV) {
    $_ = $ARGV[$i];
    print "[$i] $_\n";
    if (/^\-\d+$/) {
      ($minCfg = $_) =~ s/\D//g;
    } elsif (/^\-cwd/) {
      $useCWD = 1;
    } else {
      $logfile = $ARGV[$i];
    }
  }
}

print "log file: $logfile\n";

if (-f $logfile) {
  @temp = `grep outputDir $logfile`;
  ($outputDir = $temp[0]) =~ s/^.*\=\s+//g;
  chomp($outputDir);
  @temp = `grep '^read.*cfgs from file' $logfile`;
  if (@temp) {
    ($tempCfgs = $temp[0]) =~ s/^\D+\s+//g;
    print "[$tempCfgs]\n";
    @temp = split(/\s+/, $tempCfgs, 2);
    if ($temp[0]) {
      $minCfg = $temp[0];
    }
  }
} else {
  $outputDir = ".";
}

if ($useCWD) {
  $outputDir = ".";
}

print "min cfg: $minCfg\n";
print "output dir: $outputDir\n";

@lines = `grep best$whichMetric $outputDir/optimalStats`;

for (@lines) {
  s/^\s*best\d+\s+//g;
  chomp;
  ($cfg, $val) = split(/\s/);
  next if ($cfg < $minCfg);
  push (@filtLines, "$_\n");
}

$outfile = "best$whichMetric.dat";
open(OUTFILE, ">$outfile") || die "can't open $outfile";
print OUTFILE @filtLines;
close(OUTFILE);
