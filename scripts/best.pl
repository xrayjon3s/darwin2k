#!/usr/bin/perl

if (@ARGV != 1 && @ARGV != 2) {
  die "usage: best.pl <metric-index> [<pm.log>]";
}

$logfile = "pm.log";
$whichMetric = $ARGV[0];
if (@ARGV == 2) {
  $logfile = $ARGV[1];
}

@temp = `grep outputDir $logfile`;
($outputDir = $temp[0]) =~ s/^.*\=\s+//g;
chomp($outputDir);
print "output dir: $outputDir\n";

system("grep best$whichMetric $outputDir/optimalStats | sed -e 's/best$whichMetric//g' > best$whichMetric.dat");
system("xmgr best$whichMetric.dat");

