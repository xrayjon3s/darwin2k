#!/usr/bin/perl
# format of input file:
# list of whitespace-separated numbers w/ one line for each set; # denotes
# comment

if ($#ARGV == -1) {
  die "usage: $0 [<output-basename>] [-m] <data-file>\n";
}

$showMed = 0;
$baseName = "graph";

for $i (0..@ARGV-2) {
  my $arg = $ARGV[$i];
  if ($arg eq "-m") {
    $showMed = 1;
  } else {
    $baseName = $arg;
  }
}


# last arg is data file
$datafile = $ARGV[-1];

print "output basename: $baseName\n";
print "show median: $showMed\n";
print "data file: $datafile\n";

open(OUTFILE, ">$baseName") || die "can't open $baseName for output";
open(PFILE, ">$baseName.params") || 
    die "can't open $baseName.params for output";

open(FILE, $datafile) || die "can't open $datafile for input";

$i = -1;
$max = 0;
while (<FILE>) {
  chomp;
  s/#.*//g;
  next if (!$_);
  $i++;
  s/,\s+/ /g;
  s/\s+/ /g;
  s/^\s+//g;
  @_ = split(/ /);

  my ($avg, $std, $med) = computeStats(\@_);

  print "(@_) avg = $avg std = $std med = $med\n";
  if ($i == 0) {
    $max = $_[-1];
    $first = 1;
  } elsif ($_[-1] > $max) {
    $max = $_[-1];
  }
  if ($avg + $std > $max) {
    $max = $avg + $std;
  }

  print OUTFILE "&\n" if ($i > 0);
  foreach $val (@_) {
    print OUTFILE "$val $i\n";
  }
  $x0 = $avg - $std;
  $x1 = $avg + $std;
  $y0 = $i - 0.2; 
  $y1 = $i + 0.2; 
  $y2 = $i - 0.15; 
  $y3 = $i + 0.15; 
  print PFILE "with line\n";
  print PFILE "line on\n";
  print PFILE "line loctype world\n";
  print PFILE "line g0\n";
  print PFILE "line linestyle 1\n";
  print PFILE "line linewidth 1\n";
  print PFILE "line color 1\n";
  print PFILE "line $x0, $i, $x1, $i\n";
  print PFILE "line def\n";
  
  print PFILE "with line\n";
  print PFILE "line on\n";
  print PFILE "line loctype world\n";
  print PFILE "line g0\n";
  print PFILE "line linestyle 1\n";
  print PFILE "line linewidth 1\n";
  print PFILE "line color 1\n";
  print PFILE "line $avg, $y0, $avg, $y1\n";
  print PFILE "line def\n";
  if ($showMed) {
    print PFILE "with line\n";
    print PFILE "line on\n";
    print PFILE "line loctype world\n";
    print PFILE "line g0\n";
    print PFILE "line linestyle 1\n";
    print PFILE "line linewidth 2\n";
    print PFILE "line color 1\n";
    print PFILE "line $med, $y2, $med, $y3\n";
    print PFILE "line def\n";
  }

  print PFILE "s$i on\n";
  print PFILE "s$i type xy\n";
  print PFILE "s$i symbol 2\n";
  print PFILE "s$i symbol size 0.50000\n";
  print PFILE "s$i symbol fill 1\n";
  print PFILE "s$i symbol color 1\n";
  print PFILE "s$i symbol linestyle 1\n";
  print PFILE "s$i symbol center true\n";
  print PFILE "s$i symbol char 0\n";
  print PFILE "s$i skip 0\n";
  print PFILE "s$i linestyle 0\n";
  print PFILE "s$i fill 0\n";
  print PFILE "s$i fill with color\n";
  print PFILE "s$i fill color 1\n";
  print PFILE "s$i fill pattern 0\n";
}

$max = int($max/5+1)*5;

# print some parameter stuff
$ymax = $i+1;
print PFILE "with g0\n";
print PFILE "g0 on\n";
print PFILE "world 0, -1, $max, $ymax\n";
print PFILE "xaxis  tick on\n";
print PFILE "xaxis  ticklabel prec 0\n"; 
print PFILE "yaxis  tick on\n";
print PFILE "yaxis  tick major 1\n";
print PFILE "yaxis  tick minor 1\n";
print PFILE "yaxis  ticklabel off\n";


close(OUTFILE);
close(PFILE);

  
sub computeStats {
  my $avg = 0;
  my $std = 0;
  my $listRef = $_[0];
  my $median;

  @$listRef = sort { $a <=> $b } @{$listRef};

  if ($#$listRef % 2 == 1) {
    #even
    $median = ($$listRef[($#$listRef)/2] + $$listRef[1+($#$listRef)/2])/2;
  } else {
    #odd
    $median = $$listRef[($#$listRef)/2];
  }

  foreach $val (@$listRef) {
    $avg += $val;
  }
  $avg /= ($#$listRef+1);
  foreach $val (@$listRef) {
    $std += ($val-$avg)**2;
  }
  $std /= ($#$listRef+1);
  $std = sqrt($std);
  $std = int($std*100)/100;
  $avg = int($avg*100)/100;

  return ($avg, $std, $median);
}
