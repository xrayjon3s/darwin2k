#!/usr/bin/perl

my @stats; # foreach dir, foreach metric, foreach experiment
my $datadir;
my @dirs;
my @exps;
my $whichMetrics;
my $numMetrics;
my @metricNames;
my $showMed = 0;

#$case = "manip4";
#$case = "ssSimp";
$case = "ssSimp";

if ($case eq "manip4") {
  $datadir = "/user/blah/software/data/manip4";
  @dirs = qw(baseline prismatic scara hl const);
  @exps = 1..5;
  $whichMetrics = '[56]';
  $numMetrics = 2;
  @metricNames = qw(mass time);
} elsif ($case eq "ssSimp") {
  $datadir = "/user/blah/software/data/ssSimp/ops";
  @dirs = qw(baseline cpco subp subp2);
  @exps = 20..28;
  $whichMetrics = '[56]';
  $numMetrics = 2;
  @metricNames = qw(mass time);
  $showMed = 0;
} elsif ($case eq "sel") {
  $datadir = "/user/blah/software/data/ssSimp/selection";
  @dirs = qw(sum cdf rp);
  @exps = 1..7;
  $whichMetrics = '[56]';
  $numMetrics = 2;
  @metricNames = qw(mass time);
}

$num = $numMetrics*2;

foreach $dir (@dirs) {
  my @expList;
  print "$datadir/$dir/\n";
  push(@stats, \@expList);  #push on a list for this directory

  foreach $i (0, $#exps) {
    my @metricList;
    push @expList, \@metricList; #push on a list for each metric
  }
  foreach $i (0..$#exps) {
    $file = "$datadir/$dir/$exps[$i]/optimalStats";
    if (-f $file || -f "$file.Z") {
      if (-f $file) {
	print "$exps[$i]   :   ";
	@_ = grep(/best$whichMetrics/g, `tail -$num $file`);
      } else {
	print "$exps[$i](.Z): ";
	@_ = grep(/best$whichMetrics/g, `zcat $file.Z | tail -$num`);
      }
      if ($#_ == $numMetrics-1) {
	map {s/^best\d\s+\d+\s+//; chomp} @_;
	print "@_\n";
	for $j (0..$numMetrics-1) {
	  push(@{$expList[$j]}, int($_[$j]*100)/100);
	}
      } else {
	print "--didn't reach final metric group--\n";
      }
    } else {
      print "Warning: unable to open $file.\n";
    }
  }
}


foreach $j (0..$numMetrics-1) {
  print "metric $j:\n";
  $fname = "$case-$metricNames[$j]";
  open(OUTFILE, ">$fname") || die "can't open $fname for output";
  open(PFILE, ">$fname.params") || die "can't open $fname.params for output";
  my $max;
  # more global stuff
  
  # compute stats & print individual set stuff

  foreach $i (0..$#dirs) {
    my $dirListRef = $stats[$i];
    my $metricListRef = $$dirListRef[$j];
    my $dir = $dirs[$i];
    my ($avg, $std, $med) = computeStats($metricListRef);
    print "$dir: \(@{$metricListRef}\) avg = $avg std = $std med = $med\n";
    if ($i == 0 && $j == 0) {
      $max = $$metricListRef[$0];
    }
    if ($$metricListRef[-1] > $max) {
      $max = $$metricListRef[-1];
    }
    if ($avg + $std > $max) {
      $max = $avg + $std;
    }

    print OUTFILE "&\n" if ($i > 0);
    foreach $val (@$metricListRef) {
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
#    print PFILE "s$i symbol linewidth 1\n";
    print PFILE "s$i symbol linestyle 1\n";
    print PFILE "s$i symbol center true\n";
    print PFILE "s$i symbol char 0\n";
    print PFILE "s$i skip 0\n";
    print PFILE "s$i linestyle 0\n";
#  print PFILE "s$i linewidth 4\n";
#  print PFILE "s$i color 7\n";
    print PFILE "s$i fill 0\n";
    print PFILE "s$i fill with color\n";
    print PFILE "s$i fill color 1\n";
    print PFILE "s$i fill pattern 0\n";
  }

  $max = int($max/5+1)*5;

  # print some parameter stuff
  $ymax = $#dirs+1;
  print PFILE "with g0\n";
  print PFILE "g0 on\n";
  print PFILE "world 0, -1, $max, $ymax\n";
  print PFILE "xaxis  tick on\n";
  print PFILE "xaxis  tick major 10\n";
  print PFILE "xaxis  tick minor 5\n";
  print PFILE "xaxis  ticklabel prec 0\n";
  print PFILE "yaxis  tick on\n";
  print PFILE "yaxis  tick major 1\n";
  print PFILE "yaxis  tick minor 1\n";
  print PFILE "yaxis  ticklabel off\n";

  close(OUTFILE);
  close(PFILE);
}

  
#print "Time:\n";
#foreach $i (0..$#dirs) {
#  my $dir = $dirs[$i];
#  my ($avg, $std, $med) = computeStats($allTime[$i]);
#  print "$dir: \(@{$allTime[$i]}\) avg = $avg std = $std med = $med\n";
#}
  

sub computeStats {
  my $avg = 0;
  my $std = 0;
  my $listRef = $_[0];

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





