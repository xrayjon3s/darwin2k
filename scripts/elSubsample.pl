#!/usr/bin/perl

if (@ARGV < 3) {
  print "usage: elSubsample.pl <input-map> <output-map> <increment>\n";
  exit(-1);
}

$infile = $ARGV[0];
$outfile = $ARGV[1];
$inc = int($ARGV[2]);

if ($inc <= 0) {
  die "Bad increment: $ARGV[2] -> $inc";
}

open(INFILE, $infile) || die "can't open $infile for input";
open(OUTFILE, ">$outfile") || die "can't open $outfile for output";

chomp($nobs = <INFILE>);
print OUTFILE "$nobs\n";

for $i (0..$nobs-1) {
  $_ = <INFILE>;
  if (/elevationMap/) {
    resampleElevationMap();
  } else {
    print OUTFILE $_;
  }
}

sub resampleElevationMap {
  my $ptsWritten = 0;
  # read friction
  $friction = <INFILE>;

  # read number of cells
  $line = <INFILE>;
  chomp($line);
  ($nx, $ny) = split(/\s+/, $line, 2);
  
  # read cell size
  $line = <INFILE>;
  chomp($line);
  ($xs, $ys) = split(/\s+/, $line, 2);

  # read origin
  $origin = <INFILE>;

  my $nx1 = int($nx/$inc);
  my $ny1 = int($ny/$inc);

  my $xs1 = $xs*$inc;
  my $ys1 = $ys*$inc;

  
  print OUTFILE "elevationMap\n";
  print OUTFILE "$friction";
  print OUTFILE "$nx1 $ny1\n";
  print OUTFILE "$xs1 $ys1\n";
  print OUTFILE "$origin";

  my @pts;
  my @map;

  $ygood = 0;
  for $y (0..$ny-1) {
    if ((int($y/$inc)*$inc) == $y) {
      $ygood = 1;
    } else {
      $ygood = 0;
    }

    for $x (0..$nx-1) {
      my $timeout = 0;
      while (@pts == 0 && ($timeout++ < 5)) {
	# read more points
	chomp($line = <INFILE>);
	$line =~ s/^\s+//;
	@pts = split(/\s+/, $line);
      }
      die "timeout: $x $y" if ($timeout >= 5);
      $pt = shift @pts;
      if ($ygood && (int($x/$inc)*$inc == $x)) {
	print OUTFILE "$pt ";
	$ptsWritten++;
      }
    }
    print "$y ";
    if ($ygood) {
      print OUTFILE "\n";
    }
  }

  print "$ptsWritten vs $nx1 $ny1\n";
}

