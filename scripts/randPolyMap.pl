#!/usr/bin/perl

die "usage: randPolyMap.pl <elevation-map> <obstacle file>" if (@ARGV != 2);

$elfilename = $ARGV[0];
$obsfilename = $ARGV[1];

open(elfile, "$elfilename") || die "can't open $elfilename";
open(obsfile, ">$obsfilename") || die "can't open $obsfilename";

chomp($_ = <elfile>);
($nx, $ny) = split(/\s+/);
chomp($_ = <elfile>);
($xs, $ys) = split(/\s+/);
chomp($_ = <elfile>);
($xo, $yo) = split(/\s+/);
chomp($ang = <elfile>);
chomp($_ = <elfile>);
($max, $nrand, $exponent) = split(/\s+/);
close(elfile);

print "# cells: $nx x $ny\n";
print "cell size: $xs x $ys\n";
print "origin: $xs x $ys\n";
print "angle: $ang\n";
print "max: $max nrand: $nrand exponent: $exponent\n";
$ang *= 3.141592653/180.0;


$i = 0;
$npts = $nx*$ny;

# print header
print obsfile "polyhedronObstacle 1\n";
print obsfile "$npts\n\n";

# print points
for $yi (0..$ny-1) {
  $ym = $ys*$yi;

  for $xi (0..$nx-1) {
    $xm = $xs*$xi;
    $z = randomEl();

    $x = $xo + cos($ang)*$xm - sin($ang)*$ym;
    $y = $yo + sin($ang)*$xm + cos($ang)*$ym;
    print obsfile "$x $y $z\n";
  }
  print obsfile "\n";
}

# print face info
$nfaces = ($nx-1)*($ny-1)*2;
print obsfile "$nfaces\n\n";

for $yi (0..$ny-2) {
  for $xi (0..$nx-2) {
    # write the first triangle for the cell
    print obsfile "3\n";
    $i1 = getIndex ($xi, $yi);
    $i2 = getIndex ($xi+1, $yi);
    $i3 = getIndex ($xi, $yi+1);
    print obsfile "$i1 $i2 $i3\n";

    # write the second triangle
    print obsfile "3\n";
    $i1 = getIndex ($xi+1, $yi);
    $i2 = getIndex ($xi+1, $yi+1);
    $i3 = getIndex ($xi, $yi+1);
    print obsfile "$i1 $i2 $i3\n";
  }
}

close(obsfile);

sub getIndex($x, $y) {
  my ($x, $y) = @_;
  return $y*$nx + $x;
}

sub randomEl {
  my $z = 0;
  for $i (0..$nrand-1) {
    $z += rand();
  }
  $z = $max*(($z/$nrand)**$exponent);
  return $z;
}
