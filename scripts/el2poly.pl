#!/usr/bin/perl

die "usage: el2poly.pl <elevation map> <terrain file>" if (@ARGV != 2);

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
($muS, $muD) = split(/\s+/);
chomp($_ = <elfile>);
($red, $green, $blue) = split(/\s+/);

print "# cells: $nx x $ny\n";
print "cell size: $xs x $ys\n";
print "origin: $xs x $ys\n";
print "angle: $ang\n";
$ang *= 3.141592653/180.0;

@pts;
while (<elfile>) {
  chomp;
  s/#.*//;
  next if (/^\s*$/);
  @temppts = split(/\s+/);
  next if !@temppts;
  print "points: @temppts\n";
  push(@pts, @temppts);
}

print "pts: @pts\n";

close(elfile);

$i = 0;
$npts = $nx*$ny;

if ($npts != @pts) {
  $actual = scalar(@pts);
  die "wrong # points: $pts expected, but read $actual\n";
}

# print header
print obsfile "1\n";
print obsfile "$muS $muD\n";
print obsfile "1\n";
print obsfile "$red $green $blue\n";
print obsfile "$npts\n\n";

# print points
for $yi (0..$ny-1) {
  $ym = $ys*$yi;

  for $xi (0..$nx-1) {
    $xm = $xs*$xi;
    $z = $pts[$i++];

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
