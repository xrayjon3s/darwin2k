#!/usr/bin/perl

my ($x, $y, $z, $xo, $yo, $zo) = @ARGV;

$x0 = -$x/2 + $xo;
$x1 = $x/2 + $xo;

$y0 = -$y/2 + $yo;
$y1 = $y/2 + $yo;

$z0 = -$z/2 + $zo;
$z1 = $z/2 + $zo;

print "8\n";
print "$x0 $y0 $z0\n";
print "$x1 $y0 $z0\n";
print "$x1 $y1 $z0 \n";
print "$x0 $y1 $z0\n";
print "$x0 $y0 $z1\n";
print "$x1 $y0 $z1\n";
print "$x1 $y1 $z1 \n";
print "$x0 $y1 $z1\n";

print "\n6\n";
print "4\n";
print "3 2 1 0\n";
print "\n";
print "4\n";
print "4 5 6 7\n";
print "\n";
print "4\n";
print "0 1 5 4\n";
print "\n";
print "4\n";
print "2 3 7 6\n";
print "\n";
print "4\n";
print "1 2 6 5 \n";
print "\n";
print "4\n";
print "0 4 7 3\n";
