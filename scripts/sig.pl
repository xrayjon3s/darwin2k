#!/usr/bin/perl

$sum = 1;
for $i (1..16) {
  $sum += (2**($i-1))/(2**$i-1);
  print "$i $sum\n";
}
