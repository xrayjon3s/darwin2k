#!/usr/bin/perl

while (<>) {
  if (m|^//|) {
    print;
    next;
  }
  chomp();
  
  if (!$_) {
    print "\n";
    next;
  }
  @_ = split(/[,\s]/);
  $avg = 0;
  map { $avg += $_ } @_;
  $avg /= ($#_+1);
  $avg = int($avg*10)/10;
  print "$avg ";
}
