#!/usr/bin/perl

foreach $file (@ARGV) {
  ($jpegFile = $file) =~ s/ppm$/jpg/;
  system("ppmtojpeg $file > $jpegFile");
}
