#!/usr/bin/perl

foreach $file (@ARGV) {
  ($quantFile = $file) =~ s/ppm$/quant.pmm/;
  system("ppmquant 256 $file > $quantFile");
  ($gifFile = $file) =~ s/ppm$/gif/;
  system("ppmtogif $quantFile > $gifFile");
  system("rm $quantFile");
}
