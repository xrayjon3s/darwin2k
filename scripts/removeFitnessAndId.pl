#!/usr/bin/perl

while (<>) {
  print unless (/^[\d.e+-]+/);
}
