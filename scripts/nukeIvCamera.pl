#!/usr/bin/perl

while (<>) {
  $nuking = 1 if (/Camera\s*\{/);
  if ($nuking) {
    $nuking = 0 if (/\}/);
  } else {
    print;
  }
}
