#!/bin/sh
# Two optimizations with several threads and the same seed have to end with the
# same population.
# usage: threads.sh <directory of the programs>, in the run directory
for run in threads1 threads2; do
  rm -rf $run
  mkdir -p $run
  cp -r p $run/
  (cd $run && "$1/pmStandalone" -j 3 p/ssSimp/pm.hjson p/ssSimp/ssEval.hjson \
    > out 2>&1) || { tail -n 40 $run/out; exit 1; }
done
grep 'Generated .* configurations' threads1/out || exit 1
cmp threads1/final.cfg.hjson threads2/final.cfg.hjson &&
  cmp threads1/optimalStats threads2/optimalStats
