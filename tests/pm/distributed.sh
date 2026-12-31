#!/bin/sh
# Runs an optimization with several evaluators, one of which gets killed.
# usage: distributed.sh <directory of the programs>, in the run directory
bin=$1
out=distributed
D2K_PM_PORT=$((20000 + $$ % 20000))
export D2K_PM_PORT
rm -rf $out
mkdir $out

# The run only ends when the script says so.
sed -E 's/^( *(maxIndividuals|stageLimit|debugLimit):).*/\1 1000000/' \
  p/ssSimp/pm.hjson > p/ssSimp/pm-long.hjson

# If something goes wrong, pm waits for more evaluators.
timeout 100 "$bin/pm" p/ssSimp/pm-long.hjson $out > $out/pm.out 2>&1 &
pm=$!
"$bin/evaluator" > $out/eval1 2>&1 &
eval1=$!
"$bin/evaluator" > $out/eval2 2>&1 &
eval2=$!
trap 'kill $pm $eval1 $eval2 2> /dev/null' EXIT

fail() {
  echo "FAILED: $1"
  tail -n 30 $out/pm.out $out/eval1 $out/eval2
  exit 1
}

"$bin/pmCmd" set minLimit 501 || fail "pmCmd"
"$bin/handOfGod" p/ssSimp/pm.hjson p/ssSimp/embryos.cfg.hjson > $out/god ||
  fail "handOfGod"

i=0
until grep -q 'configuration' $out/eval1; do
  i=$((i + 1))
  [ $i -lt 300 ] && kill -0 $eval1 || fail "the first evaluator got nothing"
  sleep 0.1
done
kill -9 $eval1
i=0
until grep -q 'Connection died' $out/pm.log; do
  i=$((i + 1))
  [ $i -lt 300 ] || fail "no lost connection"
  sleep 0.1
done
"$bin/pmCmd" exit || fail "pmCmd exit"

wait $pm || fail "pm returned an error"
wait $eval2 || fail "the second evaluator returned an error"
trap - EXIT

grep -q 'set minLimit to 501' $out/pm.out $out/pm.log || fail "no command"
grep -q 'from the hand of god' $out/pm.out $out/pm.log || fail "no cfg"
[ -s $out/final.cfg.hjson ] || fail "no final population"
grep -h 'Generated .* configurations' $out/pm.out $out/pm.log
