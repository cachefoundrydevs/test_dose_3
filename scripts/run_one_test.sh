#!/usr/bin/env bash
# run_one_test.sh "<line of tests.txt>" - compile and run ONE test, write logs/<name>.result
# (PASS / FAIL / TIMEOUT / COMPILE-FAIL / SKIP). Safe to run several at once (xargs -P).
# TEST_TIMEOUT (seconds, default 1200) stops a test that runs too long, so one slow test
# cannot use up the whole job.
set -u
line="$1"
RTL=$(grep -v '^[-#]' filelists/rtl.f | sed '/^\s*$/d')
DL2=$(grep -v '^[-#]' filelists/dummy_l2.f | sed '/^\s*$/d')
SPW=$(grep -v '^[-#]' filelists/single_port.f | sed '/^\s*$/d')
INC="-Irtl/include -Irtl/prefetch/stride"
TBC="tb/common/axi_mem_model.v tb/common/snoop_gen.v"
set -- $(echo "$line" | tr -d '"')
t=$1; shift; defs=""; name=$t
while [ $# -gt 0 ]; do
  if [ "$1" = "-d" ]; then defs="$defs -D$2"; name="${name}_$(echo "$2" | tr '=' '_')"; shift 2; else shift; fi
done
case "$line" in *L1D_V14_COMPAT_TOP*) echo "SKIP $name" > logs/$name.result; exit 0;; esac
src=tb/tests/$t.v; [ -f "$src" ] || src=tb/tests/$t.sv
start=$(date +%s)
if ! iverilog -g2012 $INC -Itb/common $defs -s $t -o build/$name.vvp $RTL $DL2 $SPW $TBC $src > logs/${name}_compile.log 2>&1; then
  echo "COMPILE-FAIL $name" > logs/$name.result; exit 0
fi
timeout "${TEST_TIMEOUT:-1200}" vvp -n build/$name.vvp > logs/$name.log 2>&1
rc=$?
secs=$(( $(date +%s) - start ))
if [ $rc -eq 124 ]; then echo "TIMEOUT $name (${secs}s)" > logs/$name.result
elif grep -q "TEST PASSED" logs/$name.log && ! grep -q "L1D.*ERROR" logs/$name.log; then echo "PASS $name (${secs}s)" > logs/$name.result
else echo "FAIL $name (${secs}s)" > logs/$name.result; fi
