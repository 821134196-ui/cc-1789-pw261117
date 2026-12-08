#!/usr/bin/env bash
# =============================================================================
# run.sh - build and verify key_input_4ch
#
#   1. Compile the RTL alone (warning check).
#   2. Build the self-checking testbench for N = 1, 2, 3 and run each suite
#      (directed scenarios + cycle-accurate reference comparison + random
#      stress). Each run writes a VCD wave under sim/build.
#   3. Yosys synthesis: check for inferred latches and print cell/FF stats.
#   4. If Yosys simcells.v is available, synthesize a gate netlist and run
#      the same N=3 testbench against it (gate-level simulation).
#
# Logs: sim/logs/*.log ; artifacts: sim/build/
# Exit code 0 only when every check passes.
# =============================================================================
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
ROOT="$(pwd)"

IVERILOG="${IVERILOG:-iverilog}"
VVP="${VVP:-vvp}"
YOSYS="${YOSYS:-yosys}"

mkdir -p sim/build sim/logs
STATUS=0
note() { echo "[run.sh] $*"; }
fail() { echo "[run.sh] FAIL: $*" >&2; STATUS=1; }

# ---------------------------------------------------------------------------
# 1. RTL-only compile
# ---------------------------------------------------------------------------
echo "=========================================================="
echo " 1/4 RTL compile check"
echo "=========================================================="
if "$IVERILOG" -g2012 -Wall -o sim/build/rtl_only.vvp rtl/key_input_4ch.v \
      2> sim/logs/rtl_compile.log; then
  if grep -iE 'error' sim/logs/rtl_compile.log; then
    fail "RTL compile reported errors"
  else
    note "RTL compiles cleanly (warnings, if any, in sim/logs/rtl_compile.log)"
    grep -iE 'warning' sim/logs/rtl_compile.log | head -10 || true
  fi
else
  cat sim/logs/rtl_compile.log
  fail "RTL compile failed"
fi

# ---------------------------------------------------------------------------
# 2. Behavioral self-checking suites for N=1,2,3
# ---------------------------------------------------------------------------
echo "=========================================================="
echo " 2/4 Behavioral self-checking suites (N=1,2,3)"
echo "=========================================================="
for N in 1 2 3; do
  BUILD_LOG="sim/logs/build_n${N}.log"
  SIM_LOG="sim/logs/sim_n${N}.log"
  WAVE="${ROOT}/sim/build/wave_n${N}.vcd"
  VVP_BIN="sim/build/tb_n${N}.vvp"

  note "compiling N=$N"
  if ! "$IVERILOG" -g2012 -Wall -o "$VVP_BIN" \
        rtl/key_input_4ch.v tb/ref_key_model.v tb/tb_key_input.v \
        -s tb_key_input -P "tb_key_input.N=${N}" \
        > "$BUILD_LOG" 2>&1; then
    cat "$BUILD_LOG"; fail "compile N=$N"
    continue
  fi
  if grep -iE 'error' "$BUILD_LOG"; then
    grep -iE 'error' "$BUILD_LOG" | head; fail "compile N=$N has errors"
    continue
  fi

  note "running N=$N"
  set +e
  "$VVP" "$VVP_BIN" \
      "+vcd=${WAVE}" "+seed=$((20260101 + N))" "+randcycles=2500" \
      > "$SIM_LOG" 2>&1
  RC=$?
  set -e

  tail -n 3 "$SIM_LOG" | sed 's/^/    /'
  [ "$RC" -eq 0 ] || fail "vvp N=$N exited $RC"
  if grep -q "RESULT N=${N}: PASSED" "$SIM_LOG"; then
    note "N=$N PASSED"
  else
    fail "N=$N simulation did not pass"
    grep -E '\[FAIL\]|\[CMP-FAIL\]|\[STALL-FAIL\]|RESULT' "$SIM_LOG" | head -40 || true
  fi
done

# ---------------------------------------------------------------------------
# 3. Yosys synthesis + latch check
# ---------------------------------------------------------------------------
echo "=========================================================="
echo " 3/4 Yosys synthesis and latch check"
echo "=========================================================="
SYN_LOG="sim/logs/synth.log"
if "$YOSYS" -p "read_verilog rtl/key_input_4ch.v; synth -top key_input_4ch; check; stat" \
      > "$SYN_LOG" 2>&1; then
  note "synthesis completed (log: $SYN_LOG)"
else
  tail -40 "$SYN_LOG"; fail "yosys synthesis failed"
fi

if grep -qE '\$_DLATCH' "$SYN_LOG"; then
  grep -E '\$_DLATCH' "$SYN_LOG" | head; fail "latch cell inferred"
else
  note "no \$_DLATCH_* cells in synthesized netlist"
fi
if grep -qE '^Latch inferred' "$SYN_LOG"; then
  grep -E '^Latch inferred' "$SYN_LOG" | head; fail "Yosys reported an inferred latch"
else
  note "Yosys PROC_DLATCH: no latch inferred for any signal"
fi
grep -E 'Number of cells|Number of \$_DFF|_\$_DFF' "$SYN_LOG" | head -20 || true
grep -E '^\s+\$_DFF' "$SYN_LOG" || true

# ---------------------------------------------------------------------------
# 4. Gate-level simulation of the synthesized netlist (optional but strong)
# ---------------------------------------------------------------------------
echo "=========================================================="
echo " 4/4 Gate-level simulation of synthesized netlist"
echo "=========================================================="
SIMCELLS=""
for p in /usr/share/yosys/simcells.v /usr/local/share/yosys/simcells.v \
         "$(dirname "$(command -v yosys)")/../share/yosys/simcells.v"; do
  if [ -f "$p" ]; then SIMCELLS="$p"; break; fi
done

if [ -z "$SIMCELLS" ]; then
  note "yosys simcells.v not found; skipping gate-level simulation"
else
  GATE_NET="sim/build/key_input_synth.v"
  GATE_BUILD="sim/logs/build_gate.log"
  GATE_SIM="sim/logs/sim_gate_n3.log"
  if "$YOSYS" -q \
        -p "read_verilog rtl/key_input_4ch.v; synth -top key_input_4ch; write_verilog -noattr ${GATE_NET}" \
        > sim/logs/synth_write.log 2>&1; then
    note "gate netlist written: $GATE_NET"
  else
    tail -30 sim/logs/synth_write.log; fail "gate netlist generation failed"
  fi

  if "$IVERILOG" -g2012 -Wall -DGATE_SIM -o sim/build/tb_gate_n3.vvp \
        "$SIMCELLS" "$GATE_NET" tb/ref_key_model.v tb/tb_key_input.v \
        -s tb_key_input -P tb_key_input.N=3 \
        > "$GATE_BUILD" 2>&1; then
    note "gate-level TB compiled"
  else
    grep -iE 'error' "$GATE_BUILD" | head; fail "gate-level TB compile failed"
  fi

  set +e
  "$VVP" sim/build/tb_gate_n3.vvp "+seed=4242" "+randcycles=4000" \
      > "$GATE_SIM" 2>&1
  RC=$?
  set -e
  tail -n 3 "$GATE_SIM" | sed 's/^/    /'
  [ "$RC" -eq 0 ] || fail "gate-level vvp exited $RC"
  if grep -q "RESULT N=3: PASSED" "$GATE_SIM"; then
    note "gate-level N=3 PASSED"
  else
    fail "gate-level simulation did not pass"
    grep -E '\[FAIL\]|\[CMP-FAIL\]|\[STALL-FAIL\]|RESULT' "$GATE_SIM" | head -40 || true
  fi
fi

# ---------------------------------------------------------------------------
echo "=========================================================="
if [ "$STATUS" -eq 0 ]; then
  echo " ALL CHECKS PASSED"
else
  echo " SOME CHECKS FAILED (see sim/logs/)"
fi
echo "=========================================================="
exit "$STATUS"
