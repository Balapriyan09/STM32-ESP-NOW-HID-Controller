#!/usr/bin/env bash
# Host verification (no ESP32 / hardware needed). Every step must PASS; a build failure or an empty trace fails hard.
#   ORIG_DIR=/path/to/original/ESP32_RC_Coprocessor bash test/run_host_tests.sh    (adds the old-vs-new BLE/ESP-NOW trace comparison)
set -euo pipefail
cd "$(dirname "$0")"; T=$PWD; P=$(cd .. && pwd); OUT=$(mktemp -d)
MGR="$P/connection_manager.cpp $P/joystick_mapper.cpp $P/protocol_parser.cpp $P/rc_mapper.cpp"
build() { local o=$1; shift; g++ -std=c++14 -Wall -Wextra "$@" -o "$OUT/$o" || { echo "BUILD FAILED: $o"; exit 1; }; }
echo "##### 1. manager tests (BLE + ESP-NOW + failsafe), four configurations"
for D in "" "-DESPNOW_STICK_LAYOUT=0" "-DESPNOW_HYBRID_THROTTLE=0" "-DESPNOW_FAILSAFE_POLICY=0" "-DESPNOW_FAILSAFE_POLICY=1" "-DESPNOW_INVERT_MASK=0xFu"; do
  build tm $D -I"$P" test_manager.cpp $MGR; echo "  [${D:-default}] $("$OUT/tm" | tail -1)"; "$OUT/tm" | grep -q " 0 failures" || { echo "FAILED"; exit 1; }
done
echo "##### 2. air frames vs tx.cpp (real Transmitter, independent decoder, pairing flow) - three radio paths"
for V in "-DESPNOW_USE_NATIVE=1|native esp_now, Arduino core 2.x callback" "-DESPNOW_USE_NATIVE=1 -DESP_ARDUINO_VERSION_MAJOR=3|native esp_now, Arduino core 3.x callback" "-DESPNOW_USE_NATIVE=0|WifiEspNow library path"; do
  F=${V%%|*}; N=${V##*|}
  build vt -Ihost_stubs -I"$P" -DARDUINO_ARCH_ESP32 -DESPNOW_STICK_LAYOUT=0 $F verify_vs_txcpp.cpp "$P/Transmitter.cpp" "$P/rc_mapper.cpp" "$P/protocol_parser.cpp"
  "$OUT/vt" > "$OUT/vt.txt" || true; echo "  [$N] $(tail -1 "$OUT/vt.txt")"; grep -q " 0 failures" "$OUT/vt.txt" || { cat "$OUT/vt.txt"; echo "FAILED"; exit 1; }
done
grep "sweep\|EMA" "$OUT/vt.txt"
echo "##### 3. mutation check: a reversed pitch (ESPNOW_INVERT_MASK=1) MUST be caught"
build vm -Ihost_stubs -I"$P" -DARDUINO_ARCH_ESP32 -DESPNOW_STICK_LAYOUT=0 -DESPNOW_INVERT_MASK=1u verify_vs_txcpp.cpp "$P/Transmitter.cpp" "$P/rc_mapper.cpp" "$P/protocol_parser.cpp"
if "$OUT/vm" > "$OUT/vm.txt"; then echo "NOT CAUGHT"; exit 1; else echo "  caught ($(grep -c FAIL "$OUT/vm.txt") failures reported, as intended)"; fi
echo "##### 4. firmware-logic latency (UART frame parsed -> packet handed to the radio)"
build ll -O1 -I"$P" logic_latency_final.cpp $MGR; "$OUT/ll"
if [ -n "${ORIG_DIR:-}" ]; then
  echo "##### 5. original vs modified: identical behaviour (BLE reports, ESP-NOW frames, link frames, state)"
  OB=""; for f in connection_manager.cpp joystick_mapper.cpp protocol_parser.cpp rc_mapper.cpp; do OB="$OB $ORIG_DIR/$f"; done
  build to -O1 -I"$ORIG_DIR" trace_regression.cpp $OB; build tn -O1 -I"$P" trace_regression.cpp $MGR
  for s in 1 2 3 4 5; do "$OUT/to" $s 40000 > "$OUT/o.txt"; "$OUT/tn" $s 40000 > "$OUT/n.txt"
    L=$(wc -l < "$OUT/o.txt"); [ "$L" -gt 1000 ] || { echo "EMPTY TRACE"; exit 1; }
    cmp -s "$OUT/o.txt" "$OUT/n.txt" || { echo "seed $s: DIFFERENT"; exit 1; }
    echo "  seed $s: $L lines identical ($(grep -c '^BLE report' "$OUT/o.txt") BLE reports, $(grep -c '^ESP send ' "$OUT/o.txt") ESP-NOW sends)"; done
fi
echo "##### ALL HOST CHECKS PASSED"
