#!/usr/bin/env bash
# Headless demo of libmix4sam: C++ example, Python example, Monte Carlo PSR.
set -u
SRC=/opt/libmix4sam-src
BUILD=/opt/libmix4sam-build
OUT="${DEMO_OUTPUT_DIR:-$(mktemp -d)}"
export DEMO_OUTPUT_DIR="$OUT"
status=0

# Ground truth of the bundled example: Pose2(0.25, -0.25, 0.18)
check_pose() {  # $1 = log file
    python3 -I - "$1" <<'PY'
import re
import sys
text = open(sys.argv[1], encoding="utf-8").read().split("RESULT", 1)[-1]
m = re.search(r"\(([-\d.e]+),\s*([-\d.e]+),\s*([-\d.e]+)\)", text)
if not m:
    print("[demo]   no pose found in output")
    sys.exit(1)
x, y, th = map(float, m.groups())
err = max(abs(x - 0.25), abs(y + 0.25), abs(th - 0.18))
print(f"[demo]   estimate ({x:.4f}, {y:.4f}, {th:.4f}) vs ground truth (0.25, -0.25, 0.18): max abs error {err:.2e}")
sys.exit(0 if err < 1e-3 else 1)
PY
}

echo "[demo] 1/3 C++ example examples/testPsr2DFactor.cpp"
"$BUILD/examples/testPsr2DFactor" > "$OUT/cpp.log" 2>&1 || status=1
sed -n '/OPTIMIZATION/,$p' "$OUT/cpp.log"
check_pose "$OUT/cpp.log" || status=1

echo "[demo] 2/3 Python example python/examples/testPsr2DFactor.py"
python3 "$SRC/python/examples/testPsr2DFactor.py" > "$OUT/py.log" 2>&1 || status=1
sed -n '/RESULT/,$p' "$OUT/py.log"
check_pose "$OUT/py.log" || status=1

echo "[demo] 3/3 Monte Carlo 2D point-set registration (MaxMix / SumMix / MaxSumMix)"
python3 "$SRC/docker/psr2d_montecarlo.py" || status=1

echo "[demo] outputs in $OUT"
if [ "$status" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$status"
