set -euo pipefail

# Works whether you run from project root or inside scripts/
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BIN="$ROOT_DIR/traffic_sim"
OUT_DIR="$ROOT_DIR/results"
TXT_OUT="$OUT_DIR/results.txt"
CSV_OUT="$OUT_DIR/bench.csv"

mkdir -p "$OUT_DIR"

if [ ! -x "$BIN" ]; then
    echo "Error: $BIN not found or not executable. Compile it first."
    exit 1
fi

echo "=== Comprehensive Parallel Traffic Benchmark ===" | tee "$TXT_OUT"
echo "Date: $(date)" | tee -a "$TXT_OUT"
echo "" | tee -a "$TXT_OUT"

echo "experiment,scenario,grid_n,vehicles,steps,threads,seq_ms,par_ms,barrier_ms,speedup,efficiency,avg_queue,determinism" > "$CSV_OUT"

run_case() {
    local exp="$1"
    local scen="$2"
    local grid="$3"
    local veh="$4"
    local steps="$5"
    local t="$6"
    local flag=""
    [ "$scen" = "hotspot" ] && flag="--hotspot"

    echo ">>> [$exp] $scen | ${grid}x${grid} | V=$veh | S=$steps | T=$t"
    local out
    out="$("$BIN" -n "$grid" -v "$veh" -s "$steps" -t "$t" $flag --verify)"
    echo "$out" >> "$TXT_OUT"
    echo "" >> "$TXT_OUT"

    local seq_ms par_ms bar_ms speedup avg_q det eff
    seq_ms="$(echo "$out" | awk '/^\[SEQ\]/{for(i=1;i<=NF;i++) if($i=="Time:") print $(i+1)}')"
    avg_q="$(echo "$out"  | awk '/^\[SEQ\]/{for(i=1;i<=NF;i++) if($i=="AvgQueue:") print $(i+1)}')"

    if [ "$t" -eq 1 ]; then
        par_ms="$seq_ms"
        bar_ms="0.00"
        speedup="1.00"
        eff="1.00"
        det="PASS"
    else
        par_ms="$(echo "$out" | awk '/^\[PAR\]/{for(i=1;i<=NF;i++) if($i=="Time:") print $(i+1)}')"
        bar_ms="$(echo "$out" | awk '/^\[PAR\]/{for(i=1;i<=NF;i++) if($i=="BarrierAvg:") print $(i+1)}')"
        speedup="$(awk -v s="$seq_ms" -v p="$par_ms" 'BEGIN{if(p>0) printf "%.4f", s/p; else print "0.0000"}')"
        eff="$(awk -v sp="$speedup" -v th="$t" 'BEGIN{printf "%.4f", sp/th}')"
        det="$(echo "$out" | grep -q "PASS" && echo "PASS" || echo "FAIL")"
    fi

    echo "${exp},${scen},${grid},${veh},${steps},${t},${seq_ms},${par_ms},${bar_ms},${speedup},${eff},${avg_q},${det}" >> "$CSV_OUT"
}

# 1. Strong Scaling (32x32, 16000 vehicles, 500 steps)
for SCEN in "uniform" "hotspot"; do
    for T in 1 2 4 6 8 16; do
        run_case "strong" "$SCEN" 32 16000 500 "$T"
    done
done

# 2. Grid Size Scaling (Fixed T=8, scaled vehicle count proportionally to N^2)
for SCEN in "uniform" "hotspot"; do
    for N in 16 32 48 64; do
        V=$(( N * N * 16 ))
        run_case "grid_scale" "$SCEN" "$N" "$V" 400 8
    done
done

# 3. Vehicle Density Scaling (32x32, Fixed T=8)
for SCEN in "uniform" "hotspot"; do
    for V in 4000 8000 16000 32000 48000 64000; do
        run_case "density" "$SCEN" 32 "$V" 400 8
    done
done

# 4. Weak Scaling (approx. 2000 vehicles per thread, 400 steps)
for SCEN in "uniform" "hotspot"; do
    for PAIR in "1:16:2000" "2:22:4000" "4:32:8000" "8:45:16000" "16:64:32000"; do
        IFS=":" read -r T N V <<< "$PAIR"
        run_case "weak" "$SCEN" "$N" "$V" 400 "$T"
    done
done

echo "Done!"
echo "  Text log: $TXT_OUT"
echo "  CSV data: $CSV_OUT"