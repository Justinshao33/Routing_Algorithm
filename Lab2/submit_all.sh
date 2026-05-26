#!/bin/bash
# ============================================================================
# submit_all.sh — 一次跑完所有 benchmark 並上傳 Kaggle
#
# 使用方式:
#   chmod +x submit_all.sh
#   ./submit_all.sh              # 跑全部 benchmark + 上傳
#   ./submit_all.sh --no-submit  # 只跑 router + verifier，不上傳
#   ./submit_all.sh adaptec1     # 只跑指定的 benchmark
#
# 前提:
#   1. 已 make 好 router
#   2. kaggle CLI 已安裝且 ~/.kaggle/kaggle.json 已設定
#   3. 已加入所有 12 個 Kaggle competition
# ============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROUTER="${SCRIPT_DIR}/router"
VERIFIER="${SCRIPT_DIR}/verifier.py"
BENCH_DIR="${SCRIPT_DIR}/ISPD 2008 Benchmarks-20230410T050756Z-001"
RESULT_DIR="${SCRIPT_DIR}/results"
TIMEOUT=1800  # 30 分鐘 (spec 規定的上限)
SUBMIT=true
MESSAGE="v1"

# 所有 benchmark 名稱
ALL_BENCHMARKS=(
    adaptec1 adaptec2 adaptec3 adaptec4 adaptec5
    bigblue1 bigblue2 bigblue3
    newblue1 newblue2 newblue5 newblue6
)

# ---- 參數處理 ----
SELECTED=()
for arg in "$@"; do
    case "$arg" in
        --no-submit) SUBMIT=false ;;
        -m=*) MESSAGE="${arg#-m=}" ;;
        *) SELECTED+=("$arg") ;;
    esac
done

# 如果有指定 benchmark，只跑那些
if [ ${#SELECTED[@]} -gt 0 ]; then
    BENCHMARKS=("${SELECTED[@]}")
else
    BENCHMARKS=("${ALL_BENCHMARKS[@]}")
fi

# ---- 檢查前提 ----
if [ ! -x "$ROUTER" ]; then
    echo "ERROR: router 不存在，請先 make"
    echo "  cd ${SCRIPT_DIR} && make"
    exit 1
fi

if [ ! -f "$VERIFIER" ]; then
    echo "ERROR: verifier.py 不存在"
    exit 1
fi

# 建立結果目錄
mkdir -p "$RESULT_DIR"

# ---- 主流程 ----
echo "========================================================"
echo "  Global Router — Batch Run & Submit"
echo "  Router:  ${ROUTER}"
echo "  Submit:  ${SUBMIT}"
echo "  Message: ${MESSAGE}"
echo "========================================================"
echo ""

# 結果表格標頭
printf "%-12s %8s %8s %12s %8s %8s\n" \
    "Benchmark" "TOF" "MOF" "WL" "Time(s)" "Status"
printf "%-12s %8s %8s %12s %8s %8s\n" \
    "----------" "------" "------" "----------" "------" "------"

PASS=0
FAIL=0

for bench in "${BENCHMARKS[@]}"; do
    INPUT_FILE="${BENCH_DIR}/${bench}.gr"
    OUTPUT_FILE="${RESULT_DIR}/${bench}.out"

    # 檢查 input 是否存在
    if [ ! -f "$INPUT_FILE" ]; then
        printf "%-12s %8s %8s %12s %8s %8s\n" \
            "$bench" "-" "-" "-" "-" "NO_INPUT"
        FAIL=$((FAIL + 1))
        continue
    fi

    # ---- 執行 router ----
    START_TIME=$(date +%s)
    if timeout "$TIMEOUT" "$ROUTER" "$INPUT_FILE" "$OUTPUT_FILE" > /dev/null 2>&1; then
        END_TIME=$(date +%s)
        ELAPSED=$((END_TIME - START_TIME))

        # ---- 執行 verifier ----
        VERIFY_OUTPUT=$(python3 "$VERIFIER" "$INPUT_FILE" "$OUTPUT_FILE" --json 2>&1) || true

        # 解析 JSON 結果
        TOF=$(echo "$VERIFY_OUTPUT" | python3 -c "import sys,json; d=json.loads(sys.stdin.read()); print(d['tof'])" 2>/dev/null || echo "ERR")
        MOF=$(echo "$VERIFY_OUTPUT" | python3 -c "import sys,json; d=json.loads(sys.stdin.read()); print(d['mof'])" 2>/dev/null || echo "ERR")
        WL=$(echo "$VERIFY_OUTPUT"  | python3 -c "import sys,json; d=json.loads(sys.stdin.read()); print(d['wl'])" 2>/dev/null || echo "ERR")

        if [ "$TOF" = "ERR" ]; then
            printf "%-12s %8s %8s %12s %6ds %8s\n" \
                "$bench" "-" "-" "-" "$ELAPSED" "VERIFY_FAIL"
            echo "  Verifier output: $VERIFY_OUTPUT" >&2
            FAIL=$((FAIL + 1))
        else
            printf "%-12s %8s %8s %12s %6ds %8s\n" \
                "$bench" "$TOF" "$MOF" "$WL" "$ELAPSED" "OK"
            PASS=$((PASS + 1))

            # ---- 上傳 Kaggle ----
            if [ "$SUBMIT" = true ]; then
                echo "  → Submitting ${bench} to Kaggle..." >&2
                python3 "$VERIFIER" "$INPUT_FILE" "$OUTPUT_FILE" \
                    --submit -m "$MESSAGE" > /dev/null 2>&1 && \
                    echo "  ✓ Submitted ${bench}" >&2 || \
                    echo "  ✗ Submit failed for ${bench} (已加入 competition?)" >&2
            fi
        fi
    else
        END_TIME=$(date +%s)
        ELAPSED=$((END_TIME - START_TIME))
        printf "%-12s %8s %8s %12s %6ds %8s\n" \
            "$bench" "-" "-" "-" "$ELAPSED" "TLE/CRASH"
        FAIL=$((FAIL + 1))
    fi
done

echo ""
echo "========================================================"
echo "  完成: ${PASS} passed, ${FAIL} failed"
echo "  結果存放在: ${RESULT_DIR}/"
echo "========================================================"
