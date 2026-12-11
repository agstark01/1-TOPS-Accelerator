#!/usr/bin/env bash
# ==============================================================================
# Simulation Runner Script (run_sim.sh)
# Usage:
#   ./script2run.sh          -> Run in terminal batch mode (default)
#   ./script2run.sh -g       -> Run in QuestaSim/ModelSim GUI mode
#   ./script2run.sh -c       -> Clean simulation artifacts
# ==============================================================================

set -e

DO_FILE="run.do"
FLIST="files.f"
LOG_FILE="sim.log"
MODE="batch"

module load mentor/questasim/2023.4_5
# Parse command-line arguments
while getopts "gch" opt; do
    case "$opt" in
        g) MODE="gui" ;;
        c) MODE="clean" ;;
        h|*)
            echo "Usage: $0 [-g (GUI mode)] [-c (Clean)]"
            exit 0
            ;;
    esac
done

# 1. Clean option
if [ "$MODE" == "clean" ]; then
    echo "[INFO] Cleaning simulation artifacts..."
    rm -rf work transcript vsim.wlf *.vcd "$LOG_FILE" modelsim.ini
    echo "[INFO] Clean complete."
    exit 0
fi

# 2. Sanity checks
if ! command -v vsim &> /dev/null; then
    echo "[ERROR] 'vsim' not found in PATH. Please source your ModelSim/QuestaSim environment."
    exit 1
fi

if [ ! -f "$DO_FILE" ] || [ ! -f "$FLIST" ]; then
    echo "[ERROR] Missing '$DO_FILE' or '$FLIST' in the current directory."
    exit 1
fi

# 3. Execute simulation
if [ "$MODE" == "gui" ]; then
    echo "[INFO] Launching ModelSim/QuestaSim in GUI mode..."
    vsim -do "$DO_FILE" -l "$LOG_FILE"
else
    echo "[INFO] Running simulation in batch mode (logging to $LOG_FILE)..."
    vsim -c -do "do $DO_FILE; quit -f" -l "$LOG_FILE"

    # Quick pass/fail summary check from the log
    echo "-----------------------------------------------------------------"
    if grep -q "SIMULATION PASSED" "$LOG_FILE"; then
        grep "SIMULATION PASSED" "$LOG_FILE"
    elif grep -q "SIMULATION FAILED" "$LOG_FILE"; then
        grep "SIMULATION FAILED" "$LOG_FILE"
        exit 1
    else
        echo "[WARN] Simulation ended without standard completion banner. Check $LOG_FILE."
    fi
fi
