#!/bin/bash
# decomp.sh ADDR... : decompile into out/ADDR.c using the imported Ghidra project (no auto-analysis)
cd "$(dirname "$0")"
systemd-run --user --scope -q -p MemoryMax=7G -p MemorySwapMax=0 nice -n 15 \
  /opt/ghidra/support/analyzeHeadless proj rbx -process RobloxStudioBeta.exe -noanalysis -readOnly \
  -scriptPath scripts -postScript Decomp.java out "$@" > decomp.log 2>&1
grep -E "SCRIPT ERROR|Exception" decomp.log | head -5; grep -c "Decomp.java> done" decomp.log
