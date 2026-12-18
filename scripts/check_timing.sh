#!/usr/bin/env bash
set -euo pipefail

STA_SUMMARY="${1:-output_files/PentiumPC.sta.summary}"
MAP_RPT="${2:-${STA_SUMMARY%.sta.summary}.map.rpt}"

if [[ ! -f "$STA_SUMMARY" ]]; then
    echo "ERROR: STA summary not found: $STA_SUMMARY" >&2
    exit 2
fi

fail=0
corners=0

python3 - "$STA_SUMMARY" <<'PY' || fail=1
import re, sys

path = sys.argv[1]
text = open(path, "r", encoding="utf-8", errors="replace").read()

cur_type = ""
violations = []
checked = 0

for line in text.splitlines():
    m_type = re.match(r"^\s*Type\s*:\s*(.+)$", line)
    if m_type:
        cur_type = m_type.group(1).strip()
        continue
    m_slack = re.match(r"^\s*Slack\s*:\s*([+-]?[0-9]+(?:\.[0-9]+)?)", line)
    if m_slack:
        val = float(m_slack.group(1))
        checked += 1
        if val < 0.0:
            violations.append((cur_type, "Slack", val))
        continue
    m_tns = re.match(r"^\s*TNS\s*:\s*([+-]?[0-9]+(?:\.[0-9]+)?)", line)
    if m_tns:
        val = float(m_tns.group(1))
        if val < 0.0:
            violations.append((cur_type, "TNS", val))

if checked == 0:
    print(f"ERROR: No Slack entries parsed from {path}", file=sys.stderr)
    sys.exit(2)

if violations:
    print(f"FAIL: {len(violations)} timing violation(s) in {path}:", file=sys.stderr)
    for t, k, v in violations:
        print(f"  {t}: {k} = {v:.3f} ns", file=sys.stderr)
    sys.exit(1)

print(f"TIMING PASS: {checked} Slack checks >= 0.000 ns (TNS = 0.000) in {path}")
PY

if [[ -f "$MAP_RPT" ]]; then
    if grep -nE "276007|276020" "$MAP_RPT" | grep -iE "cache|l1|l2|tag|tlb|btb|wram|bfifo|fifo|ram|rom" >/tmp/pentium_m10k_check.$$ 2>/dev/null; then
        echo "WARNING: Potential M10K inference drop (276007/276020) in $MAP_RPT:" >&2
        cat /tmp/pentium_m10k_check.$$ >&2
        rm -f /tmp/pentium_m10k_check.$$
        fail=1
    else
        rm -f /tmp/pentium_m10k_check.$$
        echo "M10K CHECK PASS: 0 cache/core 276007/276020 drops in $MAP_RPT"
    fi
fi

exit "$fail"
