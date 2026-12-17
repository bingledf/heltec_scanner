#!/usr/bin/env python3
"""
pii_check.py — block commits containing personally / locationally identifying data.

Scans staged files (default) or given paths for:
  * full MAC addresses (except documented placeholders)
  * Meshtastic node IDs (!xxxxxxxx)
  * absolute home-directory paths
  * GPS-style lat/lon pairs
  * a local denylist of exact strings (pii_denylist.local.txt, gitignored)

Install as hook:  ln -sf ../../tools/pii_check.py .git/hooks/pre-commit
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ALLOW_MACS = {"aa:bb:cc:dd:ee:ff", "aa:bb:cc:dd:ee:01", "aa:bb:cc:dd:ee:02",
              "ff:ff:ff:ff:ff:ff", "00:00:00:00:00:00"}
PATTERNS = {
    "MAC address": re.compile(r"\b(?:[0-9A-Fa-f]{2}[:-]){5}[0-9A-Fa-f]{2}\b"),
    "Meshtastic node ID": re.compile(r"(?<![\w!])![0-9a-f]{8}\b"),
    "home path": re.compile(r"/(?:home|Users)/[A-Za-z0-9_.-]+/"),
    "lat/lon pair": re.compile(r"-?\b\d{1,2}\.\d{4,}\s*,\s*-?\d{1,3}\.\d{4,}\b"),
}
ALLOW_NODE_IDS = {"!a1b2c3d4", "!ffffffff"}
SKIP_SUFFIXES = {".png", ".jpg", ".bin", ".pdf"}


def staged_files():
    out = subprocess.run(["git", "diff", "--cached", "--name-only", "--diff-filter=ACMR"],
                         cwd=ROOT, capture_output=True, text=True, check=True).stdout
    return [ROOT / f for f in out.splitlines() if f]


def load_denylist():
    p = ROOT / "pii_denylist.local.txt"
    if not p.exists():
        return []
    return [l.strip() for l in p.read_text().splitlines() if l.strip() and not l.startswith("#")]


def main():
    files = [Path(a).resolve() for a in sys.argv[1:]] or staged_files()
    deny = load_denylist()
    hits = 0
    for f in files:
        if not f.is_file() or f.suffix in SKIP_SUFFIXES or f.name == "pii_check.py":
            continue
        try:
            lines = f.read_text(errors="replace").splitlines()
        except Exception:
            continue
        rel = f.relative_to(ROOT) if f.is_relative_to(ROOT) else f
        for n, line in enumerate(lines, 1):
            for label, rx in PATTERNS.items():
                for m in rx.finditer(line):
                    v = m.group(0)
                    if label == "MAC address" and v.lower().replace("-", ":") in ALLOW_MACS:
                        continue
                    if label == "Meshtastic node ID" and v.lower() in ALLOW_NODE_IDS:
                        continue
                    print(f"{rel}:{n}: {label}: {v}")
                    hits += 1
            low = line.lower()
            for d in deny:
                if d.lower() in low:
                    print(f"{rel}:{n}: denylisted string: {d}")
                    hits += 1
    if hits:
        print(f"\n[pii_check] {hits} potential identifier(s) found — commit blocked.")
        return 1
    print("[pii_check] clean")
    return 0


if __name__ == "__main__":
    sys.exit(main())
