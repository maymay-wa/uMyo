#!/usr/bin/env python3
"""A/B outcome table: the same scenarios and seeds on every simulator variant.

usage (from sim/, after `make`):
    python3 tools/ab_metrics.py [seeds] [scenario ...]

Defaults: 10 seeds; a representative set of scenarios. Per scenario and variant it prints
how many runs passed, EMG samples lost in transport, mean EMG latency, supervision timeouts
(unexpected link losses), expected link losses (missed instants, connections never
established), and interrupts held off by flash operations.
"""
import re
import statistics as st
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

VARIANTS = ("v311", "legacy", "ungated", "strict")
DEFAULT_SCENARIOS = ["ios-s2p", "ios-param-reject", "ios-harsh", "android-samsung", "android14",
                     "drift+60-30ms", "drift+120-15ms", "reconnect", "walk-away", "late-chmap",
                     "rename-storm", "boot-compact"]

seeds = int(sys.argv[1]) if len(sys.argv) > 1 else 10
scenarios = sys.argv[2:] or DEFAULT_SCENARIOS


def run(variant, scenario):
    out = subprocess.run([f"build/umyo_sim_{variant}", "-s", scenario, "-n", str(seeds), "-v", "1", "-maxprint", "0"],
                         capture_output=True, text=True).stdout
    rows = []
    for block in re.split(r"\n(?=\S+ +seed )", out):
        m = re.search(r"(\d+) samples \((\d+)/s\); missing (\d+)", block)
        res = re.search(r" seed \d+ +(pass|FAIL)", block)
        if not m or not res:
            continue
        lat = re.search(r"mean ([\d.]+) ms", block)
        held = re.search(r"(\d+) interrupt\(s\) held off", block)
        samples, missing = int(m[1]), int(m[3])
        rows.append(dict(
            ok=res[1] == "pass",
            loss=100.0 * missing / max(1, samples + missing),
            lat=float(lat[1]) if lat else 0.0,
            sup=len(re.findall(r"disconnected \(supervision timeout\)", block)),
            exp=len(re.findall(r"disconnected \((supervision timeout after a missed|not established)", block)),
            held=int(held[1]) if held else 0))
    return variant, scenario, rows


jobs = [(v, s) for s in scenarios for v in VARIANTS]
with ThreadPoolExecutor(8) as ex:
    results = {(v, s): rows for v, s, rows in ex.map(lambda j: run(*j), jobs)}

head = f"{'scenario':18} | {'variant':7} | {'pass':>5} | {'EMG lost':>8} | {'mean lat':>9} | {'sup. timeouts':>13} | {'expected':>8} | {'IRQs held':>9}"
print(head)
print("-" * len(head))
for s in scenarios:
    for v in VARIANTS:
        r = results[(v, s)]
        if not r:
            print(f"{s:18} | {v:7} | no data")
            continue
        print(f"{s:18} | {v:7} | {sum(x['ok'] for x in r):>2}/{len(r):<2} | {st.mean(x['loss'] for x in r):>7.1f}% | "
              f"{st.mean(x['lat'] for x in r):>6.1f} ms | {sum(x['sup'] for x in r):>13} | {sum(x['exp'] for x in r):>8} | "
              f"{sum(x['held'] for x in r):>9}")
    print("-" * len(head))
