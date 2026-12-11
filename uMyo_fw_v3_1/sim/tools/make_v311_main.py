#!/usr/bin/env python3
"""Turn the v3.1.1 main.c into something the simulator can drive.

v3.1.1 has the BLE part of the main loop inline in main(); the current firmware has it in
ble_mode_service(). Move that block into the same function (verbatim) so fw_glue.c can call it.
Usage: make_v311_main.py <in main.c> <out main.c>
"""
import sys

src = open(sys.argv[1]).read()
head = "        if (radio_mode == radio_mode_ble)\n        {\n"
i = src.find(head)
if i < 0:
    sys.exit("BLE block not found in main loop")
j = i + len(head)
depth = 1
k = j
while depth:
    c = src[k]
    if c == "{":
        depth += 1
    elif c == "}":
        depth -= 1
    k += 1
body = src[j:k - 1]
src = src[:i] + "        if (radio_mode == radio_mode_ble)\n            ble_mode_service(ms);\n" + src[k:]
fn = "static void ble_mode_service(uint32_t ms)\n{\n" + body + "}\n\n"
m = src.find("int main(void)")
if m < 0:
    sys.exit("main() not found")
src = src[:m] + fn + src[m:]
open(sys.argv[2], "w").write(src)
