# -*- coding: utf-8 -*-
"""封装库清洁：删除板级(at)、reference 改为 REF**，使成为标准库封装。"""
import os, re

OUT = r"D:\新建文件夹 (2)\make O2 - 副本\BluePill_GasMonitor\hardware\pcb\kicad\GasMonitor.pretty"
for fn in os.listdir(OUT):
    if not fn.endswith(".kicad_mod"):
        continue
    p = os.path.join(OUT, fn)
    s = open(p, encoding="utf-8").read()
    # 删除模块级 (at x y [r]) —— 仅第一处(模块头之后的at)
    s = re.sub(r'\n\s*\(at -?[\d.]+ -?[\d.]+(?: -?\d+)?\)(?=\n\s*\(attr)', '', s, count=1)
    # 位号改回 REF**
    s = re.sub(r'\(fp_text reference "[^"]*"', '(fp_text reference "REF**"', s, count=1)
    open(p, "w", encoding="utf-8").write(s)
    print("CLEAN:", fn)
print("DONE")
