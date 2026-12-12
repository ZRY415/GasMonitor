# -*- coding: utf-8 -*-
"""
从 GasMonitor-Carrier.kicad_pcb 中提取全部 module，生成 KiCad 5.1 封装库
GasMonitor.pretty/*.kicad_mod（供嘉立创EDA专业版导入为元件库）。
"""
import os, re

PCB = r"D:\新建文件夹 (2)\make O2 - 副本\BluePill_GasMonitor\hardware\pcb\kicad\GasMonitor-Carrier.kicad_pcb"
OUT = r"D:\新建文件夹 (2)\make O2 - 副本\BluePill_GasMonitor\hardware\pcb\kicad\GasMonitor.pretty"

os.makedirs(OUT, exist_ok=True)

src = open(PCB, "r", encoding="utf-8").read()

# 提取每个 (module ...) 顶层块（利用括号配平）
mods = []
i = 0
while True:
    m = re.compile(r'\n  \(module ').search(src, i)
    if not m:
        break
    start = src.index("(module", m.start())
    # 括号配平找块尾
    depth = 0
    j = start
    while j < len(src):
        c = src[j]
        if c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                break
        j += 1
    mods.append(src[start:j + 1])
    i = j

count = 0
for blk in mods:
    name_m = re.search(r'\(module "([^"]+)"', blk)
    if not name_m:
        continue
    name = name_m.group(1).split(":")[-1]      # 去掉库名前缀
    body = blk.replace('(module "%s"' % name_m.group(1), '(module "%s"' % name, 1)
    # 删除网络引用（库封装不带网络）并重写为 KiCad 5.1 footprint 头
    body = re.sub(r' \(net \d+ "[^"]*"\)', '', body)
    body = body.replace('(module ', '(footprint ', 1)
    body = '(fp_lib_table\n' if False else body  # no-op 保留可读性
    out = "(module " + body[len("(footprint "):]  # 保持 module 语法(5.1 兼容)
    path = os.path.join(OUT, name + ".kicad_mod")
    open(path, "w", encoding="utf-8").write(out + "\n")
    count += 1
    print("OK:", name)

print("TOTAL:", count, "->", OUT)
