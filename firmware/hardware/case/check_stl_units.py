# -*- coding: utf-8 -*-
"""解析二进制STL顶点坐标，输出包围盒尺寸，验证导出单位是否为毫米。"""
import struct, sys

def stl_bbox(path):
    with open(path, "rb") as f:
        f.read(80)                                   # 头部
        n = struct.unpack("<I", f.read(4))[0]        # 三角形数
        mn = [1e9]*3; mx = [-1e9]*3
        for _ in range(n):
            f.read(12)                               # 法线
            for _ in range(3):                       # 3顶点
                x, y, z = struct.unpack("<3f", f.read(12))
                mn[0]=min(mn[0],x); mx[0]=max(mx[0],x)
                mn[1]=min(mn[1],y); mx[1]=max(mx[1],y)
                mn[2]=min(mn[2],z); mx[2]=max(mx[2],z)
            f.read(2)                                # 属性
        return n, mn, mx

for p in [r"D:\新建文件夹 (2)\make O2 - 副本\BluePill_GasMonitor\hardware\case\bottom_case.stl",
          r"D:\新建文件夹 (2)\make O2 - 副本\BluePill_GasMonitor\hardware\case\top_lid.stl"]:
    n, mn, mx = stl_bbox(p)
    size = [mx[i]-mn[i] for i in range(3)]
    print("%s\n  三角形=%d  X=%.2f  Y=%.2f  Z=%.2f  (切片软件按mm解读)\n"
          % (p.split("\\")[-1], n, size[0], size[1], size[2]))
