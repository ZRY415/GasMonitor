# -*- coding: utf-8 -*-
"""
GasMonitor 手持机壳参数化建模脚本 (Blender 4.2, 无头模式运行)
用法: blender.exe --background --python make_case.py

输出:
  - bottom_case.stl   底壳(含电池仓/PCB支柱/TP4056支柱/角柱/散热孔/USB开口/格兰孔)
  - top_lid.stl       顶盖(含OLED视窗/按键孔/蜂鸣器孔/CO2与O2通气槽/压力传感器槽)
  - gasmonitor_case.blend  完整工程文件(可再编辑)
  - preview_*.png     渲染预览图

设计要点(单位 mm, 原点=机壳中心, 底面 z=0):
  外形 130 x 80 x 46; 底壳高42 壁厚2.5; 顶盖板厚4
  内部: 2x18650电池仓(左) / TP4056模块位(右前下方) / 载板PCB 110x70 支柱高24
  PCB上方: BluePill插座 / SRD继电器 / MH-Z19 / O2模块 / 压力表 / 蜂鸣器 / 接线端子
所有关键尺寸集中在下方 PARAMS, 按实际模块微调后重跑即可。
"""
import bpy, math, os, sys, traceback

OUT = r"D:\新建文件夹 (2)\make O2 - 副本\BluePill_GasMonitor\hardware\case"
os.makedirs(OUT, exist_ok=True)

# ================= PARAMS (mm) =================
CASE_L, CASE_W   = 130.0, 80.0     # 外形长宽
BOTTOM_H         = 42.0            # 底壳总高
WALL, FLOOR      = 2.5, 2.5        # 壁厚/底厚
LID_T            = 4.0             # 顶盖板厚
LID_Z            = BOTTOM_H        # 顶盖下表面高度

PCB_L, PCB_W     = 110.0, 70.0     # 载板尺寸
PCB_Z            = 24.0            # PCB安装面高度(支柱顶)
PCB_HOLE         = ((-50.0,-30.0),(50.0,-30.0),(-50.0,30.0),(50.0,30.0))
STOFF_D, STOFF_HOLE_D = 7.0, 2.7   # 支柱外径 / M3自攻底孔

CORNER           = ((-60.0,-34.5),(60.0,-34.5),(-60.0,34.5),(60.0,34.5))
CB_D, CB_HOLE_D  = 9.0, 2.7        # 角柱径 / 螺纹底孔

BATT_PLAT_L, BATT_SLOT_L = 75.0, 68.0  # 电池平台长 / 电池槽长(65mm电池+3mm余量)
BATT_Y, BATT_R  = 11.0, 9.85           # 两槽Y / 槽半径(φ19.7)
BATT_PLAT_CX, BATT_SLOT_CX = -25.5, -27.0  # 平台中心X(跨-63~+12) / 槽中心X(跨-61~+7)
BATT_ZC          = 13.5            # 槽中心高
ENDSTOP_X        = 12.0            # 电池右端挡块中心

TP_BOSSES        = ((38.0,25.0),(56.0,25.0))  # TP4056模块支柱
TP_HOLE_D        = 2.7

USB_DBG          = (-65.0, 0.0, 36.3)   # 左壁 BluePill USB 口 (x,y,z)
USB_CHG          = ( 65.0, 26.0, 8.5)   # 右壁 TP4056 充电口
USB_SIZE         = (6.5, 9.0, 6.5)      # 开口尺寸 (沿贯通轴/横/竖)
GLAND            = (-65.0, -24.0, 30.0) # 左壁继电器出线格兰孔 φ8
VENT_R_Y         = (-30.0,-18.0,-6.0)   # 右壁散热槽Y
VENT_FB_X        = (-30.0,-15.0,0.0,15.0,30.0)  # 前后壁散热槽X
VENT_Z, VENT_SZ  = 9.1, 2.2

# ---- 顶盖特征 ----
OLED_C           = (42.0, 22.0)          # OLED模块中心(0.96寸 27.3x27.3)
OLED_POCKET      = (27.8, 27.8, 2.2)     # 沉台
OLED_WINDOW      = (24.0, 12.0)          # 显示视窗
BTN_C, BTN_D     = (-50.0, 30.0), 7.0    # 按键孔中心/孔径
BTN_BOSS_D       = 16.0                  # 按键模块支承环径(顶盖背面)
BUZZ_C, BUZZ_D   = (-2.0, 26.0), 10.0    # 蜂鸣器出声孔
MHZ_VENT_X       = (6.0, 20.0, 34.0, 48.0)  # CO2(MH-Z19)通气槽X
MHZ_VENT_Y       = (-25.0, -13.0)
O2_VENT_C        = (-30.0, (20.0, 25.0, 30.0))  # O2模块通气槽
PRESS_SLOT       = (22.0, 14.0, 6.0, 10.0)      # 压力表气口槽 (cx,cy,w,h)
VENT_SLOT_L, VENT_SLOT_W = 14.0, 2.0
TEXT_STR, TEXT_C, TEXT_SIZE = "GAS SAFETY MONITOR", (-20.0, 34.5), 3.0

# ================= 基础工具 =================
def _sel(obj):
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj

def box(name, c, s):
    """@brief 长方体  @param c 中心(x,y,z)  @param s 尺寸(sx,sy,sz)"""
    bpy.ops.mesh.primitive_cube_add(location=c)
    o = bpy.context.object; o.name = name
    o.dimensions = s
    _sel(o); bpy.ops.object.transform_apply(scale=True, location=False, rotation=False)
    return o

def cyl(name, c, d, h, axis='Z'):
    """@brief 圆柱  @param c 中心 @param d 直径 @param h 长 @param axis 轴向 Z/X/Y"""
    rot = {'Z':(0,0,0), 'X':(0,math.radians(90),0), 'Y':(math.radians(90),0,0)}[axis]
    dim = {'Z':(d,d,h), 'X':(h,d,d), 'Y':(d,h,d)}[axis]
    bpy.ops.mesh.primitive_cylinder_add(vertices=48, location=c, rotation=rot)
    o = bpy.context.object; o.name = name
    o.dimensions = dim
    _sel(o); bpy.ops.object.transform_apply(scale=True, location=False, rotation=False)
    return o

def _bool(base, parts, op):
    for p in parts:
        mod = base.modifiers.new('B', 'BOOLEAN')
        mod.operation = op; mod.object = p
        try: mod.solver = 'EXACT'
        except Exception: pass
        _sel(base)
        bpy.ops.object.modifier_apply(modifier=mod.name)
        bpy.data.objects.remove(p, do_unlink=True)

def cut(base, tools):
    """@brief 布尔差(挖孔/开槽), 完成后删除工具体"""
    _bool(base, tools, 'DIFFERENCE')

def merge(base, parts):
    """@brief 布尔并(加支柱/凸台), 完成后删除工具体"""
    _bool(base, parts, 'UNION')

def mat(name, rgb):
    m = bpy.data.materials.new(name); m.use_nodes = True
    bs = None
    for n in m.node_tree.nodes:          # 按类型查找, 避免节点名差异
        if n.type == 'BSDF_PRINCIPLED':
            bs = n; break
    if bs:
        bs.inputs['Base Color'].default_value = (*rgb, 1.0)
        bs.inputs['Roughness'].default_value = 0.55
    return m

# ================= 清场 =================
bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete()
for blk in (bpy.data.meshes, bpy.data.cameras, bpy.data.lights):
    for b in list(blk): blk.remove(b, do_unlink=True)
sc = bpy.context.scene
try:
    sc.unit_settings.system = 'METRIC'
    sc.unit_settings.scale_length = 0.001
    sc.unit_settings.length_unit = 'MILLIMETERS'
except Exception:
    pass

# ================= 底壳 =================
bottom = box("BottomCase", (0,0,BOTTOM_H/2), (CASE_L, CASE_W, BOTTOM_H))
cut(bottom, [box("cav", (0,0,FLOOR+(BOTTOM_H-FLOOR+2)/2),
                 (CASE_L-2*WALL, CASE_W-2*WALL, BOTTOM_H-FLOOR+2))])

# 内部结构: 电池平台 + 端挡 + PCB支柱 + TP4056支柱 + 角柱
merge(bottom, [
    box("battplat", (BATT_PLAT_CX, 0, 2.4+14.1/2), (BATT_PLAT_L, 44.0, 14.1)),
    box("endstop", (ENDSTOP_X, 0, 2.4+20.6/2), (4.0, 44.0, 20.6)),
    *[cyl("stoff", (x,y,2.4+21.6/2), STOFF_D, 21.6) for (x,y) in PCB_HOLE],
    *[cyl("tpb", (x,y,4.5), 5.0, 4.0) for (x,y) in TP_BOSSES],
    *[cyl("cb", (x,y,2.4+39.0/2), CB_D, 39.0) for (x,y) in CORNER],  # 顶41.4 与顶盖留0.6间隙
])

# 挖特征: 电池槽 / 各螺纹底孔 / USB口 / 格兰孔 / 散热槽
tools = [
    *[cyl("bg", (BATT_SLOT_CX, y, BATT_ZC), 2*BATT_R, BATT_SLOT_L, 'X')
      for y in (BATT_Y,-BATT_Y)],
    *[cyl("sh", (x,y,20.75), STOFF_HOLE_D, 9.5) for (x,y) in PCB_HOLE],
    *[cyl("th", (x,y,5.25), TP_HOLE_D, 5.5) for (x,y) in TP_BOSSES],  # z2.5~8不穿透底板
    *[cyl("ch", (x,y,36.0), CB_HOLE_D, 11.0) for (x,y) in CORNER],    # z30.5~41.5
    box("usbd", USB_DBG, USB_SIZE),
    box("usbc", USB_CHG, (USB_SIZE[1], USB_SIZE[0], USB_SIZE[2])),
    cyl("gland", GLAND, 8.0, 12.0, 'Y'),
    *[box("vr", (CASE_L/2, y, VENT_Z), (WALL+4, 6.0, VENT_SZ)) for y in VENT_R_Y],
    *[box("vf", (x, -CASE_W/2, VENT_Z), (6.0, WALL+4, VENT_SZ)) for x in VENT_FB_X],
    *[box("vb", (x,  CASE_W/2, VENT_Z), (6.0, WALL+4, VENT_SZ)) for x in VENT_FB_X],
]
cut(bottom, tools)

# ================= 顶盖 =================
lid = box("TopLid", (0,0,LID_Z+LID_T/2), (CASE_L, CASE_W, LID_T))

# 按键支承环(顶盖背面) + 凸字
merge(lid, [cyl("btnb", (BTN_C[0], BTN_C[1], LID_Z-3.0), BTN_BOSS_D, 6.0)])
try:
    bpy.ops.object.text_add(location=(TEXT_C[0], TEXT_C[1], LID_Z+LID_T-0.1))
    t = bpy.context.object; t.name = "Title"
    td = t.data
    td.body = TEXT_STR; td.size = TEXT_SIZE; td.extrude = 0.6
    td.align_x = 'CENTER'; td.align_y = 'CENTER'
    _sel(t); bpy.ops.object.convert(target='MESH')
    _sel(t); bpy.ops.object.transform_apply(scale=True, location=False, rotation=False)
    merge(lid, [t])
except Exception:
    print("TEXT SKIP:", traceback.format_exc())

# 顶盖开孔: 角螺孔+沉台 / OLED沉台+视窗 / 按键孔 / 蜂鸣器孔 / 通气槽
lid_tools = [
    *[cyl("lh", (x,y, LID_Z+LID_T/2), 3.5, LID_T+3) for (x,y) in CORNER],
    *[cyl("lcb", (x,y, LID_Z+LID_T-1.0), 6.5, 3.0) for (x,y) in CORNER],
    box("oledp", (OLED_C[0], OLED_C[1], LID_Z+LID_T-1.1), OLED_POCKET),
    box("oledw", (OLED_C[0], OLED_C[1], LID_Z+LID_T/2), (OLED_WINDOW[0], OLED_WINDOW[1], LID_T+4)),
    cyl("btnh", (BTN_C[0], BTN_C[1], LID_Z+LID_T/2), BTN_D, LID_T+8),
    cyl("bzh", (BUZZ_C[0], BUZZ_C[1], LID_Z+LID_T/2), BUZZ_D, LID_T+4),
    *[box("mv", (x, y, LID_Z+LID_T/2), (VENT_SLOT_L, VENT_SLOT_W, LID_T+4))
      for x in MHZ_VENT_X for y in MHZ_VENT_Y],
    *[box("ov", (O2_VENT_C[0], y, LID_Z+LID_T/2), (VENT_SLOT_L, VENT_SLOT_W, LID_T+4))
      for y in O2_VENT_C[1]],
    box("ps", (PRESS_SLOT[0], PRESS_SLOT[1], LID_Z+LID_T/2),
        (PRESS_SLOT[2], PRESS_SLOT[3], LID_T+4)),
]
cut(lid, lid_tools)

# ================= 材质 =================
m_gray = mat("ABS_Dark", (0.16, 0.16, 0.17))
m_org  = mat("ABS_Orange", (0.90, 0.36, 0.05))
bottom.data.materials.append(m_gray)
lid.data.materials.append(m_org)

# ================= 相机 / 灯光 / 渲染 =================
from mathutils import Vector

def look(obj, loc, target):
    obj.location = loc
    d = Vector(target) - Vector(loc)
    obj.rotation_euler = Vector((0,0,-1)).rotation_difference(d.normalized()).to_euler()

cam_d = bpy.data.cameras.new('Cam'); cam_d.lens = 42
cam = bpy.data.objects.new('Cam', cam_d)
sc.collection.objects.link(cam); sc.camera = cam

sun_d = bpy.data.lights.new('Sun', 'SUN'); sun_d.energy = 3.2
sun = bpy.data.objects.new('Sun', sun_d); sc.collection.objects.link(sun)
sun.rotation_euler = (math.radians(55), 0, math.radians(35))

fill_d = bpy.data.lights.new('Fill', 'AREA'); fill_d.size = 180; fill_d.energy = 35
fill = bpy.data.objects.new('Fill', fill_d); sc.collection.objects.link(fill)
look(fill, (150,-170,190), (0,0,15))

world = bpy.data.worlds.new('W'); world.use_nodes = True
bg = None
for n in world.node_tree.nodes:
    if n.type == 'BACKGROUND': bg = n; break
if bg: bg.inputs[0].default_value = (0.88, 0.88, 0.90, 1)
sc.world = world

sc.render.engine = 'CYCLES'
try: sc.cycles.device = 'CPU'
except Exception: pass
sc.cycles.samples = 24
sc.render.resolution_x = 1000; sc.render.resolution_y = 700

def render(path, cam_loc, target, solo=None):
    if solo is not None:
        for o in (bottom, lid):
            if o is not solo: o.hide_render = True
            else: o.hide_render = False
    look(cam, cam_loc, target)
    sc.render.filepath = path
    bpy.ops.render.render(write_still=True)
    if solo is not None:
        for o in (bottom, lid): o.hide_render = False

render(os.path.join(OUT, "preview_iso.png"),       (175,-160,125), (0,0,18))
render(os.path.join(OUT, "preview_bottom.png"),    (175,-160,95),  (0,0,15), solo=bottom)
render(os.path.join(OUT, "preview_lid.png"),       (55,-105,195),  (0,0,44), solo=lid)

# ================= 导出 STL / 保存工程 =================
def export_stl(obj, path):
    _sel(obj)
    try:
        bpy.ops.export_mesh.stl(filepath=path, use_selection=True)
        print("STL OK(legacy):", path)
    except Exception:
        try:
            bpy.ops.wm.stl_export(filepath=path, export_selected_objects=True)
            print("STL OK(new):", path)
        except Exception:
            print("STL FAIL:", path, traceback.format_exc())

export_stl(bottom, os.path.join(OUT, "bottom_case.stl"))
export_stl(lid,    os.path.join(OUT, "top_lid.stl"))
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, "gasmonitor_case.blend"))
print("DONE ->", OUT)
