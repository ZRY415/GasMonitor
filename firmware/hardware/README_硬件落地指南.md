# 硬件落地指南 — STL 外壳 + 嘉立创EDA PCB

本目录（`hardware/`）包含气体安全监测系统的全部硬件落地物：

```
hardware/
├── case/                          ← Blender 建模成果
│   ├── bottom_case.stl            底壳(电池仓/PCB支柱/TP4056位/USB开口/出线孔)
│   ├── top_lid.stl                顶盖(OLED视窗/按键孔/蜂鸣器孔/通气槽)
│   ├── gasmonitor_case.blend      Blender 工程(可改参数重导出)
│   ├── make_case.py               参数化建模脚本(所有尺寸在文件头部)
│   └── preview_*.png              渲染预览图(3张)
└── pcb/
    ├── GasMonitor.elib            ← 嘉立创EDA专业版元件库(已建好,13器件)
    ├── GasMonitor-Carrier-kicad.zip   ← 打包好的工程(供嘉立创EDA导入)
    ├── kicad/                         ← KiCad 5.1 格式源文件
    │   ├── GasMonitor-Carrier.pro
    │   ├── GasMonitor-Carrier.sch     原理图(28网络,40元件)
    │   ├── GasMonitor-Carrier.kicad_pcb  PCB(110x70,布局+网络,未布线)
    │   ├── GasMonitor-Carrier.lib     符号库(13个符号)
    │   └── GasMonitor.pretty/         封装库(13个.kicad_mod)
    └── EDA_BRIEF.md               人工绘制备份任务书(BOM/网表/坐标)
```

***

## 零、元件库（已建好，可直接用）

嘉立创EDA专业版元件库 **GasMonitor.elib**（516KB）已通过自动化代理在软件内创建完成，
并存了一份到本目录；嘉立创EDA本地库位置：
`<用户目录>\Documents\LCEDA-Pro\libraries\GasMonitor.elib`

库内包含 **13 个器件**（符号+封装已关联）：

| 器件          | 符号         | 封装           | 用途                       |
| ----------- | ---------- | ------------ | ------------------------ |
| HDR\_1X20   | BluePill排母 | HDR-1x20     | J1/J2 BluePill插座         |
| HDR\_1X05   | TP4056接口   | HDR-1x05     | J11 充电模块                 |
| HDR\_1X04   | 4P接口       | HDR-1x04     | J3 OLED / J4 O2 / J5 CO2 |
| HDR\_1X03   | 3P接口       | HDR-1x03     | J6 蜂鸣器 / J10 压力表         |
| HDR\_1X02   | 2P接口       | HDR-1x02     | J8 按键                    |
| TERM\_1X03  | 3P端子       | TERM-5.08-3P | J12 继电器输出                |
| RELAY\_SPDT | SRD继电器     | RELAY-SRD    | U2 SRD-05VDC-SL-C        |
| PMOS\_SOT23 | PMOS       | SOT-23       | Q1 AO3401A               |
| NPN\_SOT23  | NPN        | SOT-23       | Q2/Q3 S8050              |
| R\_0805     | 电阻         | R-0805       | R1\~R14                  |
| C\_0805     | 电容         | C-0805       | C1/C2/C4/C5              |
| C\_1206     | 电容         | C-1206       | C3 10uF                  |
| D\_SOD123   | 二极管        | SOD-123      | D1 1N4148W               |

**使用方法**：在嘉立创EDA里打开 GasMonitor.elib 即可浏览/编辑；绘制新原理图时，
在元件库面板切到「GasMonitor」库，搜索位号直接放置。
若本地库没显示，把本目录的 GasMonitor.elib 双击打开一次即可。

***

## 一、把 PCB 工程导入嘉立创EDA专业版（2分钟）

**路径 A（推荐）**：打开嘉立创EDA专业版 → **开始页 → 导入 → KiCad** →
选择 `pcb\GasMonitor-Carrier-kicad.zip` → 导入后即得到原理图 + PCB 工程。

**路径 B**：若 A 报错，用官方「嘉立创EDA格式转换助手」
（prodocs.lceda.cn 文档页可下载）选择 `kicad` 文件夹转换，再
文件→导入→嘉立创EDA(专业版)。

> 官方支持说明：嘉立创EDA专业版支持导入 KiCad 5.1/5.9 格式工程（zip 包内需含
> .pro/.sch/.kicad\_pcb/.lib，本包已按此打包齐全）。

## 二、导入后必须做的 4 件事

1. **核对 J1/J2 与 Blue Pill 实物引脚顺序**：原理图按常见 BluePill 排列
   （左排 VB,C13..PB11,BOOT0,3V3,GND；右排 PB12..PB9,5V,GND,GND）。
   拿到板子对照丝印，如有出入在原理图里改引脚网络即可。
2. **核对三极管/MOS 焊接方向**：封装按 SOT-23 标准编号
   （1脚在左上，2左下，3右侧）。Q1=AO3401A(1=G,2=S,3=D)；
   Q2/Q3=S8050 假定 1=B,2=E,3=C——**焊接前看器件丝印**，若你的 S8050 是
   E-B-C 排布，装反 90° 或改用 BC847/MMBT3904（B-E-C 同排布）。
3. **继电器引脚**：U2 按 SRD-T73 标准编号（1=COM，2/5=线圈，3=NC，4=NO），
   继电器壳体底部印有引脚号，对号入座。
4. **布线**：PCB 已完成板框、安装孔、全部封装布局与**网络(飞线)关联**，
   尚未布铜。在嘉立创EDA里：先手动布 5V/SENS\_5V/GND 主电源线（≥0.5mm），
   GND 顶层/底层覆铜，其余信号 0.25mm；完成后运行 DRC；需要下单时导出 Gerber。

## 三、机械装配（配合 3D 打印外壳）

**打印参数**：PLA/PETG，0.2mm 层高，壁厚≥1.2mm，填充 25-40%，
底壳和顶盖各一件，无需支撑（自支撑槽位除外）。

**装配顺序**（M3 自攻螺丝 ×4 + M2.5/M3 × 若干）：

1. 18650×2 装入底壳左部电池托槽（槽 φ19.7，用泡棉双面胶辅助固定）；
2. TP4056 模块装底壳右前下方 2 个 φ5 支柱（M2.5 自攻）；
3. 载板 PCB 从上方放到底壳 4 个 φ7 支柱（孔位 ±50,±31），底部 M3 自攻固定；
4. Blue Pill 插入 J1/J2 排母；继电器、传感器接插件按丝印焊接；
5. OLED 模块贴顶盖沉台（27.8×27.8 凹坑）+ 热熔胶，4P 线接 J3；
6. 按键模块装顶盖背面 φ16 支承环（孔位 -50,30）；
7. 蜂鸣器模块装 PCB（顶盖 φ10 出声孔正下方）；
8. MH-Z19 / O2 模块装 PCB 顶部，对准顶盖通气槽；
9. 顶盖合壳，4 个角部 φ3.5 沉孔用 M3×10 自攻拧入底壳角柱；
10. 左壁开口：USB(烧录/调试, y=0) 与继电器出线格兰(φ8, y=-24)；
    右壁开口：TP4056 充电 USB(y=26)。

**尺寸修改**：所有开孔位置/间距都在 `case/make_case.py` 头部 PARAMS 区
（如 OLED\_POCKET、MHZ\_VENT、BATT\_R 等），改完后重跑：

```
& "D:\Blender Foundation\Blender 4.2\blender.exe" --background --python make_case.py
```

## 四、电气要点回顾

* PA1→Q2(NPN)→Q1(PMOS) 高侧开关：PA1 高电平=传感器 5V 上电（低功耗门控）；

* O2/CO2 传感器 TX 均经 1k/2k 分压（5V→3.33V）进 PA10/PA3；

* 电池 BATT+ 经 100k/100k 进 PA0（ADC 内部基准反算 VDD）；

* MPX5700AP VOUT 经 150k/100k + 100nF 进 PA6，其供电取自 SENS\_5V（间歇供电）；

* 继电器线圈由 Q3 驱动，D1 续流，输出经 J12 端子接外部负载。

> 提醒：`C:\Users\zry15\Documents\LCEDA-Pro\projects\` 下如存在早期自动化尝试
> 生成的空工程 `GasMonitor-Carrier.eprj`，确认无用后可删除。

