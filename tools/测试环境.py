#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""环境测试脚本"""

import sys

print("=" * 50)
print("Python 环境测试")
print("=" * 50)

# 检查Python版本
print(f"\n[1] Python版本: {sys.version}")

# 检查必需模块
modules = [
    ("tkinter", "GUI界面"),
    ("serial", "串口通信 (pyserial)"),
    ("matplotlib", "波形绘制"),
    ("numpy", "数值计算"),
]

all_ok = True
for mod_name, desc in modules:
    try:
        __import__(mod_name)
        print(f"[OK] {desc}: {mod_name}")
    except ImportError as e:
        print(f"[FAIL] {desc}: {mod_name} - {e}")
        all_ok = False

print("\n" + "=" * 50)
if all_ok:
    print("所有依赖都已安装，可以运行调试工具！")
else:
    print("部分依赖缺失，请安装后再试")
print("=" * 50)

input("\n按回车键退出...")
