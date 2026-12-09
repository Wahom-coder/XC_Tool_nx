# -*- coding: utf-8 -*-
"""
one_click_analysis.py — 一键分析任意零件的通用入口
用法: 修改 PART_FILE 和 OUTPUT_JSON，然后运行
"""
import os, sys

# 加库路径
LIB_DIR = r"D:\cwh\XC_Tool_nx"
sys.path.insert(0, LIB_DIR)

# ═══════════════════════════════════════════════════════════
# 配置区 — 修改这里分析不同零件
# ═══════════════════════════════════════════════════════════
PART_FILE = r"D:\cwh\XC_Tool_nx\ALM350-DP04-J027-V1.STEP"
OUTPUT_JSON = r"D:\cwh\XC_Tool_nx\output\ALM350_reachability_analysis.json"
# ═══════════════════════════════════════════════════════════

# Import analysis module
from feature_setup_analyzer import run_analysis

# Run
result = run_analysis(
    part_path=PART_FILE,
    output_json=OUTPUT_JSON,
    create_cam_if_missing=True,
)

print("\nDone! JSON output:", OUTPUT_JSON)