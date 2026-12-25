#!/usr/bin/env python3
"""一键构建：环境注入 + cmake configure(build目录) + ninja。
用法: python build_all.py [ninja额外参数]
"""
import os, sys, subprocess, shutil

IDF = r'C:\Espressif\frameworks\esp-idf'
TOOLS = r'C:\Espressif\tools'
VENV = r'C:\Espressif\python_env\idf5.3_py3.12_env'
PROJ = r'D:\SmartCarcode'
BUILD = os.path.join(PROJ, 'build')

os.environ['IDF_PATH'] = IDF
os.environ['IDF_TOOLS_PATH'] = r'C:\Espressif'
os.environ['IDF_PYTHON_ENV_PATH'] = VENV

tool_bins = [
    os.path.join(VENV, 'Scripts'),
    os.path.join(TOOLS, r'xtensa-esp-elf\esp-13.2.0_20240530\xtensa-esp-elf\bin'),
    os.path.join(TOOLS, r'riscv32-esp-elf\esp-13.2.0_20240530\riscv32-esp-elf\bin'),
    os.path.join(TOOLS, r'xtensa-esp-elf-gdb\14.2_20240403\xtensa-esp-elf-gdb\bin'),
    os.path.join(TOOLS, r'riscv32-esp-elf-gdb\14.2_20240403\riscv32-esp-elf-gdb\bin'),
    os.path.join(TOOLS, r'cmake\3.30.2\bin'),
    os.path.join(TOOLS, 'ninja', '1.12.1'),
    os.path.join(TOOLS, r'esp32ulp-elf\2.38_20240113\esp32ulp-elf\bin'),
    os.path.join(TOOLS, r'openocd-esp32\v0.12.0-esp32-20241016\openocd-esp32\bin'),
    os.path.join(TOOLS, r'idf-exe\1.0.3'),
    os.path.join(TOOLS, r'dfu-util\0.11\dfu-util-0.11-win64'),
    os.path.join(IDF, 'tools'),
    r'C:\Program Files\Git\usr\bin',   # basename/sed 等 git bash 工具（git-submodule 需要）
    r'C:\Program Files\Git\bin',
    r'C:\Program Files\Git\cmd',
]
paths = [p for p in os.environ.get('PATH', '').split(';')
         if p and '.rustup\\toolchains\\esp' not in p and 'Python311' not in p]
os.environ['PATH'] = ';'.join(tool_bins + paths)

# 不在此处删除任何文件（沙箱 safe-delete 会拦截批量删除）；若需全清请手动执行
# 重建 build 目录并 configure
os.makedirs(BUILD, exist_ok=True)

print('=== cmake configure ===', flush=True)
cfg = subprocess.call([
    'cmake', '-G', 'Ninja',
    '-DPYTHON_DEPS_CHECKED=1',
    '-DPYTHON=C:/Espressif/python_env/idf5.3_py3.12_env/Scripts/python.exe',
    '-DESP_PLATFORM=1', '-DIDF_TARGET=esp32s3',
    '-S', PROJ, '-B', BUILD,
])
if cfg != 0:
    print('CONFIGURE FAILED', flush=True)
    sys.exit(cfg)

print('=== ninja build ===', flush=True)
rc = subprocess.call(['ninja', '-C', BUILD] + sys.argv[1:])
sys.exit(rc)
