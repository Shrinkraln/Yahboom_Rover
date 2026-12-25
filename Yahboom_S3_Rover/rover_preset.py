#!/usr/bin/env python3
"""在 Yahboom_S3_Rover 工程根目录执行。只更新四轮车非网络预设，保留已有网络参数。"""
import argparse
import os
from pathlib import Path
import re
import stat
import tempfile

PRESET = dict(line.split("=", 1) for line in """
CONFIG_IDF_TARGET="esp32s3"
CONFIG_LIBC_NEWLIB=y
CONFIG_ESP_MAIN_TASK_STACK_SIZE=6144
CONFIG_FREERTOS_HZ=1000
CONFIG_ESP_TASK_WDT_EN=y
CONFIG_ESP_TASK_WDT_INIT=y
CONFIG_ESP_TASK_WDT_PANIC=y
CONFIG_ESP_TASK_WDT_TIMEOUT_S=3
CONFIG_ESPTOOLPY_FLASHMODE_DIO=y
CONFIG_ESPTOOLPY_FLASHFREQ_80M=y
CONFIG_ESPTOOLPY_FLASHSIZE_4MB=y
CONFIG_PARTITION_TABLE_SINGLE_APP_LARGE=y
CONFIG_ROVER_LAB2=y
CONFIG_ROVER_ENABLE=y
CONFIG_ROVER_TRACK_MM=310
CONFIG_ROVER_LENGTH_MM=200
CONFIG_ROVER_CIRCUM_MM10=2042
CONFIG_ROVER_TICKS=1040
CONFIG_ROVER_STOP_MM=200
CONFIG_ROVER_DUTY_MIN=512
CONFIG_ROVER_DUTY_CAP=650
""".strip().splitlines())
OTHER = re.compile(r'CONFIG_(?:LIBC_PICOLIBC|ROVER_V2|ESPTOOLPY_FLASH(?:MODE_[A-Z]+|SIZE_\d+MB|FREQ_\d+M)|PARTITION_TABLE_(?:SINGLE_APP|TWO_OTA|TWO_OTA_LARGE|CUSTOM))')
ENTRY = re.compile(r'(?:# )?(CONFIG_\w+)(?:=(.*)| is not set)')

def update(old, path):
    result, seen = [], set()
    for line in old.splitlines():
        m = ENTRY.fullmatch(line.strip())
        if not m:
            result.append(line)
            continue
        key, value = m.groups()
        if key == "CONFIG_IDF_TARGET" and value != '"esp32s3"':
            raise SystemExit(f"{path} 目标非 ESP32-S3，未修改。")
        if key == "CONFIG_ROVER_V2" and value == "y":
            raise SystemExit(f"{path} 已选双轮 V2，不能套用四轮预设。")
        if key in PRESET or OTHER.fullmatch(key):
            if result and result[-1].strip() == '# default:':
                result.pop()
            if key not in seen:
                result.append(f'{key}={PRESET[key]}' if key in PRESET else f'# {key} is not set')
                seen.add(key)
        else:
            result.append(line)
    result.extend(f"{k}={v}" for k,v in PRESET.items() if k not in seen)
    return '\n'.join(result)+'\n'

def verify():
    h = Path('build/config/sdkconfig.h')
    if not h.is_file():
        raise SystemExit('请先执行 idf.py build。')
    actual = dict(re.findall(r'^#define (CONFIG_\w+) +(.+)$', h.read_text(), re.M))
    bad = [k for k,v in PRESET.items() if actual.get(k) != ('1' if v == 'y' else v)]
    if bad:
        raise SystemExit('编译配置不符，请检查 ' + ', '.join(bad))
    print(f'构建配置核对通过，共 {len(PRESET)} 项。LAB2 四轮，stop_mm=200，PWM 512/650。')

def write_atomic(p, data):
    with tempfile.NamedTemporaryFile(dir=p.parent, delete=False) as f:
        temp = Path(f.name)
        try:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
            temp.chmod(stat.S_IMODE(p.stat().st_mode))
            os.replace(temp, p)
        finally:
            if temp.exists():
                temp.unlink()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true',help='仅核对构建后的配置头文件')
    args = parser.parse_args()
    if args.check:
        return verify()
    k = Path('main/Kconfig.projbuild')
    defaults, active = Path('sdkconfig.defaults'), Path('sdkconfig')
    scan = Path('tools/check_scan.py')
    if not k.is_file() or not defaults.is_file() or not Path('main/drive.c').is_file():
        raise SystemExit('请先 cd 到 Yahboom_S3_Rover 工程根目录。')
    paths = [k,defaults] + [p for p in (active,scan) if p.is_file()]
    if any(p.is_symlink() for p in paths):
        raise SystemExit('配置为符号链接，未修改。')
    old = {p:p.read_text(encoding='utf-8') for p in paths}
    for key in PRESET:
        if key.startswith('CONFIG_ROVER_') and not re.search(r'(?m)^\s*config +'+key[7:]+r'\s*$',old[k]):
            raise SystemExit(f'固件版本不匹配，缺少 {key}。未修改。')
    new = {p:update(old[p], p) for p in (defaults,active) if p in old}
    new[k], n = re.subn(r'(?m)(^[ \t]*config ROVER_STOP_MM[ \t]*\n(?:[ \t]+(?:int|range) [^\n]*\n)*[ \t]+default +)\d+[ \t]*$',r'\g<1>200',old[k])
    if n != 1:
        raise SystemExit('无法定位 ROVER_STOP_MM 默认值，未修改。')
    if scan in old:
        new[scan] = old[scan].replace("('--mm',type=int,default=350)", "('--mm',type=int,default=200)")
    changes = [p for p in paths if old[p]!=new[p]]
    if changes:
        root = Path.home()/'.local/state/yahboom-rover'
        root.mkdir(mode=0o700, parents=True, exist_ok=True)
        backup = Path(tempfile.mkdtemp(prefix='before-200mm-',dir=root))
        for p in changes:
            dest = backup/p
            dest.parent.mkdir(parents=True,exist_ok=True)
            dest.write_bytes(p.read_bytes())
            dest.chmod(0o600)
        print('修改前备份（含本机配置，请勿上传）',backup)
        for p in changes:
            write_atomic(p,new[p].encode('utf-8'))
            print('已更新',p)
    else:
        print('已是目标预设。')
    print('LAB2 四轮，雷达全周停车阈值 200 mm，网络设置未改动。')
    print('已允许检查通过并收到零速后的 PWM 输出。首次测试请架空车轮。')

if __name__=='__main__':
    main()
