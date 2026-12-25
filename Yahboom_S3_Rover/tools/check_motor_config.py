"""Read effective ESP-IDF settings, never print credentials or send commands."""
import argparse
from pathlib import Path

def main():
    ap=argparse.ArgumentParser(description="只读检查四轮版的 sdkconfig，不连接设备")
    ap.add_argument("config",type=Path,nargs="?",default=Path("sdkconfig"))
    args=ap.parse_args()
    if not args.config.is_file():
        ap.error("请先执行 idf.py reconfigure 或传入已生成的 sdkconfig 路径")
    cfg={}
    for line in args.config.read_text(encoding="utf-8").splitlines():
        if line.startswith("CONFIG_") and "=" in line:
            key,val=line.split("=",1)
            cfg[key[7:]]=val.strip('"')
    if "ROVER_DUTY_MIN" not in cfg or "ROVER_DUTY_CAP" not in cfg:
        ap.error("缺少生效的电机配置，请使用 Stage3 生成的 sdkconfig")
    offset,cap=int(cfg["ROVER_DUTY_MIN"]),int(cfg["ROVER_DUTY_CAP"])
    for name in ["IDF_TARGET","ROVER_LAB2","ROVER_ENABLE","ROVER_DUTY_MIN","ROVER_DUTY_CAP",
                 "ROVER_TICKS","ROVER_STOP_MM","ROVER_DOMAIN","MICRO_ROS_AGENT_PORT"]:
        print(f"{name}={cfg.get(name,'n')}")
    issues=[]
    if cfg.get("IDF_TARGET")!="esp32s3" or cfg.get("ROVER_LAB2")!="y":
        issues.append("目标与本车四路接线不符，暂停烧录")
    if not cfg.get("ESP_WIFI_SSID"):
        issues.append("SSID 为空，只运行串口诊断")
    if cfg.get("ROVER_ENABLE")!="y":
        issues.append("车轮 PWM 已禁用。手动核对编码器时请保持此配置")
    if offset==0:
        issues.append("死区补偿为零，请检查旧配置覆盖")
    if offset>=cap:
        issues.append("补偿必须小于 PWM 上限")
    if offset!=512 or cap!=650:
        issues.append("与四轮诊断版的 512/650 不同，请核对台架标定")
    for issue in issues:
        print("•",issue)
    print("仅检查本地配置，烧录版本及硬件状态请核对实机串口。")

if __name__=="__main__":
    main()
