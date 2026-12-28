"""@file guided_dart_tool.py
@brief Guided Dart 固件镜像校验及 LoRa 模块维护工具。
@details 校验普通 Flash 烧录的 App BIN 的向量表和容量，并提供 LoRa 模块配置与探测。
@author Guided Dart 项目维护者
@date 2026-10-07
@version 1.1
"""

from __future__ import annotations

import argparse
import sys
import struct
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lora_profiles import (DEFAULT_AIR_RATE, DEFAULT_CHANNEL, DEFAULT_CONFIG_BAUD,
                           DEFAULT_DATA_BAUD, Ewm220Config, ewm220_read_all,
                           ewm220_write_all)

APP_FLASH_ADDRESS = 0x08000000
APP_MAX_SIZE = 128 * 1024


def validate_app(app: bytes) -> None:
    """检查普通 App BIN 的长度、栈顶和复位向量是否位于内部 Flash。"""
    if not 8 <= len(app) <= APP_MAX_SIZE:
        raise ValueError("App BIN 必须包含向量表且不超过 128KB")
    stack, reset = struct.unpack_from("<II", app, 0)
    if not 0x20000000 <= stack <= 0x20008000 or stack % 8:
        raise ValueError("App 初始栈地址错误")
    if not APP_FLASH_ADDRESS <= (reset & ~1) < APP_FLASH_ADDRESS + APP_MAX_SIZE:
        raise ValueError("App 复位入口不在内部 Flash")
    print(f"固件有效：大小={len(app)} 字节，复位入口=0x{reset & ~1:08X}")


def _open_serial(port_name: str, baud: int):
    try:
        import serial
    except ImportError as exc:
        raise RuntimeError("缺少 pyserial，请安装 groundstation/requirements.txt") from exc

    return serial.Serial(port_name, baud, timeout=1.0)


def configure_ewm32(port_name: str, air_rate: int, local_baud: int, address: int, channel: int) -> None:
    if not 0 <= address <= 65535:
        raise ValueError("EWM32 地址必须为 0~65535")
    if not 0 <= channel <= 69:
        raise ValueError("EWM32 信道必须为 0~69")
    commands = [
        "AT+UART=7,0",
        f"AT+ADDR={address}",
        f"AT+CHANNEL={channel}",
        f"AT+RATE={air_rate}",
        "AT+TRANS=0",
        "AT+FEC=1",
        "AT+POWER=0",
    ]
    with _open_serial(port_name, local_baud) as port:
        for command in commands:
            port.write((command + "\r\n").encode("ascii"))
            time.sleep(0.15)
            response = port.read_all().decode("ascii", errors="replace").strip()
            print(f"{command} -> {response or '(无响应)'}")
    print(f"配置完成：当前配置串口 {local_baud}，退出配置模式并重新上电后，数据 UART 使用 {DEFAULT_DATA_BAUD} 8N1。")


def configure_ewm220(port_name: str, air_rate: int, uart_baud: int, channel: int) -> None:
    config = Ewm220Config(air_rate=air_rate, uart_baud=uart_baud, channel=channel)
    with _open_serial(port_name, DEFAULT_CONFIG_BAUD) as port:
        port.reset_input_buffer()
        port.write(ewm220_write_all(config))
        port.flush()
        time.sleep(0.25)
        response = port.read(32)
    print(f"EWM220 写入：{response.hex(' ') or '(无响应)'}")
    if response and response[:3] != b"\xC1\x00\x09":
        raise RuntimeError("EWM220 未返回 C1 参数确认帧")
    print(f"配置完成：信道={channel}，空口={air_rate}，模块数据 UART={uart_baud}；恢复 M0=M1=0 后重新上电")


def probe_lora(port_name: str, local_baud: int, profile: str) -> None:
    """读取 EWM32M 的型号和保存参数；模块必须处于 M0=M1=1。"""
    try:
        import serial
    except ImportError as exc:
        raise RuntimeError("缺少 pyserial，请安装 groundstation/requirements.txt") from exc

    baud = DEFAULT_CONFIG_BAUD if profile == "ewm220" else local_baud
    with _open_serial(port_name, baud) as port:
        commands = (("parameters", ewm220_read_all()),) if profile == "ewm220" else (
            ("model", b"\xC3\xC3\xC3"), ("parameters", b"\xC1\xC1\xC1"))
        for name, command in commands:
            port.reset_input_buffer()
            port.write(command)
            port.flush()
            time.sleep(0.25)
            response = port.read(64)
            print(f"{name}: {response.hex(' ') or '(无响应；请确认 M0=M1=1、波特率和接线)'}")
            if profile == "ewm220" and response:
                config = Ewm220Config.from_response(response)
                print(f"EWM220: UART={config.uart_baud}，空口编号={config.air_rate}，信道={config.channel}，透明={config.transparent}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Guided Dart 工具链")
    sub = parser.add_subparsers(dest="command", required=True)

    verify_app = sub.add_parser("verify-app", help="校验普通烧录的 App BIN")
    verify_app.add_argument("image", type=Path)

    lora = sub.add_parser("configure-lora", help="配置电脑端 LoRa 模块")
    lora.add_argument("port")
    lora.add_argument("--profile", choices=("ewm32", "ewm220"), default="ewm32",
                      help="模块协议；电脑端 EWM32M 用 ewm32，主控端 EWM220M 用 ewm220")
    lora.add_argument("--air-rate", type=int, default=DEFAULT_AIR_RATE, choices=tuple(range(8)),
                      help="空口速率编号；默认 5（19.2 kbps），必须与主控端一致")
    lora.add_argument("--local-baud", type=int, default=DEFAULT_CONFIG_BAUD,
                      choices=(1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200),
                      help="配置模式 UART 波特率；按手册默认 9600")
    lora.add_argument("--uart-baud", type=int, default=DEFAULT_DATA_BAUD,
                      choices=tuple((1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200)),
                      help="EWM220 退出配置模式后的数据 UART 波特率")
    lora.add_argument("--channel", type=int, default=DEFAULT_CHANNEL,
                      help="信道；EWM220 为 0~83，EWM32-433 为 0~31；23 对应 433 MHz")
    lora.add_argument("--address", type=int, default=0,
                      help="EWM32 通信地址，默认 0")
    probe = sub.add_parser("probe-lora", help="读取 EWM32M 型号和保存参数")
    probe.add_argument("port")
    probe.add_argument("--profile", choices=("ewm32", "ewm220"), default="ewm32")
    probe.add_argument("--local-baud", type=int, default=DEFAULT_CONFIG_BAUD,
                       choices=(1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200),
                       help="配置模式 UART 波特率，手册默认 9600")
    return parser


def main() -> None:
    args = build_parser().parse_args()
    if args.command == "verify-app":
        validate_app(args.image.read_bytes())
    elif args.command == "configure-lora":
        if args.profile == "ewm220":
            configure_ewm220(args.port, args.air_rate, args.uart_baud, args.channel)
        else:
            configure_ewm32(args.port, args.air_rate, args.local_baud, args.address, args.channel)
    else:
        probe_lora(args.port, args.local_baud, args.profile)


if __name__ == "__main__":
    main()
