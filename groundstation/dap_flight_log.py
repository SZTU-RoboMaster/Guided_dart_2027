"""@file dap_flight_log.py
@brief DAP 飞行日志的邮箱布局、下载文件和 CSV 导出辅助函数。
@details 这些函数不访问硬件，便于用合成邮箱和日志记录做自动化测试。
"""

from __future__ import annotations

import csv
import json
import struct
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from protocol import Telemetry, decode_imu_log_records

MAILBOX_MAGIC = 0x47444C31
MAILBOX_ABI_VERSION = 1
MAILBOX_BYTES = 96
WINDOW_BYTES = 2048
FLIGHT_LOG_RECORD_SIZE = 128
# 外挂 Flash 中可能保留旧固件写入的 32/64 字节日志；新记录仍使用 128 字节。
FLIGHT_LOG_RECORD_SIZES = (32, 64, 128)

CMD_READ = 1
CMD_START = 2
CMD_STOP = 3
CMD_REFRESH = 4
CMD_CLEAR = 5

STATUS_NAMES = {
    0: "成功",
    1: "不支持的命令",
    2: "参数错误",
    3: "正在处理",
    4: "读取 Flash 失败",
    5: "启动记录失败",
    6: "停止记录失败",
    7: "清空日志区失败",
}

STATE_NAMES = {
    0: "空闲",
    1: "记录中",
    2: "已完整提交，可读取",
    3: "记录错误",
    4: "正在提交最后一批",
    5: "正在清空日志区",
}


def _aligned_u32(raw: bytes, offset: int = 0) -> tuple[int, ...]:
    """按小端无符号整数解包邮箱字段。"""
    return struct.unpack_from("<24I", raw, offset)


@dataclass(frozen=True)
class MailboxInfo:
    """固件投放盒（及日志索引）的只读快照。"""

    raw: bytes
    magic: int
    abi_version: int
    mailbox_bytes: int
    window_address: int
    window_bytes: int
    record_size: int
    capacity_records: int
    state: int
    record_count: int
    data_bytes: int
    sample_rate_hz: int
    generation: int
    command: int
    argument0: int
    argument1: int
    request_sequence: int
    ack_sequence: int
    status: int
    value: int
    log_base_address: int
    flash_region_bytes: int

    @classmethod
    def from_bytes(cls, raw: bytes) -> "MailboxInfo":
        """解析并验证 96 字节邮箱，供扫描 SRAM 时快速排除普通数据。"""
        if len(raw) < MAILBOX_BYTES:
            raise ValueError("DAP 邮箱不足 96 字节")
        words = _aligned_u32(raw)
        if words[0] != MAILBOX_MAGIC:
            raise ValueError("DAP 邮箱魔数不匹配")
        if words[1] != MAILBOX_ABI_VERSION or words[2] < MAILBOX_BYTES:
            raise ValueError("DAP 邮箱 ABI 版本或长度不匹配")
        if words[4] < 128 or words[5] not in FLIGHT_LOG_RECORD_SIZES:
            raise ValueError("DAP 邮箱窗口或记录长度不匹配当前协议")
        return cls(bytes(raw[:MAILBOX_BYTES]), *words[:21])

    @property
    def window_valid(self) -> bool:
        """窗口地址和大小必须位于固件 SRAM 上半部。"""
        return (0x20000000 <= self.window_address < 0x20008000
                and 128 <= self.window_bytes <= WINDOW_BYTES
                and self.window_address + self.window_bytes <= 0x20008000)

    @property
    def ready(self) -> bool:
        """日志已从记录态完整提交，记录长度与字节数相互一致。"""
        return (self.state == 2 and self.record_size in FLIGHT_LOG_RECORD_SIZES
                and self.data_bytes == self.record_count * self.record_size
                and self.record_count > 0 and self.window_valid)

    @property
    def duration_s(self) -> float:
        """按 200 Hz 记录频率计算日志时长。"""
        return self.record_count / self.sample_rate_hz if self.sample_rate_hz else 0.0

    def summary(self) -> str:
        """返回界面用的一行中文状态。"""
        return (
            f"状态={STATE_NAMES.get(self.state, self.state)}；"
            f"代次={self.generation}；记录={self.record_count} 条"
            f"（{self.data_bytes} 字节，{self.duration_s:.1f} s）；"
            f"采样={self.sample_rate_hz} Hz；记录长度={self.record_size} 字节；"
            f"窗口=0x{self.window_address:08X} / {self.window_bytes} 字节"
        )

    def as_dict(self) -> dict[str, Any]:
        """生成 JSON 元数据中的邮箱字段（不含原始字节）。"""
        names = (
            "magic", "abi_version", "mailbox_bytes", "window_address", "window_bytes",
            "record_size", "capacity_records", "state", "record_count", "data_bytes",
            "sample_rate_hz", "generation", "command", "argument0", "argument1",
            "request_sequence", "ack_sequence", "status", "value",
            "log_base_address", "flash_region_bytes",
        )
        return {name: getattr(self, name) for name in names}


def decode_flight_log(raw: bytes, record_count: int | None = None,
                      record_size: int = FLIGHT_LOG_RECORD_SIZE) -> list[Telemetry]:
    """解码完整的 32/64/128 字节日志，记录数量不完整或 CRC 错误时报错。"""
    if record_size not in FLIGHT_LOG_RECORD_SIZES:
        raise ValueError("不支持的日志记录长度")
    if not raw or len(raw) % record_size:
        raise ValueError(f"日志数据为空或长度不是 {record_size} 字节的整数倍")
    if record_count is not None and len(raw) != record_count * record_size:
        raise ValueError("日志字节数与邮箱的记录数量不一致")
    records = decode_imu_log_records(bytes(raw), record_size)
    if len(records) != len(raw) // record_size:
        raise ValueError("日志中存在 CRC16 校验失败的记录，已拒绝导出")
    return records


def save_flight_log(raw: bytes, info: MailboxInfo, directory: str | Path,
                    probe_description: str = "") -> dict[str, str]:
    """把原始记录、解析 CSV 和元数据写入默认导出目录。"""
    records = decode_flight_log(raw, info.record_count, info.record_size)
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = directory / f"dap_flight_g{info.generation}_{stamp}"
    raw_path, csv_path, metadata_path = base.with_suffix(".bin"), base.with_suffix(".csv"), base.with_suffix(".json")
    raw_path.write_bytes(raw)
    fields = tuple(Telemetry.__dataclass_fields__)
    with csv_path.open("w", newline="", encoding="utf-8-sig") as output:
        writer = csv.writer(output)
        writer.writerow(fields)
        writer.writerows(tuple(getattr(sample, key) for key in fields) for sample in records)
    metadata = {
        "format": "GUIDED_DART_DAP_FLIGHT_LOG_V1",
        "captured_at_utc": datetime.now(timezone.utc).isoformat(),
        "probe_description": probe_description,
        "mailbox": info.as_dict(),
        "decoded_records": len(records),
        "first_timestamp_ms": records[0].timestamp_ms,
        "last_timestamp_ms": records[-1].timestamp_ms,
        "files": {"raw": raw_path.name, "csv": csv_path.name},
    }
    metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    return {"raw": str(raw_path), "csv": str(csv_path), "metadata": str(metadata_path)}
