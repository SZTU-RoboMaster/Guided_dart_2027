"""@file dap_link.py
@brief 用 CMSIS-DAP 探针经 SWD 直接读写固件 SRAM 邮箱和完整飞行日志。

只使用 pyOCD 的通用 Cortex-M AHB 内存访问能力，不擦写固件；日志保存在外挂
Flash，记录中的 CRC16 在主机端再次校验。
"""

from __future__ import annotations

import struct
import threading
import time
from dataclasses import dataclass
from typing import Callable

from dap_flight_log import (
    CMD_CLEAR, CMD_READ, CMD_REFRESH, CMD_START, CMD_STOP, MAILBOX_ABI_VERSION,
    MAILBOX_BYTES, MAILBOX_MAGIC, STATUS_NAMES,
    WINDOW_BYTES, MailboxInfo,
)


class DapLinkError(RuntimeError):
    """DAP 操作失败时向界面提供的可读错误。"""


@dataclass(frozen=True)
class ProbeDescription:
    """一个可连接 CMSIS-DAP 探针的标识。"""

    unique_id: str
    description: str


def list_dap_probes() -> list[ProbeDescription]:
    """枚举当前可见的 CMSIS-DAP 探针。"""
    try:
        from pyocd.core.helpers import ConnectHelper
    except ImportError as exc:
        raise DapLinkError("缺少 pyocd，请先安装 groundstation/requirements.txt 中的依赖") from exc
    try:
        probes = ConnectHelper.get_all_connected_probes(blocking=False, print_wait_message=False)
    except Exception as exc:
        raise DapLinkError(f"枚举 CMSIS-DAP 探针失败：{exc}") from exc
    result: list[ProbeDescription] = []
    for probe in probes:
        parts = [value for value in (getattr(probe, "vendor_name", ""), getattr(probe, "product_name", "")) if value]
        description = getattr(probe, "description", "") or " / ".join(map(str, parts)) or "CMSIS-DAP"
        result.append(ProbeDescription(str(probe.unique_id), str(description)))
    return result


class DapFlightLogLink:
    """连接一个探针，完成邮箱发现、命令握手和整段日志读取。"""

    SRAM_START = 0x20000000
    SRAM_END = 0x20008000
    SCAN_CHUNK = 1024

    def __init__(self, unique_id: str | None = None, probe_description: str = "") -> None:
        self.unique_id = unique_id
        self.probe_description = probe_description
        self.session = None
        self.target = None
        self.mailbox_address: int | None = None
        self.last_info: MailboxInfo | None = None

    def connect(self) -> MailboxInfo:
        """以 attach 模式连接并扫描日志邮箱；只读 SRAM，不复位或改写目标。"""
        if self.target is not None:
            return self._read_mailbox()
        try:
            from pyocd.core.helpers import ConnectHelper
        except ImportError as exc:
            raise DapLinkError("缺少 pyocd，无法连接 DAP") from exc
        session = None
        try:
            # STM32G431 不依赖需要额外安装的 CMSIS Pack；本项目只需要 AHB SRAM 读取。
            session = ConnectHelper.session_with_chosen_probe(
                blocking=False, unique_id=self.unique_id,
                options={"connect_mode": "attach", "frequency": 1_000_000},
                target_override="cortex_m",
            )
            if session is None:
                raise DapLinkError("没有找到可用的 CMSIS-DAP 探针或目标芯片")
            session.open()
            target = session.target
            if target is None:
                raise DapLinkError("探针已连接，但未识别到 Cortex-M 目标")
            self.session = session
            self.target = target
            self.unique_id = str(getattr(session.probe, "unique_id", self.unique_id) or "")
            if not self.probe_description:
                self.probe_description = str(getattr(session.probe, "description", "") or "CMSIS-DAP")
            info = self._scan_mailbox()
            self.last_info = info
            return info
        except Exception as exc:
            if self.session is None and session is not None:
                try:
                    session.close()
                except Exception:
                    pass
            self.session = None
            self.target = None
            self.mailbox_address = None
            if isinstance(exc, DapLinkError):
                raise
            raise DapLinkError(f"连接 DAP 或扫描邮箱失败：{exc}") from exc

    def close(self) -> None:
        """释放探针；忽略目标已经断开时的二次错误。"""
        session, self.session, self.target = self.session, None, None
        self.mailbox_address = None
        if session is not None:
            try:
                session.close()
            except Exception:
                pass

    def __enter__(self) -> "DapFlightLogLink":
        self.connect()
        return self

    def __exit__(self, *_args) -> None:
        self.close()

    def _read_memory(self, address: int, length: int) -> bytes:
        """读取连续字节并统一转换为 bytes 异常类型。"""
        if not (self.SRAM_START <= address and address + length <= self.SRAM_END):
            raise DapLinkError(f"拒绝读取 SRAM 之外的地址 0x{address:08X}（{length} 字节）")
        try:
            return bytes(self.target.read_memory_block8(address, length))
        except Exception as exc:
            raise DapLinkError(f"SWD 读取 0x{address:08X}（{length} 字节）失败：{exc}") from exc

    def _write_words(self, address: int, values: list[int]) -> None:
        """写入连续小端 32 位字；内存访问异常转换为中文错误。"""
        try:
            self.target.write_memory_block32(address, values)
        except Exception as exc:
            raise DapLinkError(f"SWD 写入 0x{address:08X} 失败：{exc}") from exc

    def _scan_mailbox(self) -> MailboxInfo:
        """以 4 字节步长扫描 SRAM，并用魔数、ABI 和窗口范围排除普通数据。"""
        for start in range(self.SRAM_START, self.SRAM_END, self.SCAN_CHUNK):
            length = min(self.SCAN_CHUNK, self.SRAM_END - start)
            chunk = self._read_memory(start, length)
            for offset in range(0, len(chunk) - 3, 4):
                if struct.unpack_from("<I", chunk, offset)[0] != MAILBOX_MAGIC:
                    continue
                address = start + offset
                raw = chunk[offset:offset + MAILBOX_BYTES]
                if len(raw) < MAILBOX_BYTES:
                    raw = self._read_memory(address, MAILBOX_BYTES)
                try:
                    info = MailboxInfo.from_bytes(raw)
                except ValueError:
                    continue
                if not info.window_valid:
                    continue
                self.mailbox_address = address
                return info
        raise DapLinkError("在 0x20000000–0x20008000 中没有找到有效的 DAP 飞行日志邮箱；请确认固件包含日志通道且已运行")

    def _read_mailbox(self) -> MailboxInfo:
        """读取当前邮箱并刷新协议版本和窗口约束。"""
        if self.mailbox_address is None:
            raise DapLinkError("DAP 尚未连接")
        raw = self._read_memory(self.mailbox_address, MAILBOX_BYTES)
        try:
            info = MailboxInfo.from_bytes(raw)
        except ValueError as exc:
            raise DapLinkError(f"邮箱内容校验失败：{exc}") from exc
        if not info.window_valid:
            raise DapLinkError("邮箱报告的数据窗口不在固件 SRAM 范围内")
        self.last_info = info
        return info

    def info(self) -> MailboxInfo:
        """读取邮箱快照（不主动停下目标、不发起新命令）。"""
        return self._read_mailbox()

    def _command(self, command: int, argument0: int = 0, argument1: int = 0,
                 timeout_s: float = 2.0) -> MailboxInfo:
        """以递增序号写入邮箱，等待固件处理到同一 ack_sequence。"""
        if self.mailbox_address is None:
            raise DapLinkError("DAP 尚未连接")
        before = self._read_mailbox()
        sequence = before.request_sequence + 1
        if sequence == 0 or sequence > 0xFFFFFFFF:
            sequence = 1
        if sequence == 1 and before.request_sequence >= 0xFFFFFFFF:
            # 实际飞行日志不会跑 40 亿条命令；仍避免新序号等于旧序号。
            sequence = 2
        # command..request_sequence 四个字段连续写入，request 最后落地以免旧参数触发新命令。
        self._write_words(self.mailbox_address + 48, [command, argument0, argument1, sequence])
        deadline = time.monotonic() + timeout_s
        while True:
            info = self._read_mailbox()
            if info.ack_sequence == sequence:
                break
            if time.monotonic() >= deadline:
                raise DapLinkError(f"固件未在 {timeout_s:.1f} 秒内响应 DAP 命令 {command}（期望序号 {sequence}，当前 ack={info.ack_sequence}）")
            time.sleep(0.01)
        if info.status != 0:
            raise DapLinkError(f"固件执行 DAP 命令 {command} 失败：{STATUS_NAMES.get(info.status, info.status)}（{info.status}）")
        return info

    def refresh(self) -> MailboxInfo:
        """请求固件刷新日志索引，返回新快照。"""
        return self._command(CMD_REFRESH, timeout_s=2.0)

    def start_log(self) -> MailboxInfo:
        """在固件侧开始一次新的完整日志；会覆盖旧日志区域。"""
        info = self._command(CMD_START, timeout_s=5.0)
        return self._refresh_until(lambda value: value.state == 1, timeout_s=2.0)

    def stop_log(self) -> MailboxInfo:
        """停止记录并等待最后一批写入 Flash 完整提交。"""
        self._command(CMD_STOP, timeout_s=5.0)
        return self._refresh_until(lambda value: value.state in (0, 2, 3), timeout_s=15.0)

    def clear_log(self, progress: Callable[[int, int], None] | None = None,
                  timeout_s: float = 600.0) -> MailboxInfo:
        """清空整个外挂 Flash 日志区，并在清空期间回报扇区进度。"""
        info = self._command(CMD_CLEAR, timeout_s=2.0)
        total_sectors = max(1, info.flash_region_bytes // 4096)
        if progress is not None:
            progress(0, total_sectors)
        deadline = time.monotonic() + timeout_s
        while True:
            info = self._read_mailbox()
            if progress is not None:
                progress(min(info.value, total_sectors), total_sectors)
            if info.state == 3:
                raise DapLinkError("固件清空外挂 Flash 日志区失败（状态=3）")
            if info.state != 5:
                if info.state != 0 or info.record_count != 0:
                    raise DapLinkError(f"清空结束后的状态异常：{info.summary()}")
                if progress is not None:
                    progress(total_sectors, total_sectors)
                return info
            if time.monotonic() >= deadline:
                raise DapLinkError(
                    f"等待外挂 Flash 清空超时（{timeout_s:.0f} 秒），当前 {info.summary()}")
            time.sleep(0.05)

    def _refresh_until(self, predicate: Callable[[MailboxInfo], bool], timeout_s: float) -> MailboxInfo:
        """轮询邮箱直到满足异步提交条件。"""
        deadline = time.monotonic() + timeout_s
        while True:
            info = self._read_mailbox()
            if predicate(info):
                return info
            if time.monotonic() >= deadline:
                raise DapLinkError(f"等待日志状态超时，当前状态 {info.state}")
            time.sleep(0.02)

    def read_range(self, info: MailboxInfo, offset: int, length: int) -> bytes:
        """读取指定偏移的一段日志；窗口大小由固件固定为 2048 字节。"""
        if length < 1 or length > info.window_bytes or offset < 0 or offset + length > info.data_bytes:
            raise DapLinkError(f"读取范围越界：offset={offset}, length={length}, data_bytes={info.data_bytes}")
        response = self._command(CMD_READ, offset, length, timeout_s=3.0)
        if response.value != length:
            raise DapLinkError(f"固件报告读取 {response.value} 字节，期望 {length} 字节")
        data = self._read_memory(response.window_address, length)
        if len(data) != length:
            raise DapLinkError("窗口返回的字节数与请求不一致")
        return data

    def read_all(self, info: MailboxInfo | None = None,
                 progress: Callable[[int, int], None] | None = None,
                 cancel_event: threading.Event | None = None) -> tuple[bytes, MailboxInfo]:
        """按 2048 字节窗口读完整段日志；返回原始记录和一开始读取的邮箱。"""
        info = info or self._read_mailbox()
        if not info.ready:
            raise DapLinkError("日志尚不可读。请先在设备上停止记录并等待提交完成；当前：" + info.summary())
        total = info.data_bytes
        output = bytearray()
        offset = 0
        while offset < total:
            if cancel_event is not None and cancel_event.is_set():
                raise DapLinkError("已取消读取")
            length = min(info.window_bytes, total - offset)
            output.extend(self.read_range(info, offset, length))
            offset += length
            if progress is not None:
                progress(offset, total)
        if len(output) != total:
            raise DapLinkError(f"日志长度不符：收到 {len(output)} 字节，期望 {total} 字节")
        if len(output) % info.record_size:
            raise DapLinkError(f"日志字节数不是 {info.record_size} 字节的整数倍")
        # 读取过程中若固件重启或重新记录，generation/data_bytes 会变化。
        after = self._read_mailbox()
        if (after.generation != info.generation or after.data_bytes != info.data_bytes
                or after.record_size != info.record_size):
            raise DapLinkError("读取期间日志代次或长度发生变化，请重新连接并再次读取")
        return bytes(output), after
