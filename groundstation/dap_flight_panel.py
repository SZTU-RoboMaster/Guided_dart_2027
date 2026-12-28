"""@file dap_flight_panel.py
@brief 地面站的 CMSIS-DAP 完整飞行日志读取与预览页。

探针枚举、SWD 读取和 Flash 日志导出都在后台线程完成；界面只通过队列接收进度，
因此读数时不会冻住实时遥测和其他串口操作。
"""

from __future__ import annotations

import queue
import threading
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

from dap_flight_log import MailboxInfo, decode_flight_log, save_flight_log
from dap_link import DapFlightLogLink, DapLinkError, ProbeDescription, list_dap_probes


class DapFlightLogPanel(ttk.Frame):
    """“DAP 完整日志”页：刷新探针、自动读整段日志、导出 CSV 和预览。"""

    PREVIEW_ROWS = 20
    PREVIEW_COLUMNS = (
        ("index", "序号", 55), ("timestamp_ms", "时间 ms", 85), ("phase", "阶段", 40),
        ("flight_time", "飞行 s", 65), ("speed", "速度 m/s", 70),
        ("p", "p", 65), ("q", "q", 65), ("r", "r", 65),
        ("p_cmd", "p 指令", 65), ("q_cmd", "q 指令", 65), ("r_cmd", "r 指令", 65),
        ("tgo", "tgo", 60), ("cx", "cx", 50), ("cy", "cy", 50),
        ("vision_state", "视觉状态", 65), ("control_flags", "控制标志", 65),
    )

    def __init__(self, parent: tk.Misc, export_dir: str | Path | None = None) -> None:
        super().__init__(parent, padding=12)
        self.export_dir = Path(export_dir) if export_dir else Path(__file__).resolve().parent / "exports"
        self.events: queue.Queue[tuple[str, object]] = queue.Queue()
        self.probes: list[ProbeDescription] = []
        self.link: DapFlightLogLink | None = None
        self.info: MailboxInfo | None = None
        self.worker: threading.Thread | None = None
        self.busy = False
        self._closing = False

        self.probe_var = tk.StringVar(value="")
        self.probe_status_var = tk.StringVar(value="点击“刷新探针”，再连接 CMSIS-DAP。")
        self.info_var = tk.StringVar(value="尚未连接。连接只读 SRAM 邮箱，不会复位或改写目标 Flash。")
        self.read_status_var = tk.StringVar(value="等待连接。")
        self.percent_var = tk.StringVar(value="0%")
        self.progress_var = tk.DoubleVar(value=0.0)
        self.buttons: list[ttk.Button] = []
        self._build()
        self.after(100, self._drain_events)
        self.after(200, self._refresh_probes)

    def _build(self) -> None:
        top = ttk.Frame(self)
        top.pack(fill=tk.X)
        ttk.Label(top, text="DAP 探针").pack(side=tk.LEFT)
        self.probe_combo = ttk.Combobox(top, textvariable=self.probe_var, width=54, state="readonly")
        self.probe_combo.pack(side=tk.LEFT, padx=6)
        self._button(top, "刷新探针", self._refresh_probes)
        self._button(top, "连接", self._connect)
        self._button(top, "断开", self._disconnect)
        ttk.Label(top, textvariable=self.probe_status_var).pack(side=tk.RIGHT)
        ttk.Label(self, textvariable=self.info_var, wraplength=980, justify=tk.LEFT).pack(fill=tk.X, pady=(10, 4))

        controls = ttk.Frame(self)
        controls.pack(fill=tk.X, pady=4)
        self._button(controls, "读取整段日志并导出", self._read_all)
        self._button(controls, "停止记录并提交", self._stop_log)
        self._button(controls, "开始新记录（会覆盖）", self._start_log)
        ttk.Label(controls, textvariable=self.read_status_var).pack(side=tk.LEFT, padx=10)
        ttk.Label(controls, textvariable=self.percent_var).pack(side=tk.RIGHT)

        progress = ttk.Progressbar(self, variable=self.progress_var, maximum=100.0)
        progress.pack(fill=tk.X, pady=(2, 6))
        ttk.Label(self, text=f"导出目录：{self.export_dir}", foreground="#555555").pack(anchor=tk.W)
        ttk.Label(self, text=f"下方只显示前 {self.PREVIEW_ROWS} 条；完整数据在自动导出的 CSV 中。").pack(anchor=tk.W, pady=(4, 2))

        preview = ttk.Frame(self)
        preview.pack(fill=tk.BOTH, expand=True)
        columns = [column[0] for column in self.PREVIEW_COLUMNS]
        self.preview = ttk.Treeview(preview, columns=columns, show="headings", height=14)
        for name, heading, width in self.PREVIEW_COLUMNS:
            self.preview.heading(name, text=heading)
            self.preview.column(name, width=width, anchor=tk.CENTER, stretch=False)
        y_scroll = ttk.Scrollbar(preview, orient=tk.VERTICAL, command=self.preview.yview)
        x_scroll = ttk.Scrollbar(preview, orient=tk.HORIZONTAL, command=self.preview.xview)
        self.preview.configure(yscrollcommand=y_scroll.set, xscrollcommand=x_scroll.set)
        self.preview.grid(row=0, column=0, sticky="nsew")
        y_scroll.grid(row=0, column=1, sticky="ns")
        x_scroll.grid(row=1, column=0, sticky="ew")
        preview.rowconfigure(0, weight=1)
        preview.columnconfigure(0, weight=1)

    def _button(self, parent: tk.Misc, text: str, command) -> ttk.Button:
        """创建按钮并记录，以便后台任务期间统一禁用。"""
        button = ttk.Button(parent, text=text, command=command)
        button.pack(side=tk.LEFT, padx=2)
        self.buttons.append(button)
        return button

    def _refresh_probes(self) -> None:
        self._start("probes", list_dap_probes)

    def _connect(self) -> None:
        index = self.probe_combo.current()
        if index < 0 or index >= len(self.probes):
            self.read_status_var.set("请先刷新探针并选中一个 DAP 探针。")
            return
        probe = self.probes[index]
        if self.link is not None:
            self.link.close()
            self.link = None
            self.info = None

        def work():
            link = DapFlightLogLink(probe.unique_id, probe.description)
            info = link.connect()
            return link, info

        self._start("connect", work)

    def _disconnect(self) -> None:
        if self.busy:
            return
        if self.link is not None:
            self.link.close()
        self.link = None
        self.info = None
        self.info_var.set("已断开。连接只读 SRAM 邮箱，不会复位或改写目标 Flash。")
        self.read_status_var.set("已断开。")

    def _read_all(self) -> None:
        if self.link is None:
            self.read_status_var.set("请先连接 DAP。")
            return
        link, description = self.link, self.link.probe_description
        directory = self.export_dir

        def work():
            # 读取前先刷新日志索引；在记录中或提交中的状态由固件连续维护在邮箱里。
            info = link.refresh()
            if not info.ready:
                raise DapLinkError("日志尚不可读。请先停止记录并等待提交完成；当前：" + info.summary())
            raw, after = link.read_all(
                info, progress=lambda done, total: self.events.put(("progress", (done, total))))
            records = decode_flight_log(raw, after.record_count)
            files = save_flight_log(raw, info, directory, description)
            return after, records, files

        self._start("read", work)

    def _stop_log(self) -> None:
        if self.link is None:
            self.read_status_var.set("请先连接 DAP。")
            return
        link = self.link
        self._start("stop", link.stop_log)

    def _start_log(self) -> None:
        if self.link is None:
            self.read_status_var.set("请先连接 DAP。")
            return
        if not messagebox.askyesno("开始新记录", "将覆盖外挂 Flash 中上一段飞行日志。\n请确认旧日志已经读取并保存，确定开始新记录吗？"):
            return
        link = self.link
        self._start("start", link.start_log)

    def _start(self, kind: str, action) -> None:
        """在后台线程执行一个只通过事件队列回传结果的动作。"""
        if self.busy:
            return
        self.busy = True
        for button in self.buttons:
            button.configure(state=tk.DISABLED)
        if kind == "probes":
            self.probe_status_var.set("正在枚举 DAP 探针…")
        elif kind == "connect":
            self.read_status_var.set("正在连接并扫描 SRAM 邮箱…")
        elif kind == "read":
            self.progress_var.set(0.0)
            self.percent_var.set("0%")
            self.read_status_var.set("正在读取整段日志…")
        elif kind == "stop":
            self.read_status_var.set("正在停止记录并等待提交…")
        elif kind == "start":
            self.read_status_var.set("正在开始新记录…")

        def runner():
            try:
                if kind == "stop" and self.link is not None:
                    result = self.link.stop_log()
                elif kind == "start" and self.link is not None:
                    result = self.link.start_log()
                else:
                    result = action()
            except Exception as exc:  # 把后台线程的硬件/解析错误送回界面线程
                self.events.put(("error", (kind, str(exc))))
            else:
                self.events.put(("done", (kind, result)))

        self.worker = threading.Thread(target=runner, name=f"dap-{kind}", daemon=True)
        self.worker.start()

    def _drain_events(self) -> None:
        """在主线程轮询后台结果，避免任何 Tk 调用跨线程。"""
        if self._closing:
            return
        try:
            while True:
                event, payload = self.events.get_nowait()
                if event == "progress":
                    done, total = payload
                    fraction = 100.0 * done / total if total else 100.0
                    self.progress_var.set(fraction)
                    self.percent_var.set(f"{fraction:.1f}%")
                elif event == "error":
                    kind, message = payload
                    self._finish_busy()
                    if kind == "probes":
                        self.probe_status_var.set(message)
                    else:
                        self.read_status_var.set(message)
                        messagebox.showerror("DAP 飞行日志", message)
                elif event == "done":
                    kind, result = payload
                    self._finish_busy()
                    self._handle_done(kind, result)
        except queue.Empty:
            pass
        if not self._closing:
            self.after(100, self._drain_events)

    def _finish_busy(self) -> None:
        self.busy = False
        for button in self.buttons:
            button.configure(state=tk.NORMAL)

    def _handle_done(self, kind: str, result) -> None:
        if kind == "probes":
            self.probes = list(result)
            labels = [f"{probe.description} [{probe.unique_id}]" for probe in self.probes]
            self.probe_combo.configure(values=labels)
            if labels:
                if self.probe_combo.current() < 0:
                    self.probe_combo.current(0)
                self.probe_status_var.set(f"发现 {len(labels)} 个 CMSIS-DAP 探针。")
            else:
                self.probe_var.set("")
                self.probe_status_var.set("未发现 CMSIS-DAP 探针。请检查 USB、驱动和探针连接。")
        elif kind == "connect":
            self.link, self.info = result
            self._show_info(self.info)
            self.read_status_var.set("已连接。点击“读取整段日志并导出”。")
        elif kind == "stop":
            self.info = result
            self._show_info(result)
            self.read_status_var.set("停止命令已完成；可点击“读取整段日志并导出”。")
        elif kind == "start":
            self.info = result
            self._show_info(result)
            self.read_status_var.set("已开始记录。飞行记录结束后先停止并等待提交。")
        elif kind == "read":
            info, records, files = result
            self.info = info
            self._show_info(info)
            self._show_records(records)
            self.progress_var.set(100.0)
            self.percent_var.set("100%")
            self.read_status_var.set(f"已读取 {len(records)} 条记录，保存至 {files['csv']}")
            messagebox.showinfo("读取完成", f"已读取并保存 {len(records)} 条记录。\n\nCSV:\n{files['csv']}\n\n原始 BIN:\n{files['raw']}")

    def _show_info(self, info: MailboxInfo) -> None:
        self.info_var.set(
            "邮箱: 0x{:08X}；窗口: 0x{:08X} / {} 字节；{}".format(
                self.link.mailbox_address if self.link else 0,
                info.window_address, info.window_bytes, info.summary()))

    def _show_records(self, records) -> None:
        self.preview.delete(*self.preview.get_children())
        for index, sample in enumerate(records[:self.PREVIEW_ROWS]):
            row = [index] + [getattr(sample, column[0], None) for column in self.PREVIEW_COLUMNS[1:]]
            self.preview.insert("", tk.END, values=[self._format_cell(value) for value in row])

    @staticmethod
    def _format_cell(value) -> str:
        if value is None:
            return "-"
        if isinstance(value, float):
            return f"{value:.3f}"
        return str(value)

    def destroy(self) -> None:
        self._closing = True
        if self.link is not None:
            self.link.close()
            self.link = None
        super().destroy()
