#!/usr/bin/env python3
"""RoboMaster 哨兵雷达仿真 —— 图形启动控制台 (圆角卡片风格).

用法:
    python3 start_sim_gui.py

底层启动命令复用 start_sim.py 的配置, 仅负责界面与进程管理.
"""

import os
import signal
import subprocess
import sys
from pathlib import Path

from PyQt5.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QColor
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QPushButton, QLineEdit, QTextEdit,
    QFileDialog, QFrame, QMessageBox, QSizePolicy, QGraphicsDropShadowEffect,
)

import start_sim as core


STYLE = """
QWidget#central { background: #eef2f7; }
QLabel#title { font-size: 22px; font-weight: 700; color: #0f172a; }
QLabel#sub { font-size: 12px; color: #64748b; }
QLabel#section { font-size: 13px; font-weight: 600; color: #475569; }
QFrame#card { background: #ffffff; border-radius: 18px; }

QPushButton { border: none; border-radius: 12px; padding: 9px 16px; font-size: 14px; }
QPushButton#start { background: #10b981; color: #ffffff; font-weight: 700; }
QPushButton#start:hover { background: #059669; }
QPushButton#start:disabled { background: #a7f3d0; color: #ffffff; }
QPushButton#stop { background: #ef4444; color: #ffffff; font-weight: 700; }
QPushButton#stop:hover { background: #dc2626; }
QPushButton#stop:disabled { background: #fecaca; color: #ffffff; }
QPushButton#browse { background: #e2e8f0; color: #334155; border-radius: 10px; padding: 7px 12px; }
QPushButton#browse:hover { background: #cbd5e1; }
QPushButton#clear { background: transparent; color: #64748b; font-size: 12px; padding: 4px 8px; }
QPushButton#clear:hover { color: #0f172a; }
QPushButton#cruise { background: #0ea5e9; color: #ffffff; font-weight: 600; }
QPushButton#cruise:hover { background: #0284c7; }
QPushButton#cruise[active="true"] { background: #f59e0b; color: #ffffff; }
QPushButton#cruise[active="true"]:hover { background: #d97706; }

QPushButton.mode {
    background: #ffffff; color: #334155; text-align: left;
    border: 2px solid #e2e8f0; border-radius: 14px; padding: 12px 14px; font-size: 14px;
}
QPushButton.mode:hover { border-color: #93c5fd; background: #f8fbff; }
QPushButton.mode:checked {
    background: #e0f2fe; border-color: #0284c7; color: #0369a1; font-weight: 700;
}
QPushButton.mode:disabled { color: #94a3b8; background: #f8fafc; border-color: #e2e8f0; }

QLineEdit {
    background: #f8fafc; border: 1px solid #e2e8f0; border-radius: 10px;
    padding: 8px 10px; font-size: 13px; color: #1e293b;
}
QLineEdit:focus { border-color: #38bdf8; background: #ffffff; }
QLineEdit:disabled { background: #f1f5f9; color: #94a3b8; }

QTextEdit#log {
    background: #0f172a; color: #cbd5e1; border-radius: 12px;
    font-family: "JetBrains Mono", "DejaVu Sans Mono", monospace; font-size: 12px;
    padding: 8px;
}
"""


class OutputThread(QThread):
    """把子进程的合并输出逐行送到界面, 避免阻塞主线程."""

    line = pyqtSignal(str)

    def __init__(self, pipe):
        super().__init__()
        self.pipe = pipe

    def run(self):
        try:
            for raw in self.pipe:
                self.line.emit(raw.rstrip("\n"))
        except Exception:
            pass


class ModeCard(QFrame):
    """可点击选中的圆角模式卡片 (标题 + 灰色说明)."""

    clicked = pyqtSignal(object)

    def __init__(self, key, title, tip):
        super().__init__()
        self.key = key
        self._selected = False
        self.setCursor(Qt.PointingHandCursor)
        self.setMinimumHeight(66)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 10, 14, 10)
        lay.setSpacing(3)
        self.title_lbl = QLabel(title)
        self.tip_lbl = QLabel(tip)
        self.title_lbl.setObjectName("card_title")
        self.tip_lbl.setObjectName("card_tip")
        lay.addWidget(self.title_lbl)
        lay.addWidget(self.tip_lbl)
        self._refresh()

    def setSelected(self, value):
        self._selected = value
        self._refresh()

    def isSelected(self):
        return self._selected

    def _refresh(self):
        if not self.isEnabled():
            bg, border, title, tip = "#f8fafc", "#e2e8f0", "#94a3b8", "#cbd5e1"
        elif self._selected:
            bg, border, title, tip = "#e0f2fe", "#0284c7", "#0369a1", "#0284c7"
        else:
            bg, border, title, tip = "#ffffff", "#e2e8f0", "#334155", "#94a3b8"
        self.setStyleSheet(
            f"ModeCard {{ background: {bg}; border: 2px solid {border}; border-radius: 14px; }} "
            f"QLabel#card_title {{ font-size: 15px; font-weight: 700; color: {title}; "
            f"background: transparent; }} "
            f"QLabel#card_tip {{ font-size: 12px; color: {tip}; background: transparent; }}"
        )

    def mousePressEvent(self, event):
        if self.isEnabled():
            self.clicked.emit(self)
        super().mousePressEvent(event)


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("哨兵仿真控制台")
        self.resize(780, 760)
        self.procs = []
        self.threads = []
        self.running = False
        self.cruise_proc = None
        self._build_ui()
        self._apply_style()
        self._center()

        self.monitor = QTimer(self)
        self.monitor.timeout.connect(self._check_procs)
        self.monitor.start(1000)

    def _build_ui(self):
        central = QWidget()
        central.setObjectName("central")
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(22, 18, 22, 18)
        root.setSpacing(14)

        # 标题
        title = QLabel("RoboMaster 哨兵雷达仿真")
        title.setObjectName("title")
        sub = QLabel("选择模式后点击启动 · 所有节点统一启停")
        sub.setObjectName("sub")
        root.addWidget(title)
        root.addWidget(sub)

        # 模式卡片
        mode_card = QFrame()
        mode_card.setObjectName("card")
        self._shadow(mode_card)
        mc = QVBoxLayout(mode_card)
        mc.setContentsMargins(18, 16, 18, 16)
        mc.setSpacing(12)
        sec = QLabel("运行模式")
        sec.setObjectName("section")
        mc.addWidget(sec)

        self.mode_cards = []
        grid = QGridLayout()
        grid.setSpacing(10)
        modes = [
            ("sim", "纯仿真", "只启动 Gazebo"),
            ("slam", "SLAM 建图", "点云转 Scan + 建图"),
            ("nav", "Nav2 导航", "加载地图自动导航"),
            ("save", "保存地图", "保存当前 SLAM 地图"),
        ]
        for i, (key, label, tip) in enumerate(modes):
            card = ModeCard(key, label, tip)
            card.clicked.connect(self._select_mode)
            self.mode_cards.append(card)
            grid.addWidget(card, i // 2, i % 2)
        self.mode_cards[0].setSelected(True)
        mc.addLayout(grid)
        root.addWidget(mode_card)

        # 参数卡片
        param_card = QFrame()
        param_card.setObjectName("card")
        self._shadow(param_card)
        pc = QVBoxLayout(param_card)
        pc.setContentsMargins(18, 16, 18, 16)
        pc.setSpacing(10)
        psec = QLabel("模式参数")
        psec.setObjectName("section")
        pc.addWidget(psec)

        row1 = QHBoxLayout()
        row1.addWidget(QLabel("地图路径"))
        self.map_path = QLineEdit(str(core.MAPS / "sentry_map.yaml"))
        browse = QPushButton("浏览…")
        browse.setObjectName("browse")
        browse.clicked.connect(self._pick_map)
        row1.addWidget(self.map_path, 1)
        row1.addWidget(browse)
        pc.addLayout(row1)

        row2 = QHBoxLayout()
        row2.addWidget(QLabel("地图名称"))
        self.map_name = QLineEdit("sentry_map")
        row2.addWidget(self.map_name, 1)
        pc.addLayout(row2)
        root.addWidget(param_card)

        # 启停按钮
        btn_row = QHBoxLayout()
        btn_row.setSpacing(12)
        self.start_btn = QPushButton("▶  启动")
        self.start_btn.setObjectName("start")
        self.start_btn.setMinimumHeight(48)
        self.start_btn.clicked.connect(self.start)
        self.stop_btn = QPushButton("■  停止")
        self.stop_btn.setObjectName("stop")
        self.stop_btn.setMinimumHeight(48)
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self.stop)
        btn_row.addWidget(self.start_btn, 2)
        btn_row.addWidget(self.stop_btn, 1)
        root.addLayout(btn_row)

        # 巡航按钮
        self.cruise_btn = QPushButton("▶  开始巡航（让哨兵动起来建图）")
        self.cruise_btn.setObjectName("cruise")
        self.cruise_btn.setMinimumHeight(40)
        self.cruise_btn.clicked.connect(self.toggle_cruise)
        root.addWidget(self.cruise_btn)

        # 日志卡片
        log_card = QFrame()
        log_card.setObjectName("card")
        self._shadow(log_card)
        lc = QVBoxLayout(log_card)
        lc.setContentsMargins(16, 14, 16, 14)
        lc.setSpacing(8)
        lhead = QHBoxLayout()
        lsec = QLabel("运行日志")
        lsec.setObjectName("section")
        clear = QPushButton("清空")
        clear.setObjectName("clear")
        clear.clicked.connect(lambda: self.logview.clear())
        lhead.addWidget(lsec)
        lhead.addStretch(1)
        lhead.addWidget(clear)
        lc.addLayout(lhead)
        self.logview = QTextEdit()
        self.logview.setObjectName("log")
        self.logview.setReadOnly(True)
        lc.addWidget(self.logview)
        root.addWidget(log_card, 1)

        # 状态栏
        self.status = QLabel("状态：就绪")
        self.status.setObjectName("sub")
        root.addWidget(self.status)

        self._on_mode_changed()

    def _apply_style(self):
        self.setStyleSheet(STYLE)
        self.setFont(QFont("Sans Serif", 10))

    def _shadow(self, widget):
        eff = QGraphicsDropShadowEffect(widget)
        eff.setBlurRadius(18)
        eff.setOffset(0, 4)
        eff.setColor(QColor(15, 23, 42, 30))
        widget.setGraphicsEffect(eff)

    def _center(self):
        screen = QApplication.primaryScreen().geometry()
        self.move((screen.width() - self.width()) // 2,
                  (screen.height() - self.height()) // 2)

    # ---------- 交互 ----------

    def _current_mode(self):
        for card in self.mode_cards:
            if card.isSelected():
                return card.key
        return "sim"

    def _select_mode(self, card):
        if not self.running:
            for c in self.mode_cards:
                c.setSelected(c is card)
            self._on_mode_changed()

    def _on_mode_changed(self):
        mode = self._current_mode()
        self.map_path.setEnabled(mode == "nav")
        self.map_name.setEnabled(mode == "save")

    def _pick_map(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "选择地图 YAML", str(core.MAPS), "YAML 文件 (*.yaml *.yml)"
        )
        if path:
            self.map_path.setText(path)

    def _log(self, text):
        self.logview.append(text)
        self.logview.verticalScrollBar().setValue(
            self.logview.verticalScrollBar().maximum()
        )
        if self.logview.document().blockCount() > 600:
            cursor = self.logview.textCursor()
            cursor.movePosition(cursor.MoveBeginning)
            cursor.select(cursor.LineUnderCursor)
            cursor.removeSelectedText()
            cursor.deleteChar()

    def _set_running(self, running):
        self.running = running
        self.start_btn.setEnabled(not running)
        self.stop_btn.setEnabled(running)
        for card in self.mode_cards:
            card.setEnabled(not running)
        if running:
            self.status.setText("状态：运行中…")
            self.status.setStyleSheet("color: #059669; font-weight: 600;")
        else:
            self.status.setText("状态：已停止 / 就绪")
            self.status.setStyleSheet("color: #64748b;")

    # ---------- 启动逻辑 ----------

    def _set_cruise_ui(self, active):
        self.cruise_btn.setProperty("active", "true" if active else "false")
        self.cruise_btn.style().unpolish(self.cruise_btn)
        self.cruise_btn.style().polish(self.cruise_btn)
        self.cruise_btn.setText(
            "■  停止巡航（哨兵停车）" if active
            else "▶  开始巡航（让哨兵动起来建图）"
        )

    def start_cruise(self):
        if self.cruise_proc and self.cruise_proc.poll() is None:
            return
        procs = self._launch([("ros2 run rm_sim_26 auto_explore.py", "自动巡航")])
        if procs:
            self.cruise_proc = procs[0]
            self._set_cruise_ui(True)
            self._log("自动巡航中: 哨兵边走边转, 地图会逐步扩展")

    def stop_cruise(self):
        p = self.cruise_proc
        self.cruise_proc = None
        self._set_cruise_ui(False)
        if p is not None and p.poll() is None:
            self._log("停止巡航, 哨兵停车")
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGINT)
            except (ProcessLookupError, PermissionError):
                pass

    def toggle_cruise(self):
        if self.cruise_proc and self.cruise_proc.poll() is None:
            self.stop_cruise()
        else:
            self.start_cruise()

    def _check_ready(self, mode):
        if not Path(core.ROS_SETUP).exists():
            QMessageBox.critical(self, "环境错误", f"找不到 ROS 环境：{core.ROS_SETUP}")
            return False
        if not core.WS_SETUP.exists():
            QMessageBox.critical(self, "环境错误",
                                 f"找不到工作空间环境：{core.WS_SETUP}\n请先执行 ./build.sh")
            return False
        need = {
            "slam": ["slam_toolbox.yaml", "pointcloud_to_laserscan.yaml"],
            "nav": ["nav2_params.yaml", "pointcloud_to_laserscan.yaml"],
        }.get(mode, [])
        for name in need:
            if not (core.CONFIG / name).exists():
                QMessageBox.critical(self, "缺少配置",
                                     f"缺少 {core.CONFIG / name}\n请先执行 ./build.sh")
                return False
        return True

    def _launch(self, commands):
        started = []
        for cmd, name in commands:
            self._log(f"[启动] {name}: {cmd}")
            full = f"source {core.ROS_SETUP} && source {core.WS_SETUP} && {cmd}"
            try:
                p = subprocess.Popen(
                    ["bash", "-c", full],
                    cwd=str(core.WS),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                    text=True,
                    bufsize=1,
                )
            except Exception as exc:
                self._log(f"[错误] 启动失败：{exc}")
                continue
            self.procs.append(p)
            t = OutputThread(p.stdout)
            t.line.connect(self._log)
            t.start()
            self.threads.append(t)
            started.append(p)
        return started

    def _run_steps(self, steps, idx=0):
        """steps: [(延迟毫秒, [(命令, 名称), ...]), ...]"""
        if not self.running or idx >= len(steps):
            return
        delay, cmds = steps[idx]

        def fire():
            if self.running:
                self._launch(cmds)
                self._run_steps(steps, idx + 1)

        if delay:
            QTimer.singleShot(delay, fire)
        else:
            fire()

    def start(self):
        mode = self._current_mode()
        if not self._check_ready(mode):
            return
        self.stop_cruise()
        self.logview.clear()
        self.procs.clear()
        self.threads.clear()
        self._set_running(True)

        cfg_scan = core.CONFIG / "pointcloud_to_laserscan.yaml"
        sim = ("ros2 launch rm_sim_26 rmuc_2025_sim.launch.py", "Gazebo 仿真")
        odom = ("ros2 run rm_sim_26 pose_to_odom.py", "pose->odom 桥接")
        scan = (
            f"ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node "
            f"--ros-args --params-file {cfg_scan} "
            f"-r cloud_in:=/livox/lidar -r scan:=/scan",
            "点云转 Scan",
        )

        if mode == "save":
            core.MAPS.mkdir(exist_ok=True)
            out = core.MAPS / (self.map_name.text().strip() or "sentry_map")
            save = (
                f"ros2 run nav2_map_server map_saver_cli -f {out} "
                f"--ros-args -p use_sim_time:=true",
                "保存地图",
            )
            self._log(f"保存地图到 {out}.yaml / {out}.pgm （需 SLAM 正在运行）")
            self._launch([save])
            return

        steps = [(0, [sim])]
        if mode in ("slam", "nav"):
            steps.append((5000, [odom, scan]))
            if mode == "slam":
                cfg = core.CONFIG / "slam_toolbox.yaml"
                tail = (
                    f"ros2 launch slam_toolbox online_async_launch.py "
                    f"slam_params_file:={cfg} use_sim_time:=true",
                    "SLAM 建图",
                )
            else:
                map_file = self.map_path.text().strip()
                if not Path(map_file).exists():
                    QMessageBox.warning(self, "地图不存在",
                                        f"找不到地图文件：{map_file}\n"
                                        "请先用 slam 模式建图，再保存地图。")
                    self._set_running(False)
                    return
                cfg = core.CONFIG / "nav2_params.yaml"
                params = f"params_file:={cfg}" if cfg.exists() else ""
                tail = (
                    f"ros2 launch nav2_bringup navigation_launch.py "
                    f"map:={map_file} use_sim_time:=true {params}",
                    "Nav2 导航",
                )
            steps.append((7000, [tail]))
        self._log(f"模式：{mode}（手动遥控可另开终端运行 teleop_twist_keyboard）")
        self._run_steps(steps)
        if mode == "slam":
            QTimer.singleShot(8000, lambda: self.running and self.start_cruise())

    def stop(self):
        if not self.running and not self.procs:
            return
        self.running = False
        self.stop_cruise()
        self._log("正在停止所有子进程 …")
        for p in reversed(self.procs):
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
                except (ProcessLookupError, PermissionError):
                    pass
        QTimer.singleShot(1500, self._force_kill)
        self._set_running(False)

    def _force_kill(self):
        for p in reversed(self.procs):
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGTERM)
                except (ProcessLookupError, PermissionError):
                    pass

    def _check_procs(self):
        if self.running and self.procs and all(p.poll() is not None for p in self.procs):
            codes = [p.poll() for p in self.procs]
            bad = [c for c in codes if c not in (0, None)]
            self._set_running(False)
            self._log("所有进程已退出" + (f"（异常退出码：{bad}）" if bad else ""))

    def closeEvent(self, event):
        if self.running or any(p.poll() is None for p in self.procs):
            reply = QMessageBox.question(
                self, "确认退出", "仍有节点在运行，是否先停止全部节点？",
                QMessageBox.Yes | QMessageBox.No | QMessageBox.Cancel,
            )
            if reply == QMessageBox.Cancel:
                event.ignore()
                return
            if reply == QMessageBox.Yes:
                self.stop()
        event.accept()


def main():
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
