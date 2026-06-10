import re
import sys
from dataclasses import dataclass
from datetime import datetime
from typing import Optional

import serial
from serial import SerialException
from serial.tools import list_ports

from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QColor, QTextCursor
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QPlainTextEdit,
    QSlider,
    QSpinBox,
    QStatusBar,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)


BAUDRATE = 115200
READ_INTERVAL_MS = 20
PORT_REFRESH_MS = 1500
GET_INTERVAL_MS = 300
CURRENT_MIN = -16384
CURRENT_MAX = 16384
SPEED_MIN = -10000
SPEED_MAX = 10000


@dataclass
class Feedback:
    motor_id: int
    mode: str = "CUR"
    target_rpm: Optional[int] = None
    target_current: Optional[int] = None
    ecd: Optional[int] = None
    rpm: Optional[int] = None
    current: Optional[int] = None
    temperature: Optional[int] = None
    tick: Optional[int] = None
    kp: Optional[float] = None
    ki: Optional[float] = None
    kd: Optional[float] = None
    online: bool = False


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.serial_port: Optional[serial.Serial] = None
        self.serial_buffer = ""
        self.current_feedback = Feedback(motor_id=1)

        self.setWindowTitle("M3508 / C620 调试上位机")
        self.resize(1120, 760)

        self._build_ui()
        self._build_timers()
        self.refresh_ports()
        self.set_connected_state(False)

    def _build_ui(self) -> None:
        root = QWidget(self)
        self.setCentralWidget(root)

        main_layout = QVBoxLayout(root)
        main_layout.setContentsMargins(16, 16, 16, 16)
        main_layout.setSpacing(12)

        title = QLabel("DJI M3508 / C620 串口联调工具")
        title.setStyleSheet("font-size: 24px; font-weight: 700; color: #16324f;")
        subtitle = QLabel("连接 STM32 串口后，可选择目标电机 ID、发送电流指令并实时查看反馈。")
        subtitle.setStyleSheet("font-size: 13px; color: #44617a;")

        main_layout.addWidget(title)
        main_layout.addWidget(subtitle)

        top_layout = QHBoxLayout()
        top_layout.setSpacing(12)
        main_layout.addLayout(top_layout, 1)

        left_column = QVBoxLayout()
        left_column.setSpacing(12)
        top_layout.addLayout(left_column, 3)

        right_column = QVBoxLayout()
        right_column.setSpacing(12)
        top_layout.addLayout(right_column, 2)

        connection_group = QGroupBox("连接")
        connection_group.setStyleSheet("QGroupBox { font-weight: 600; }")
        connection_layout = QGridLayout(connection_group)

        self.port_combo = QComboBox()
        self.refresh_button = QPushButton("刷新串口")
        self.connect_button = QPushButton("连接")
        self.disconnect_button = QPushButton("断开")
        self.baudrate_label = QLabel(str(BAUDRATE))
        self.connection_state_label = QLabel("未连接")
        self.connection_state_label.setStyleSheet("color: #9b1c31; font-weight: 600;")

        connection_layout.addWidget(QLabel("串口"), 0, 0)
        connection_layout.addWidget(self.port_combo, 0, 1)
        connection_layout.addWidget(self.refresh_button, 0, 2)
        connection_layout.addWidget(QLabel("波特率"), 1, 0)
        connection_layout.addWidget(self.baudrate_label, 1, 1)
        connection_layout.addWidget(QLabel("状态"), 2, 0)
        connection_layout.addWidget(self.connection_state_label, 2, 1)
        connection_layout.addWidget(self.connect_button, 3, 1)
        connection_layout.addWidget(self.disconnect_button, 3, 2)
        left_column.addWidget(connection_group)

        control_group = QGroupBox("控制")
        control_group.setStyleSheet("QGroupBox { font-weight: 600; }")
        control_layout = QGridLayout(control_group)

        self.id_spin = QSpinBox()
        self.id_spin.setRange(1, 8)
        self.id_spin.setValue(1)

        self.current_spin = QSpinBox()
        self.current_spin.setRange(CURRENT_MIN, CURRENT_MAX)
        self.current_spin.setSingleStep(100)

        self.speed_spin = QSpinBox()
        self.speed_spin.setRange(SPEED_MIN, SPEED_MAX)
        self.speed_spin.setSingleStep(50)

        self.kp_box = QTextEdit()
        self.kp_box.setFixedHeight(34)
        self.kp_box.setPlainText("6.0")

        self.ki_box = QTextEdit()
        self.ki_box.setFixedHeight(34)
        self.ki_box.setPlainText("0.2")

        self.kd_box = QTextEdit()
        self.kd_box.setFixedHeight(34)
        self.kd_box.setPlainText("0.0")

        self.current_slider = QSlider(Qt.Horizontal)
        self.current_slider.setRange(CURRENT_MIN, CURRENT_MAX)
        self.current_slider.setSingleStep(100)
        self.current_slider.setPageStep(1000)
        self.current_slider.setValue(0)

        self.apply_button = QPushButton("发送 SET")
        self.speed_button = QPushButton("发送 SPD")
        self.pid_button = QPushButton("发送 PID")
        self.stop_button = QPushButton("STOP")
        self.get_button = QPushButton("GET")
        self.help_button = QPushButton("HELP")
        self.zero_button = QPushButton("电流归零")
        self.auto_get_checkbox = QCheckBox("周期 GET")
        self.auto_get_checkbox.setChecked(False)

        control_layout.addWidget(QLabel("目标 ID"), 0, 0)
        control_layout.addWidget(self.id_spin, 0, 1)
        control_layout.addWidget(QLabel("目标电流"), 1, 0)
        control_layout.addWidget(self.current_spin, 1, 1)
        control_layout.addWidget(QLabel("目标转速 RPM"), 2, 0)
        control_layout.addWidget(self.speed_spin, 2, 1)
        control_layout.addWidget(self.current_slider, 3, 0, 1, 3)
        control_layout.addWidget(QLabel("Kp"), 4, 0)
        control_layout.addWidget(self.kp_box, 4, 1)
        control_layout.addWidget(QLabel("Ki"), 5, 0)
        control_layout.addWidget(self.ki_box, 5, 1)
        control_layout.addWidget(QLabel("Kd"), 6, 0)
        control_layout.addWidget(self.kd_box, 6, 1)
        control_layout.addWidget(self.apply_button, 7, 0)
        control_layout.addWidget(self.speed_button, 7, 1)
        control_layout.addWidget(self.pid_button, 7, 2)
        control_layout.addWidget(self.zero_button, 8, 0)
        control_layout.addWidget(self.stop_button, 8, 1)
        control_layout.addWidget(self.get_button, 8, 2)
        control_layout.addWidget(self.help_button, 9, 0)
        control_layout.addWidget(self.auto_get_checkbox, 9, 1)
        left_column.addWidget(control_group)

        feedback_group = QGroupBox("反馈")
        feedback_group.setStyleSheet("QGroupBox { font-weight: 600; }")
        feedback_layout = QFormLayout(feedback_group)

        self.feedback_id_label = QLabel("1")
        self.feedback_online_label = QLabel("OFFLINE")
        self.feedback_mode_label = QLabel("-")
        self.feedback_target_rpm_label = QLabel("-")
        self.feedback_target_current_label = QLabel("-")
        self.feedback_ecd_label = QLabel("-")
        self.feedback_rpm_label = QLabel("-")
        self.feedback_current_label = QLabel("-")
        self.feedback_temp_label = QLabel("-")
        self.feedback_tick_label = QLabel("-")
        self.feedback_pid_label = QLabel("-")

        feedback_layout.addRow("目标 ID", self.feedback_id_label)
        feedback_layout.addRow("在线状态", self.feedback_online_label)
        feedback_layout.addRow("控制模式", self.feedback_mode_label)
        feedback_layout.addRow("目标转速", self.feedback_target_rpm_label)
        feedback_layout.addRow("目标电流", self.feedback_target_current_label)
        feedback_layout.addRow("编码器", self.feedback_ecd_label)
        feedback_layout.addRow("转速 RPM", self.feedback_rpm_label)
        feedback_layout.addRow("反馈电流", self.feedback_current_label)
        feedback_layout.addRow("温度", self.feedback_temp_label)
        feedback_layout.addRow("时间戳 Tick", self.feedback_tick_label)
        feedback_layout.addRow("PID", self.feedback_pid_label)
        right_column.addWidget(feedback_group)

        quick_group = QGroupBox("快捷命令")
        quick_group.setStyleSheet("QGroupBox { font-weight: 600; }")
        quick_layout = QGridLayout(quick_group)

        self.id1_button = QPushButton("ID 1")
        self.id2_button = QPushButton("ID 2")
        self.id3_button = QPushButton("ID 3")
        self.id4_button = QPushButton("ID 4")
        self.id5_button = QPushButton("ID 5")
        self.id6_button = QPushButton("ID 6")
        self.id7_button = QPushButton("ID 7")
        self.id8_button = QPushButton("ID 8")

        quick_buttons = [
            self.id1_button, self.id2_button, self.id3_button, self.id4_button,
            self.id5_button, self.id6_button, self.id7_button, self.id8_button,
        ]
        for idx, button in enumerate(quick_buttons):
            quick_layout.addWidget(button, idx // 4, idx % 4)
        right_column.addWidget(quick_group)

        command_group = QGroupBox("手动命令")
        command_group.setStyleSheet("QGroupBox { font-weight: 600; }")
        command_layout = QVBoxLayout(command_group)
        manual_bar = QHBoxLayout()

        self.manual_command_box = QTextEdit()
        self.manual_command_box.setFixedHeight(64)
        self.manual_command_box.setPlaceholderText("例如：SET 1 3000")
        self.send_manual_button = QPushButton("发送命令")
        manual_bar.addWidget(self.send_manual_button)
        command_layout.addWidget(self.manual_command_box)
        command_layout.addLayout(manual_bar)
        left_column.addWidget(command_group)

        log_group = QGroupBox("日志")
        log_group.setStyleSheet("QGroupBox { font-weight: 600; }")
        log_layout = QVBoxLayout(log_group)
        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumBlockCount(800)
        self.clear_log_button = QPushButton("清空日志")
        log_layout.addWidget(self.log_box)
        log_layout.addWidget(self.clear_log_button)
        main_layout.addWidget(log_group, 1)

        self.setStatusBar(QStatusBar())
        self.statusBar().showMessage("准备就绪")

        root.setStyleSheet(
            """
            QWidget {
                background: #f3f7fb;
                color: #16324f;
                font-size: 13px;
            }
            QGroupBox {
                border: 1px solid #cfdceb;
                border-radius: 12px;
                margin-top: 8px;
                padding-top: 8px;
                background: white;
            }
            QPushButton {
                background: #1e5aa8;
                color: white;
                border: none;
                border-radius: 8px;
                padding: 8px 14px;
                font-weight: 600;
            }
            QPushButton:disabled {
                background: #9eb4cf;
            }
            QPushButton:hover:!disabled {
                background: #174b8f;
            }
            QComboBox, QSpinBox, QTextEdit, QPlainTextEdit {
                border: 1px solid #bfd0e2;
                border-radius: 8px;
                padding: 6px;
                background: white;
            }
            QSlider::groove:horizontal {
                border-radius: 4px;
                height: 8px;
                background: #d5e3f0;
            }
            QSlider::handle:horizontal {
                background: #1e5aa8;
                width: 18px;
                margin: -6px 0;
                border-radius: 9px;
            }
            """
        )

        self.refresh_button.clicked.connect(self.refresh_ports)
        self.connect_button.clicked.connect(self.connect_serial)
        self.disconnect_button.clicked.connect(self.disconnect_serial)
        self.apply_button.clicked.connect(self.send_set_command)
        self.speed_button.clicked.connect(self.send_speed_command)
        self.pid_button.clicked.connect(self.send_pid_command)
        self.zero_button.clicked.connect(self.zero_current)
        self.stop_button.clicked.connect(lambda: self.send_command("STOP"))
        self.get_button.clicked.connect(lambda: self.send_command("GET"))
        self.help_button.clicked.connect(lambda: self.send_command("HELP"))
        self.send_manual_button.clicked.connect(self.send_manual_command)
        self.clear_log_button.clicked.connect(self.log_box.clear)
        self.current_slider.valueChanged.connect(self.current_spin.setValue)
        self.current_spin.valueChanged.connect(self.current_slider.setValue)
        self.id_spin.valueChanged.connect(self.update_feedback_target)

        self.id1_button.clicked.connect(lambda: self.set_target_id(1))
        self.id2_button.clicked.connect(lambda: self.set_target_id(2))
        self.id3_button.clicked.connect(lambda: self.set_target_id(3))
        self.id4_button.clicked.connect(lambda: self.set_target_id(4))
        self.id5_button.clicked.connect(lambda: self.set_target_id(5))
        self.id6_button.clicked.connect(lambda: self.set_target_id(6))
        self.id7_button.clicked.connect(lambda: self.set_target_id(7))
        self.id8_button.clicked.connect(lambda: self.set_target_id(8))

    def _build_timers(self) -> None:
        self.read_timer = QTimer(self)
        self.read_timer.timeout.connect(self.read_serial_data)

        self.port_timer = QTimer(self)
        self.port_timer.timeout.connect(self.refresh_ports)
        self.port_timer.start(PORT_REFRESH_MS)

        self.get_timer = QTimer(self)
        self.get_timer.timeout.connect(self.send_periodic_get)

    def log(self, message: str, level: str = "INFO") -> None:
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.log_box.moveCursor(QTextCursor.End)
        self.log_box.appendPlainText(f"[{timestamp}] {level}: {message}")
        self.log_box.moveCursor(QTextCursor.End)

    def refresh_ports(self) -> None:
        available = [
            f"{port.device} | {port.description}"
            for port in list_ports.comports()
        ]
        current_text = self.port_combo.currentText()

        self.port_combo.blockSignals(True)
        self.port_combo.clear()
        self.port_combo.addItems(available)
        self.port_combo.blockSignals(False)

        if current_text:
            index = self.port_combo.findText(current_text)
            if index >= 0:
                self.port_combo.setCurrentIndex(index)

    def selected_port_name(self) -> Optional[str]:
        text = self.port_combo.currentText().strip()
        if not text:
            return None
        return text.split(" | ", 1)[0]

    def set_connected_state(self, connected: bool) -> None:
        self.connect_button.setEnabled(not connected)
        self.disconnect_button.setEnabled(connected)
        self.port_combo.setEnabled(not connected)
        self.refresh_button.setEnabled(not connected)

        if connected:
            self.connection_state_label.setText("已连接")
            self.connection_state_label.setStyleSheet("color: #0a7b40; font-weight: 600;")
            self.read_timer.start(READ_INTERVAL_MS)
            if self.auto_get_checkbox.isChecked():
                self.get_timer.start(GET_INTERVAL_MS)
        else:
            self.connection_state_label.setText("未连接")
            self.connection_state_label.setStyleSheet("color: #9b1c31; font-weight: 600;")
            self.read_timer.stop()
            self.get_timer.stop()

    def connect_serial(self) -> None:
        port_name = self.selected_port_name()
        if not port_name:
            QMessageBox.warning(self, "未找到串口", "请先选择有效串口。")
            return

        try:
            self.serial_port = serial.Serial(
                port=port_name,
                baudrate=BAUDRATE,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0,
            )
        except SerialException as exc:
            self.serial_port = None
            QMessageBox.critical(self, "连接失败", str(exc))
            self.log(f"连接串口失败: {exc}", "ERR")
            return

        self.serial_buffer = ""
        self.set_connected_state(True)
        self.statusBar().showMessage(f"已连接 {port_name}")
        self.log(f"已连接串口 {port_name}")
        self.send_command("GET", silent=True)

    def disconnect_serial(self) -> None:
        if self.serial_port is not None:
            try:
                if self.serial_port.is_open:
                    self.serial_port.close()
            except SerialException as exc:
                self.log(f"关闭串口异常: {exc}", "ERR")

        self.serial_port = None
        self.set_connected_state(False)
        self.statusBar().showMessage("串口已断开")
        self.log("串口已断开")

    def send_raw_line(self, line: str, silent: bool = False) -> bool:
        if self.serial_port is None or not self.serial_port.is_open:
            QMessageBox.warning(self, "未连接", "请先连接串口。")
            return False

        try:
            self.serial_port.write((line.strip() + "\r\n").encode("utf-8"))
        except SerialException as exc:
            self.log(f"发送失败: {exc}", "ERR")
            self.disconnect_serial()
            return False

        if not silent:
            self.log(f"TX -> {line}")
        return True

    def send_command(self, command: str, silent: bool = False) -> None:
        if self.send_raw_line(command, silent=silent):
            self.statusBar().showMessage(f"已发送: {command}")

    def send_set_command(self) -> None:
        motor_id = self.id_spin.value()
        current = self.current_spin.value()
        self.send_command(f"SET {motor_id} {current}")

    def send_speed_command(self) -> None:
        motor_id = self.id_spin.value()
        speed = self.speed_spin.value()
        self.send_command(f"SPD {motor_id} {speed}")

    def send_pid_command(self) -> None:
        kp = self.kp_box.toPlainText().strip()
        ki = self.ki_box.toPlainText().strip()
        kd = self.kd_box.toPlainText().strip()

        if not kp or not ki or not kd:
            QMessageBox.warning(self, "PID 参数无效", "请填写完整的 Kp / Ki / Kd。")
            return

        self.send_command(f"PID {kp} {ki} {kd}")

    def zero_current(self) -> None:
        self.current_spin.setValue(0)
        self.send_set_command()

    def send_manual_command(self) -> None:
        text = self.manual_command_box.toPlainText().strip()
        if not text:
            return
        self.send_command(text)

    def send_periodic_get(self) -> None:
        if self.auto_get_checkbox.isChecked() and self.serial_port is not None:
            self.send_command("GET", silent=True)

    def read_serial_data(self) -> None:
        if self.serial_port is None or not self.serial_port.is_open:
            return

        try:
            waiting = self.serial_port.in_waiting
            if waiting <= 0:
                return
            chunk = self.serial_port.read(waiting).decode("utf-8", errors="ignore")
        except SerialException as exc:
            self.log(f"读取失败: {exc}", "ERR")
            self.disconnect_serial()
            return

        self.serial_buffer += chunk
        while "\n" in self.serial_buffer:
            raw_line, self.serial_buffer = self.serial_buffer.split("\n", 1)
            line = raw_line.strip()
            if line:
                self.handle_received_line(line)

    def handle_received_line(self, line: str) -> None:
        self.log(f"RX <- {line}")

        if line.startswith("READY ID "):
            motor_id = self._extract_last_int(line)
            if motor_id is not None:
                self.id_spin.setValue(motor_id)
            return

        if line.startswith("OK ID "):
            motor_id = self._extract_last_int(line)
            if motor_id is not None:
                self.id_spin.setValue(motor_id)
                self.update_feedback_target(motor_id)
            return

        if line.startswith("OK SET ID "):
            match = re.search(r"OK SET ID (\d+) CUR (-?\d+)", line)
            if match:
                motor_id = int(match.group(1))
                current = int(match.group(2))
                self.id_spin.setValue(motor_id)
                self.current_spin.setValue(current)
                self.update_feedback_target(motor_id)
            return

        if line.startswith("OK SPD ID "):
            match = re.search(r"OK SPD ID (\d+) RPM (-?\d+)", line)
            if match:
                self.id_spin.setValue(int(match.group(1)))
                self.speed_spin.setValue(int(match.group(2)))
                self.update_feedback_target(int(match.group(1)))
            return

        if line.startswith("OK PID "):
            match = re.search(r"OK PID KP ([\d.\-]+) KI ([\d.\-]+) KD ([\d.\-]+)", line)
            if match:
                self.kp_box.setPlainText(match.group(1))
                self.ki_box.setPlainText(match.group(2))
                self.kd_box.setPlainText(match.group(3))
            return

        if line.startswith("OK CUR "):
            match = re.search(r"OK CUR (-?\d+) ID (\d+)", line)
            if match:
                self.current_spin.setValue(int(match.group(1)))
                self.id_spin.setValue(int(match.group(2)))
            return

        if line.startswith("FB ID "):
            self.parse_feedback(line)
            return

    def parse_feedback(self, line: str) -> None:
        offline = re.fullmatch(r"FB ID (\d+) OFFLINE", line)
        if offline:
            motor_id = int(offline.group(1))
            self.current_feedback = Feedback(motor_id=motor_id, online=False)
            self.update_feedback_view()
            return

        match = re.fullmatch(
            r"FB ID (\d+) MODE (\w+) TRPM (-?\d+) TCUR (-?\d+) ECD (\d+) RPM (-?\d+) CUR (-?\d+) TEMP (\d+) TICK (\d+) KP ([\d\.\-]+) KI ([\d\.\-]+) KD ([\d\.\-]+)",
            line,
        )
        if not match:
            return

        self.current_feedback = Feedback(
            motor_id=int(match.group(1)),
            mode=match.group(2),
            target_rpm=int(match.group(3)),
            target_current=int(match.group(4)),
            ecd=int(match.group(5)),
            rpm=int(match.group(6)),
            current=int(match.group(7)),
            temperature=int(match.group(8)),
            tick=int(match.group(9)),
            kp=float(match.group(10)),
            ki=float(match.group(11)),
            kd=float(match.group(12)),
            online=True,
        )
        self.update_feedback_view()

    def update_feedback_target(self, motor_id: int) -> None:
        self.feedback_id_label.setText(str(motor_id))

    def update_feedback_view(self) -> None:
        fb = self.current_feedback
        self.feedback_id_label.setText(str(fb.motor_id))
        self.feedback_online_label.setText("ONLINE" if fb.online else "OFFLINE")
        self.feedback_online_label.setStyleSheet(
            f"color: {QColor('#0a7b40').name() if fb.online else QColor('#9b1c31').name()}; font-weight: 700;"
        )
        self.feedback_mode_label.setText(fb.mode)
        self.feedback_target_rpm_label.setText("-" if fb.target_rpm is None else str(fb.target_rpm))
        self.feedback_target_current_label.setText("-" if fb.target_current is None else str(fb.target_current))
        self.feedback_ecd_label.setText("-" if fb.ecd is None else str(fb.ecd))
        self.feedback_rpm_label.setText("-" if fb.rpm is None else str(fb.rpm))
        self.feedback_current_label.setText("-" if fb.current is None else str(fb.current))
        self.feedback_temp_label.setText("-" if fb.temperature is None else str(fb.temperature))
        self.feedback_tick_label.setText("-" if fb.tick is None else str(fb.tick))
        self.feedback_pid_label.setText(
            "-" if fb.kp is None else f"Kp={fb.kp:.3f} Ki={fb.ki:.3f} Kd={fb.kd:.3f}"
        )

    def set_target_id(self, motor_id: int) -> None:
        self.id_spin.setValue(motor_id)
        self.send_command(f"ID {motor_id}")

    @staticmethod
    def _extract_last_int(text: str) -> Optional[int]:
        match = re.search(r"(-?\d+)(?!.*-?\d+)", text)
        return int(match.group(1)) if match else None

    def closeEvent(self, event) -> None:  # type: ignore[override]
        self.disconnect_serial()
        super().closeEvent(event)


def main() -> int:
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
