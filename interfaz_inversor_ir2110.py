# ============================================================
# Interfaz Python para ESP32 + 2x IR2110 - Inversor / Puente H
#
# Requiere:
#   pip install PySide6 pyserial matplotlib numpy
#
# Ejecutar:
#   python interfaz_inversor_ir2110.py
#
# Comandos enviados al ESP32:
#   E, D, P, N, A, Hxx, Mxx, Txx, Bxx, Zxx, S, ?
#
# Pines del firmware:
#   GPIO26 -> HIN_L
#   GPIO27 -> LIN_L
#   GPIO22 -> HIN_R
#   GPIO23 -> LIN_R
#   GPIO14 -> SD
# ============================================================

import sys
import time
from dataclasses import dataclass

import numpy as np

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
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
    QVBoxLayout,
    QWidget,
)

from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure


@dataclass
class InverterParams:
    mode: str = "AC"
    pwm_freq_hz: float = 20_000.0
    wave_freq_hz: float = 5.0
    modulation: float = 0.85
    duty_min_active: float = 3.0
    duty_max_active: float = 92.0
    vbus: float = 12.0
    deadtime_ticks: int = 120
    blanking_us: int = 100
    zero_deadband_percent: float = 1.5
    cycles_to_show: float = 2.0


class SerialManager:
    def __init__(self):
        self.ser = None

    @property
    def connected(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def ports(self):
        if serial is None:
            return []
        return [p.device for p in serial.tools.list_ports.comports()]

    def connect(self, port: str, baud: int):
        if serial is None:
            raise RuntimeError("pyserial no está instalado. Usa: pip install pyserial")

        self.disconnect()
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.02, write_timeout=0.3)
        time.sleep(2.0)  # al abrir COM, muchos ESP32 reinician

    def disconnect(self):
        if self.ser is not None:
            try:
                if self.ser.is_open:
                    self.ser.close()
            finally:
                self.ser = None

    def send_line(self, text: str):
        if not self.connected:
            raise RuntimeError("No hay puerto serial conectado.")
        self.ser.write((text.strip() + "\n").encode("utf-8"))

    def read_available(self) -> str:
        if not self.connected:
            return ""
        try:
            data = self.ser.read(self.ser.in_waiting or 1)
            if not data:
                return ""
            return data.decode("utf-8", errors="replace")
        except Exception:
            return ""


class WaveformCanvas(FigureCanvas):
    def __init__(self):
        self.fig = Figure(figsize=(9, 6), dpi=100)
        super().__init__(self.fig)

        self.ax_out = self.fig.add_subplot(311)
        self.ax_duty = self.fig.add_subplot(312)
        self.ax_state = self.fig.add_subplot(313)

        self.fig.tight_layout(pad=2.0)

    @staticmethod
    def simulate(p: InverterParams):
        f = max(p.wave_freq_hz, 0.1)
        cycles = max(p.cycles_to_show, 0.5)
        t_end = cycles / f

        n = 5000
        t = np.linspace(0.0, t_end, n)
        theta = 2.0 * np.pi * f * t
        s = np.sin(theta)
        mag = np.abs(s)

        zdb = p.zero_deadband_percent / 100.0

        duty_active = p.duty_min_active + (
            p.duty_max_active - p.duty_min_active
        ) * p.modulation * mag

        duty_active = np.clip(duty_active, p.duty_min_active, p.duty_max_active)

        state = np.zeros_like(t)
        left_hin_duty = np.zeros_like(t)
        right_hin_duty = np.zeros_like(t)
        vout = np.zeros_like(t)

        if p.mode == "POS":
            active = s > zdb
            state[active] = 1.0
            left_hin_duty[active] = duty_active[active]
            right_hin_duty[active] = 0.0
            vout[active] = p.vbus * left_hin_duty[active] / 100.0

        elif p.mode == "NEG":
            active = s > zdb
            state[active] = -1.0
            left_hin_duty[active] = 0.0
            right_hin_duty[active] = duty_active[active]
            vout[active] = -p.vbus * right_hin_duty[active] / 100.0

        else:
            pos = s > zdb
            neg = s < -zdb

            state[pos] = 1.0
            state[neg] = -1.0

            left_hin_duty[pos] = duty_active[pos]
            right_hin_duty[pos] = 0.0

            left_hin_duty[neg] = 0.0
            right_hin_duty[neg] = duty_active[neg]

            vout[pos] = p.vbus * left_hin_duty[pos] / 100.0
            vout[neg] = -p.vbus * right_hin_duty[neg] / 100.0

        # Zona de blanking visual aproximada alrededor de cambios de estado.
        # No modela cada microsegundo exacto; solo representa que habrá salida cero
        # cerca del cruce por cero y cambios de diagonal.
        blank_s = p.blanking_us * 1e-6
        if blank_s > 0:
            transition_indices = np.where(np.diff(state) != 0)[0]
            for idx in transition_indices:
                tc = t[idx]
                mask = np.abs(t - tc) <= blank_s / 2.0
                vout[mask] = 0.0
                left_hin_duty[mask] = 0.0
                right_hin_duty[mask] = 0.0
                state[mask] = 0.0

        return t, s, vout, left_hin_duty, right_hin_duty, state

    def plot_waveforms(self, p: InverterParams, show_reference: bool):
        t, s, vout, duty_l, duty_r, state = self.simulate(p)

        self.ax_out.clear()
        self.ax_duty.clear()
        self.ax_state.clear()

        time_ms = t * 1000.0
        ideal = p.vbus * p.modulation * s

        self.ax_out.plot(time_ms, vout, label="Vout estimado = OUT_L - OUT_R")
        if show_reference:
            self.ax_out.plot(time_ms, ideal, linestyle="--", label="Seno ideal ±Vbus·M")

        self.ax_out.axhline(0, linewidth=0.8)
        self.ax_out.set_title("Salida estimada del puente H")
        self.ax_out.set_ylabel("Vout [V]")
        self.ax_out.grid(True, alpha=0.3)
        self.ax_out.legend(loc="upper right")

        self.ax_duty.plot(time_ms, duty_l, label="Duty HIN_L GPIO26")
        self.ax_duty.plot(time_ms, duty_r, label="Duty HIN_R GPIO22")
        self.ax_duty.axhline(p.duty_min_active, linestyle="--", linewidth=0.8, label="Duty min activo")
        self.ax_duty.axhline(p.duty_max_active, linestyle="--", linewidth=0.8, label="Duty max activo")
        self.ax_duty.set_ylabel("Duty [%]")
        self.ax_duty.set_ylim(-2, 100)
        self.ax_duty.grid(True, alpha=0.3)
        self.ax_duty.legend(loc="upper right")

        self.ax_state.step(time_ms, state, where="post", label="Estado: +1 POS, 0 ZERO, -1 NEG")
        self.ax_state.set_xlabel("Tiempo [ms]")
        self.ax_state.set_ylabel("Estado")
        self.ax_state.set_yticks([-1, 0, 1])
        self.ax_state.grid(True, alpha=0.3)
        self.ax_state.legend(loc="upper right")

        self.fig.tight_layout(pad=2.0)
        self.draw()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Interfaz Inversor ESP32 + 2x IR2110")
        self.resize(1240, 780)

        self.serial_mgr = SerialManager()
        self.params = InverterParams()

        self._build_ui()
        self._connect_signals()

        self.serial_timer = QTimer(self)
        self.serial_timer.timeout.connect(self.poll_serial)
        self.serial_timer.start(60)

        self.plot_timer = QTimer(self)
        self.plot_timer.timeout.connect(self.update_plot)
        self.plot_timer.start(300)

        self.refresh_ports()
        self.update_plot()
        self.set_status("Desconectado")

    def _build_ui(self):
        root = QWidget()
        main = QHBoxLayout(root)

        left = QVBoxLayout()
        right = QVBoxLayout()

        # ----------------------------------------------------
        # Conexión
        # ----------------------------------------------------
        serial_box = QGroupBox("Conexión ESP32")
        serial_layout = QGridLayout(serial_box)

        self.port_combo = QComboBox()
        self.refresh_btn = QPushButton("Actualizar puertos")
        self.connect_btn = QPushButton("Conectar")
        self.disconnect_btn = QPushButton("Desconectar")
        self.status_label = QLabel("Estado: -")

        self.baud_spin = QSpinBox()
        self.baud_spin.setRange(9600, 921600)
        self.baud_spin.setValue(115200)

        serial_layout.addWidget(QLabel("Puerto:"), 0, 0)
        serial_layout.addWidget(self.port_combo, 0, 1)
        serial_layout.addWidget(self.refresh_btn, 0, 2)
        serial_layout.addWidget(QLabel("Baud:"), 1, 0)
        serial_layout.addWidget(self.baud_spin, 1, 1)
        serial_layout.addWidget(self.connect_btn, 2, 0)
        serial_layout.addWidget(self.disconnect_btn, 2, 1)
        serial_layout.addWidget(self.status_label, 3, 0, 1, 3)

        # ----------------------------------------------------
        # Control
        # ----------------------------------------------------
        control_box = QGroupBox("Control")
        control_layout = QGridLayout(control_box)

        self.mode_combo = QComboBox()
        self.mode_combo.addItem("AC alternada positiva/negativa", "AC")
        self.mode_combo.addItem("Media onda positiva", "POS")
        self.mode_combo.addItem("Media onda negativa", "NEG")

        self.send_mode_btn = QPushButton("Enviar modo")

        self.enable_btn = QPushButton("Encender / E")
        self.disable_btn = QPushButton("Apagar / D")
        self.status_btn = QPushButton("Estado / S")
        self.help_btn = QPushButton("Ayuda / ?")

        self.freq_spin = QDoubleSpinBox()
        self.freq_spin.setRange(1.0, 120.0)
        self.freq_spin.setDecimals(2)
        self.freq_spin.setSingleStep(1.0)
        self.freq_spin.setValue(self.params.wave_freq_hz)
        self.freq_spin.setSuffix(" Hz")

        self.mod_slider = QSlider(Qt.Horizontal)
        self.mod_slider.setRange(10, 90)
        self.mod_slider.setValue(int(self.params.modulation * 100))

        self.mod_spin = QSpinBox()
        self.mod_spin.setRange(10, 90)
        self.mod_spin.setValue(int(self.params.modulation * 100))
        self.mod_spin.setSuffix(" %")

        self.send_freq_btn = QPushButton("Enviar H")
        self.send_mod_btn = QPushButton("Enviar M")

        control_layout.addWidget(QLabel("Modo:"), 0, 0)
        control_layout.addWidget(self.mode_combo, 0, 1)
        control_layout.addWidget(self.send_mode_btn, 0, 2)

        control_layout.addWidget(self.enable_btn, 1, 0)
        control_layout.addWidget(self.disable_btn, 1, 1)
        control_layout.addWidget(self.status_btn, 1, 2)

        control_layout.addWidget(self.help_btn, 2, 2)

        control_layout.addWidget(QLabel("Frecuencia:"), 3, 0)
        control_layout.addWidget(self.freq_spin, 3, 1)
        control_layout.addWidget(self.send_freq_btn, 3, 2)

        control_layout.addWidget(QLabel("Modulación:"), 4, 0)
        control_layout.addWidget(self.mod_slider, 4, 1)
        control_layout.addWidget(self.mod_spin, 4, 2)
        control_layout.addWidget(self.send_mod_btn, 5, 2)

        # ----------------------------------------------------
        # Seguridad / deadtime
        # ----------------------------------------------------
        safe_box = QGroupBox("Seguridad / tiempos muertos")
        safe_layout = QGridLayout(safe_box)

        self.deadtime_spin = QSpinBox()
        self.deadtime_spin.setRange(40, 400)
        self.deadtime_spin.setValue(self.params.deadtime_ticks)
        self.deadtime_spin.setSuffix(" ticks")

        self.blanking_spin = QSpinBox()
        self.blanking_spin.setRange(20, 1500)
        self.blanking_spin.setValue(self.params.blanking_us)
        self.blanking_spin.setSuffix(" us")

        self.deadband_spin = QDoubleSpinBox()
        self.deadband_spin.setRange(0.1, 10.0)
        self.deadband_spin.setDecimals(2)
        self.deadband_spin.setValue(self.params.zero_deadband_percent)
        self.deadband_spin.setSuffix(" %")

        self.send_deadtime_btn = QPushButton("Enviar T")
        self.send_blanking_btn = QPushButton("Enviar B")
        self.send_deadband_btn = QPushButton("Enviar Z")

        self.deadtime_info = QLabel("")
        self.deadtime_info.setWordWrap(True)

        safe_layout.addWidget(QLabel("Deadtime MCPWM:"), 0, 0)
        safe_layout.addWidget(self.deadtime_spin, 0, 1)
        safe_layout.addWidget(self.send_deadtime_btn, 0, 2)

        safe_layout.addWidget(QLabel("Blanking diagonal:"), 1, 0)
        safe_layout.addWidget(self.blanking_spin, 1, 1)
        safe_layout.addWidget(self.send_blanking_btn, 1, 2)

        safe_layout.addWidget(QLabel("Deadband cruce cero:"), 2, 0)
        safe_layout.addWidget(self.deadband_spin, 2, 1)
        safe_layout.addWidget(self.send_deadband_btn, 2, 2)

        safe_layout.addWidget(self.deadtime_info, 3, 0, 1, 3)

        # ----------------------------------------------------
        # Simulación
        # ----------------------------------------------------
        sim_box = QGroupBox("Simulación")
        sim_layout = QGridLayout(sim_box)

        self.vbus_spin = QDoubleSpinBox()
        self.vbus_spin.setRange(1.0, 400.0)
        self.vbus_spin.setDecimals(2)
        self.vbus_spin.setSingleStep(0.5)
        self.vbus_spin.setValue(self.params.vbus)
        self.vbus_spin.setSuffix(" V")

        self.duty_min_spin = QDoubleSpinBox()
        self.duty_min_spin.setRange(0.0, 20.0)
        self.duty_min_spin.setDecimals(2)
        self.duty_min_spin.setValue(self.params.duty_min_active)
        self.duty_min_spin.setSuffix(" %")

        self.duty_max_spin = QDoubleSpinBox()
        self.duty_max_spin.setRange(50.0, 98.0)
        self.duty_max_spin.setDecimals(2)
        self.duty_max_spin.setValue(self.params.duty_max_active)
        self.duty_max_spin.setSuffix(" %")

        self.cycles_spin = QDoubleSpinBox()
        self.cycles_spin.setRange(0.5, 10.0)
        self.cycles_spin.setDecimals(1)
        self.cycles_spin.setSingleStep(0.5)
        self.cycles_spin.setValue(self.params.cycles_to_show)

        self.show_reference_check = QCheckBox("Mostrar seno ideal de referencia")
        self.show_reference_check.setChecked(True)

        self.diagnostic_label = QLabel("")
        self.diagnostic_label.setWordWrap(True)

        sim_layout.addWidget(QLabel("Vbus entrada:"), 0, 0)
        sim_layout.addWidget(self.vbus_spin, 0, 1)

        sim_layout.addWidget(QLabel("Duty min activo:"), 1, 0)
        sim_layout.addWidget(self.duty_min_spin, 1, 1)

        sim_layout.addWidget(QLabel("Duty max activo:"), 2, 0)
        sim_layout.addWidget(self.duty_max_spin, 2, 1)

        sim_layout.addWidget(QLabel("Ciclos gráfica:"), 3, 0)
        sim_layout.addWidget(self.cycles_spin, 3, 1)

        sim_layout.addWidget(self.show_reference_check, 4, 0, 1, 2)
        sim_layout.addWidget(self.diagnostic_label, 5, 0, 1, 3)

        # ----------------------------------------------------
        # Consola
        # ----------------------------------------------------
        console_box = QGroupBox("Consola serial")
        console_layout = QVBoxLayout(console_box)

        self.console = QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumBlockCount(1500)

        manual_layout = QHBoxLayout()
        self.manual_cmd = QComboBox()
        self.manual_cmd.setEditable(True)
        self.manual_cmd.addItems(["A", "P", "N", "E", "D", "H5", "H60", "M50", "M85", "T120", "B100", "Z1.5", "S", "?"])
        self.manual_send_btn = QPushButton("Enviar manual")

        manual_layout.addWidget(self.manual_cmd)
        manual_layout.addWidget(self.manual_send_btn)

        console_layout.addWidget(self.console)
        console_layout.addLayout(manual_layout)

        # ----------------------------------------------------
        # Canvas
        # ----------------------------------------------------
        self.canvas = WaveformCanvas()

        left.addWidget(serial_box)
        left.addWidget(control_box)
        left.addWidget(safe_box)
        left.addWidget(sim_box)
        left.addWidget(console_box, stretch=1)

        right.addWidget(self.canvas)

        main.addLayout(left, stretch=0)
        main.addLayout(right, stretch=1)

        self.setCentralWidget(root)

    def _connect_signals(self):
        self.refresh_btn.clicked.connect(self.refresh_ports)
        self.connect_btn.clicked.connect(self.connect_serial)
        self.disconnect_btn.clicked.connect(self.disconnect_serial)

        self.enable_btn.clicked.connect(lambda: self.send_cmd("E"))
        self.disable_btn.clicked.connect(lambda: self.send_cmd("D"))
        self.status_btn.clicked.connect(lambda: self.send_cmd("S"))
        self.help_btn.clicked.connect(lambda: self.send_cmd("?"))

        self.send_mode_btn.clicked.connect(self.send_mode)
        self.send_freq_btn.clicked.connect(self.send_frequency)
        self.send_mod_btn.clicked.connect(self.send_modulation)

        self.send_deadtime_btn.clicked.connect(self.send_deadtime)
        self.send_blanking_btn.clicked.connect(self.send_blanking)
        self.send_deadband_btn.clicked.connect(self.send_deadband)

        self.mod_slider.valueChanged.connect(self.sync_mod_from_slider)
        self.mod_spin.valueChanged.connect(self.sync_mod_from_spin)

        self.mode_combo.currentIndexChanged.connect(self.update_plot)
        self.freq_spin.valueChanged.connect(self.update_plot)
        self.vbus_spin.valueChanged.connect(self.update_plot)
        self.duty_min_spin.valueChanged.connect(self.update_plot)
        self.duty_max_spin.valueChanged.connect(self.update_plot)
        self.cycles_spin.valueChanged.connect(self.update_plot)
        self.deadtime_spin.valueChanged.connect(self.update_plot)
        self.blanking_spin.valueChanged.connect(self.update_plot)
        self.deadband_spin.valueChanged.connect(self.update_plot)
        self.show_reference_check.stateChanged.connect(self.update_plot)

        self.manual_send_btn.clicked.connect(self.send_manual)

    # --------------------------------------------------------

    def set_status(self, text: str):
        self.status_label.setText(f"Estado: {text}")

    def append_console(self, text: str):
        self.console.moveCursor(self.console.textCursor().MoveOperation.End)
        self.console.insertPlainText(text)
        self.console.moveCursor(self.console.textCursor().MoveOperation.End)

    # --------------------------------------------------------

    def refresh_ports(self):
        self.port_combo.clear()
        ports = self.serial_mgr.ports()

        if not ports:
            self.port_combo.addItem("Sin puertos")
            return

        self.port_combo.addItems(ports)

    def connect_serial(self):
        port = self.port_combo.currentText().strip()

        if not port or port == "Sin puertos":
            QMessageBox.warning(self, "Puerto no válido", "No hay un puerto COM seleccionado.")
            return

        try:
            self.serial_mgr.connect(port, self.baud_spin.value())
            self.set_status(f"Conectado a {port}")
            self.append_console(f"\n[PY] Conectado a {port}\n")
        except Exception as e:
            self.set_status("Error")
            QMessageBox.critical(self, "Error conectando", str(e))

    def disconnect_serial(self):
        self.serial_mgr.disconnect()
        self.set_status("Desconectado")
        self.append_console("\n[PY] Desconectado\n")

    # --------------------------------------------------------

    def send_cmd(self, cmd: str):
        try:
            self.serial_mgr.send_line(cmd)
            self.append_console(f"\n[PY -> ESP32] {cmd}\n")
        except Exception as e:
            QMessageBox.warning(self, "No se pudo enviar", str(e))

    def send_manual(self):
        cmd = self.manual_cmd.currentText().strip()
        if cmd:
            self.send_cmd(cmd)

    def send_mode(self):
        mode = self.mode_combo.currentData()
        self.params.mode = mode

        if mode == "POS":
            self.send_cmd("P")
        elif mode == "NEG":
            self.send_cmd("N")
        else:
            self.send_cmd("A")

        self.update_plot()

    def send_frequency(self):
        value = self.freq_spin.value()
        self.params.wave_freq_hz = value
        self.send_cmd(f"H{value:.2f}")
        self.update_plot()

    def send_modulation(self):
        value = self.mod_spin.value()
        self.params.modulation = value / 100.0
        self.send_cmd(f"M{value}")
        self.update_plot()

    def send_deadtime(self):
        value = self.deadtime_spin.value()
        self.params.deadtime_ticks = value
        self.send_cmd(f"T{value}")
        self.update_plot()

    def send_blanking(self):
        value = self.blanking_spin.value()
        self.params.blanking_us = value
        self.send_cmd(f"B{value}")
        self.update_plot()

    def send_deadband(self):
        value = self.deadband_spin.value()
        self.params.zero_deadband_percent = value
        self.send_cmd(f"Z{value:.2f}")
        self.update_plot()

    # --------------------------------------------------------

    def sync_mod_from_slider(self, value: int):
        if self.mod_spin.value() != value:
            self.mod_spin.setValue(value)
        self.params.modulation = value / 100.0
        self.update_plot()

    def sync_mod_from_spin(self, value: int):
        if self.mod_slider.value() != value:
            self.mod_slider.setValue(value)
        self.params.modulation = value / 100.0
        self.update_plot()

    def update_params_from_ui(self):
        self.params.mode = self.mode_combo.currentData()
        self.params.wave_freq_hz = self.freq_spin.value()
        self.params.modulation = self.mod_spin.value() / 100.0
        self.params.vbus = self.vbus_spin.value()
        self.params.duty_min_active = self.duty_min_spin.value()
        self.params.duty_max_active = self.duty_max_spin.value()
        self.params.deadtime_ticks = self.deadtime_spin.value()
        self.params.blanking_us = self.blanking_spin.value()
        self.params.zero_deadband_percent = self.deadband_spin.value()
        self.params.cycles_to_show = self.cycles_spin.value()

    def poll_serial(self):
        data = self.serial_mgr.read_available()
        if data:
            self.append_console(data)

    def update_plot(self):
        self.update_params_from_ui()
        self.canvas.plot_waveforms(self.params, self.show_reference_check.isChecked())
        self.update_diagnostic_text()

    def update_diagnostic_text(self):
        p = self.params

        deadtime_us = p.deadtime_ticks * 0.0125
        duty_peak = p.duty_min_active + (p.duty_max_active - p.duty_min_active) * p.modulation
        v_peak_est = p.vbus * duty_peak / 100.0
        v_peak_ideal = p.vbus * p.modulation

        if p.mode == "POS":
            mode_text = "Media onda positiva: OUT_L PWM y OUT_R retorno bajo."
        elif p.mode == "NEG":
            mode_text = "Media onda negativa: OUT_R PWM y OUT_L retorno bajo."
        else:
            mode_text = "AC alternada: semiciclo positivo con izquierda PWM y semiciclo negativo con derecha PWM."

        diag = (
            f"{mode_text} "
            f"Con Vbus={p.vbus:.2f} V, M={p.modulation*100:.0f} %, "
            f"Dpico≈{duty_peak:.1f} %, Vpico estimado≈{v_peak_est:.2f} V. "
            f"Referencia ideal senoidal: ±{v_peak_ideal:.2f} V pico. "
            f"Deadtime≈{deadtime_us:.3f} us ({p.deadtime_ticks} ticks). "
            f"Blanking diagonal={p.blanking_us} us. "
            f"Deadband cero={p.zero_deadband_percent:.2f} %."
        )

        if p.vbus <= 12.5:
            diag += " Para primera prueba, 12 V está bien."

        self.diagnostic_label.setText(diag)
        self.deadtime_info.setText(
            f"Regla práctica inicial: empieza con T120≈1.5 us y B100 us. "
            f"Si ves shoot-through/calor, sube deadtime/blanking. "
            f"Si la onda queda muy mordida en el cruce, baja blanking poco a poco."
        )


def main():
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
