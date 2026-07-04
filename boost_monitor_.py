from __future__ import annotations

import json
import queue
import sys
import time
from collections import deque

import matplotlib

matplotlib.use("QtAgg")

import serial
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure
from serial.tools import list_ports

from PySide6.QtCore import QThread, QTimer, Signal
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


BAUD_RATE = 115200
MAX_SAMPLES = 300

TARGET_VOLTAGE = 23.5
LOAD_OHMS = 680.0


# ============================================================
# SERIAL
# ============================================================

class SerialWorker(QThread):

    telemetry_received = Signal(dict)
    text_received = Signal(str)
    connection_changed = Signal(bool, str)
    error_received = Signal(str)

    def __init__(self, port: str):
        super().__init__()

        self.port = port
        self.running = True

        self.commands: queue.Queue[str] = (
            queue.Queue()
        )

        self.serial_port: serial.Serial | None = None

    def send(self, command: str):
        command = command.strip()

        if command:
            self.commands.put(command)

    def stop(self):
        self.running = False

    def process_line(self, line: str):
        if not line:
            return

        if line.startswith("{"):
            try:
                packet = json.loads(line)

                if (
                    packet.get("type")
                    == "telemetry"
                ):
                    self.telemetry_received.emit(
                        packet
                    )
                    return

            except json.JSONDecodeError:
                pass

        self.text_received.emit(line)

    def run(self):
        try:
            self.serial_port = serial.Serial(
                port=self.port,
                baudrate=BAUD_RATE,
                timeout=0.03,
                write_timeout=0.20,
            )

            time.sleep(1.0)

            self.serial_port.reset_input_buffer()

            self.connection_changed.emit(
                True,
                self.port,
            )

            self.send("STATUS")

            while self.running:

                for _ in range(10):
                    try:
                        command = (
                            self.commands.get_nowait()
                        )
                    except queue.Empty:
                        break

                    self.serial_port.write(
                        (
                            command + "\n"
                        ).encode("utf-8")
                    )

                raw = self.serial_port.readline()

                if raw:
                    line = raw.decode(
                        "utf-8",
                        errors="replace",
                    ).strip()

                    self.process_line(line)

                self.msleep(3)

        except Exception as exc:
            self.error_received.emit(str(exc))

        finally:
            try:
                if (
                    self.serial_port is not None
                    and self.serial_port.is_open
                ):
                    self.serial_port.write(b"OFF\n")
                    self.serial_port.close()

            except Exception:
                pass

            self.connection_changed.emit(
                False,
                self.port,
            )


# ============================================================
# VENTANA PRINCIPAL
# ============================================================

class BoostWindow(QMainWindow):

    def __init__(self):
        super().__init__()

        self.setWindowTitle(
            "Boost 23.5 V seguro · José Pardiñaz"
        )

        self.resize(1350, 820)

        self.worker: SerialWorker | None = None
        self.connected = False

        self.pending_packet: dict | None = None
        self.plot_dirty = False

        self.time_data = deque(
            maxlen=MAX_SAMPLES
        )

        self.vin_data = deque(
            maxlen=MAX_SAMPLES
        )

        self.vout_data = deque(
            maxlen=MAX_SAMPLES
        )

        self.target_data = deque(
            maxlen=MAX_SAMPLES
        )

        self.duty_data = deque(
            maxlen=MAX_SAMPLES
        )

        self.ipeak_data = deque(
            maxlen=MAX_SAMPLES
        )

        self.iin_data = deque(
            maxlen=MAX_SAMPLES
        )

        self.build_ui()
        self.connect_signals()
        self.refresh_ports()
        self.enable_controls(False)

        self.data_timer = QTimer(self)
        self.data_timer.timeout.connect(
            self.consume_packet
        )
        self.data_timer.start(100)

        self.plot_timer = QTimer(self)
        self.plot_timer.timeout.connect(
            self.update_plots
        )
        self.plot_timer.start(250)


    # ========================================================
    # INTERFAZ
    # ========================================================

    def build_ui(self):

        central = QWidget()
        root = QVBoxLayout(central)

        title = QLabel(
            "BOOST DC-DC · REGULACIÓN SEGURA A 23.5 V"
        )
        title.setObjectName("title")

        root.addWidget(title)

        # ----------------------------------------------------
        # CONEXIÓN
        # ----------------------------------------------------

        connection = QHBoxLayout()

        self.port_combo = QComboBox()

        self.refresh_button = QPushButton(
            "Actualizar puertos"
        )

        self.connect_button = QPushButton(
            "Conectar"
        )

        self.connection_label = QLabel(
            "Desconectado"
        )

        connection.addWidget(
            QLabel("Puerto:")
        )

        connection.addWidget(
            self.port_combo,
            1,
        )

        connection.addWidget(
            self.refresh_button
        )

        connection.addWidget(
            self.connect_button
        )

        connection.addWidget(
            self.connection_label
        )

        root.addLayout(connection)

        body = QHBoxLayout()

        # ----------------------------------------------------
        # PANEL IZQUIERDO
        # ----------------------------------------------------

        left = QVBoxLayout()

        mode_box = QGroupBox(
            "Control"
        )

        mode_form = QFormLayout(
            mode_box
        )

        self.mode_combo = QComboBox()
        self.mode_combo.addItems(
            [
                "AUTOMÁTICO",
                "MANUAL",
            ]
        )

        self.manual_duty_spin = (
            QDoubleSpinBox()
        )

        self.manual_duty_spin.setRange(
            0.0,
            30.0,
        )

        self.manual_duty_spin.setDecimals(2)
        self.manual_duty_spin.setSingleStep(
            0.25
        )
        self.manual_duty_spin.setValue(5.0)
        self.manual_duty_spin.setSuffix(" %")

        self.bypass_vin_checkbox = QCheckBox(
            "Sobrescribir solamente rango de Vin"
        )

        self.apply_button = QPushButton(
            "Aplicar modo"
        )

        mode_form.addRow(
            "Objetivo fijo:",
            QLabel("23.50 V"),
        )

        mode_form.addRow(
            "Modo:",
            self.mode_combo,
        )

        mode_form.addRow(
            "Duty solicitado:",
            self.manual_duty_spin,
        )

        mode_form.addRow(
            self.bypass_vin_checkbox
        )

        mode_form.addRow(
            self.apply_button
        )

        left.addWidget(mode_box)

        # ----------------------------------------------------
        # POTENCIA
        # ----------------------------------------------------

        power_box = QGroupBox(
            "Potencia"
        )

        power_layout = QVBoxLayout(
            power_box
        )

        self.start_button = QPushButton(
            "ENCENDER PWM"
        )
        self.start_button.setObjectName(
            "powerOn"
        )

        self.stop_button = QPushButton(
            "APAGAR PWM"
        )
        self.stop_button.setObjectName(
            "powerOff"
        )

        self.clear_button = QPushButton(
            "LIMPIAR FALLA"
        )

        power_layout.addWidget(
            self.start_button
        )

        power_layout.addWidget(
            self.stop_button
        )

        power_layout.addWidget(
            self.clear_button
        )

        left.addWidget(power_box)

        # ----------------------------------------------------
        # LECTURAS
        # ----------------------------------------------------

        readings_box = QGroupBox(
            "Mediciones y estimaciones"
        )

        readings_layout = QVBoxLayout(
            readings_box
        )

        self.vin_label = QLabel("Vin: —")
        self.vout_label = QLabel("Vout: —")
        self.duty_label = QLabel("Duty: —")
        self.limit_label = QLabel("Límite: —")

        self.iout_label = QLabel(
            "Iout carga: —"
        )

        self.pout_label = QLabel(
            "Potencia carga: —"
        )

        self.iin_label = QLabel(
            "Iin estimada: —"
        )

        self.ipeak_label = QLabel(
            "I pico inductor estimada: —"
        )

        self.mode_label = QLabel(
            "Modo: —"
        )

        self.state_label = QLabel(
            "Estado: —"
        )

        self.fault_label = QLabel(
            "Falla: —"
        )

        for widget in (
            self.vin_label,
            self.vout_label,
            self.duty_label,
            self.limit_label,
            self.iout_label,
            self.pout_label,
            self.iin_label,
            self.ipeak_label,
            self.mode_label,
            self.state_label,
            self.fault_label,
        ):
            readings_layout.addWidget(widget)

        left.addWidget(readings_box)

        self.command_label = QLabel(
            "Sin comandos pendientes"
        )

        self.command_label.setWordWrap(True)

        left.addWidget(
            self.command_label
        )

        self.console = QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumBlockCount(250)

        left.addWidget(
            self.console,
            1,
        )

        left_widget = QWidget()
        left_widget.setLayout(left)
        left_widget.setMaximumWidth(410)

        body.addWidget(left_widget)

        # ----------------------------------------------------
        # MATPLOTLIB
        # ----------------------------------------------------

        self.figure = Figure(
            figsize=(9, 7),
            dpi=90,
            facecolor="#0b1220",
        )

        self.canvas = FigureCanvasQTAgg(
            self.figure
        )

        self.voltage_axis = (
            self.figure.add_subplot(311)
        )

        self.duty_axis = (
            self.figure.add_subplot(312)
        )

        self.current_axis = (
            self.figure.add_subplot(313)
        )

        self.configure_axes()

        (
            self.vin_line,
        ) = self.voltage_axis.plot(
            [],
            [],
            label="Vin",
            linewidth=1.7,
            color="#38bdf8",
        )

        (
            self.vout_line,
        ) = self.voltage_axis.plot(
            [],
            [],
            label="Vout",
            linewidth=1.8,
            color="#22c55e",
        )

        (
            self.target_line,
        ) = self.voltage_axis.plot(
            [],
            [],
            label="Objetivo 23.5 V",
            linewidth=1.3,
            linestyle="--",
            color="#f59e0b",
        )

        (
            self.duty_line,
        ) = self.duty_axis.plot(
            [],
            [],
            linewidth=1.8,
            color="#c084fc",
        )

        (
            self.ipeak_line,
        ) = self.current_axis.plot(
            [],
            [],
            label="I pico estimada",
            linewidth=1.8,
            color="#f43f5e",
        )

        (
            self.iin_line,
        ) = self.current_axis.plot(
            [],
            [],
            label="I entrada estimada",
            linewidth=1.5,
            color="#38bdf8",
        )

        self.voltage_axis.legend(
            loc="upper left"
        )

        self.current_axis.legend(
            loc="upper left"
        )

        self.figure.tight_layout(
            pad=1.5
        )

        body.addWidget(
            self.canvas,
            1,
        )

        root.addLayout(
            body,
            1,
        )

        self.setCentralWidget(central)


    def configure_axes(self):

        for axis in (
            self.voltage_axis,
            self.duty_axis,
            self.current_axis,
        ):
            axis.set_facecolor("#111827")
            axis.tick_params(colors="#d1d5db")

            axis.xaxis.label.set_color(
                "#d1d5db"
            )

            axis.yaxis.label.set_color(
                "#d1d5db"
            )

            axis.title.set_color(
                "#f8fafc"
            )

            for spine in axis.spines.values():
                spine.set_color("#475569")

            axis.grid(
                True,
                alpha=0.20,
                color="#94a3b8",
            )

        self.voltage_axis.set_title(
            "Voltajes"
        )

        self.voltage_axis.set_ylabel(
            "V"
        )

        self.voltage_axis.set_ylim(
            0,
            27,
        )

        self.duty_axis.set_title(
            "Duty aplicado"
        )

        self.duty_axis.set_ylabel(
            "%"
        )

        self.duty_axis.set_ylim(
            0,
            32,
        )

        self.current_axis.set_title(
            "Corrientes estimadas"
        )

        self.current_axis.set_ylabel(
            "A"
        )

        self.current_axis.set_xlabel(
            "Tiempo [s]"
        )

        self.current_axis.set_ylim(
            0,
            1.2,
        )


    # ========================================================
    # SEÑALES
    # ========================================================

    def connect_signals(self):

        self.refresh_button.clicked.connect(
            self.refresh_ports
        )

        self.connect_button.clicked.connect(
            self.toggle_connection
        )

        self.apply_button.clicked.connect(
            self.apply_mode
        )

        self.start_button.clicked.connect(
            self.start_pwm
        )

        self.stop_button.clicked.connect(
            lambda: self.send_command("OFF")
        )

        self.clear_button.clicked.connect(
            lambda: self.send_command("CLEAR")
        )


    # ========================================================
    # PUERTOS
    # ========================================================

    def refresh_ports(self):

        previous = self.port_combo.currentData()

        self.port_combo.clear()

        ports = list(
            list_ports.comports()
        )

        for port in ports:
            self.port_combo.addItem(
                (
                    f"{port.device} — "
                    f"{port.description}"
                ),
                port.device,
            )

        if not ports:
            self.port_combo.addItem(
                "No se encontraron puertos",
                "",
            )

        elif previous:
            index = self.port_combo.findData(
                previous
            )

            if index >= 0:
                self.port_combo.setCurrentIndex(
                    index
                )


    # ========================================================
    # CONEXIÓN
    # ========================================================

    def toggle_connection(self):

        if self.worker is not None:
            self.disconnect_serial()
            return

        port = self.port_combo.currentData()

        if not port:
            QMessageBox.warning(
                self,
                "Puerto",
                "Selecciona un puerto COM válido.",
            )
            return

        self.connect_button.setEnabled(False)

        self.worker = SerialWorker(port)

        self.worker.telemetry_received.connect(
            self.receive_packet
        )

        self.worker.text_received.connect(
            self.receive_text
        )

        self.worker.connection_changed.connect(
            self.connection_changed
        )

        self.worker.error_received.connect(
            self.serial_error
        )

        self.worker.start()


    def disconnect_serial(self):

        if self.worker is not None:

            self.worker.send("OFF")
            self.worker.stop()
            self.worker.wait(1200)

            self.worker = None

        self.connection_changed(False, "")


    def connection_changed(
        self,
        connected: bool,
        port: str,
    ):

        self.connected = connected
        self.connect_button.setEnabled(True)

        if connected:
            self.connect_button.setText(
                "Desconectar"
            )

            self.connection_label.setText(
                f"Conectado: {port}"
            )
        else:
            self.connect_button.setText(
                "Conectar"
            )

            self.connection_label.setText(
                "Desconectado"
            )

        self.enable_controls(connected)


    def enable_controls(
        self,
        enabled: bool,
    ):

        for widget in (
            self.mode_combo,
            self.manual_duty_spin,
            self.bypass_vin_checkbox,
            self.apply_button,
            self.start_button,
            self.stop_button,
            self.clear_button,
        ):
            widget.setEnabled(enabled)


    # ========================================================
    # COMANDOS
    # ========================================================

    def send_command(
        self,
        command: str,
    ):

        if (
            self.worker is None
            or not self.connected
        ):
            self.log(
                "No conectado: " + command
            )
            return

        self.worker.send(command)

        self.log("> " + command)


    def apply_mode(self):

        if (
            self.mode_combo.currentText()
            == "AUTOMÁTICO"
        ):
            self.send_command(
                "MODE AUTO"
            )
        else:
            self.send_command(
                "MODE MANUAL"
            )

            self.send_command(
                (
                    f"DUTY "
                    f"{self.manual_duty_spin.value():.2f}"
                )
            )

        self.send_command(
            "BYPASS VIN ON"
            if self.bypass_vin_checkbox.isChecked()
            else "BYPASS VIN OFF"
        )


    def start_pwm(self):

        self.apply_mode()
        self.send_command("ON")

        self.command_label.setText(
            "Comando de arranque enviado"
        )


    # ========================================================
    # TELEMETRÍA
    # ========================================================

    def receive_packet(
        self,
        packet: dict,
    ):

        # Solo conservar el paquete más reciente.
        self.pending_packet = packet


    def consume_packet(self):

        if self.pending_packet is None:
            return

        packet = self.pending_packet
        self.pending_packet = None

        vin = float(
            packet.get("vin", 0.0)
        )

        vout = float(
            packet.get("vout", 0.0)
        )

        target = float(
            packet.get(
                "target",
                TARGET_VOLTAGE,
            )
        )

        duty = float(
            packet.get("duty", 0.0)
        )

        dynamic_limit = float(
            packet.get(
                "dynamic_limit",
                0.0,
            )
        )

        ipeak = float(
            packet.get(
                "ipeak_est",
                0.0,
            )
        )

        iout = float(
            packet.get(
                "iout",
                vout / LOAD_OHMS,
            )
        )

        iin = float(
            packet.get(
                "iin_est",
                0.0,
            )
        )

        pout = float(
            packet.get(
                "pout",
                vout * vout / LOAD_OHMS,
            )
        )

        enabled = bool(
            packet.get(
                "enabled",
                False,
            )
        )

        pulse_skip = bool(
            packet.get(
                "pulse_skip",
                False,
            )
        )

        mode = str(
            packet.get(
                "mode",
                "?",
            )
        )

        fault = str(
            packet.get(
                "fault",
                "NONE",
            )
        )

        self.vin_label.setText(
            f"Vin: {vin:.3f} V"
        )

        self.vout_label.setText(
            f"Vout: {vout:.3f} V"
        )

        self.duty_label.setText(
            f"Duty aplicado: {duty:.3f} %"
        )

        self.limit_label.setText(
            f"Límite dinámico: {dynamic_limit:.3f} %"
        )

        self.iout_label.setText(
            f"Iout carga: {iout * 1000:.2f} mA"
        )

        self.pout_label.setText(
            f"Potencia carga: {pout:.3f} W"
        )

        self.iin_label.setText(
            f"Iin estimada: {iin * 1000:.2f} mA"
        )

        self.ipeak_label.setText(
            f"I pico inductor estimada: {ipeak:.3f} A"
        )

        self.mode_label.setText(
            f"Modo: {mode}"
        )

        if fault != "NONE":
            self.state_label.setText(
                "Estado: FALLA"
            )

            self.fault_label.setText(
                "Falla: " + fault
            )
        elif pulse_skip:
            self.state_label.setText(
                "Estado: PULSE-SKIPPING"
            )

            self.fault_label.setText(
                "Falla: ninguna"
            )
        elif enabled:
            self.state_label.setText(
                "Estado: PWM ENCENDIDO"
            )

            self.fault_label.setText(
                "Falla: ninguna"
            )
        else:
            self.state_label.setText(
                "Estado: PWM APAGADO"
            )

            self.fault_label.setText(
                "Falla: ninguna"
            )

        current_time = time.monotonic()

        self.time_data.append(current_time)
        self.vin_data.append(vin)
        self.vout_data.append(vout)
        self.target_data.append(target)
        self.duty_data.append(duty)
        self.ipeak_data.append(ipeak)
        self.iin_data.append(iin)

        self.plot_dirty = True


    # ========================================================
    # GRÁFICAS
    # ========================================================

    def update_plots(self):

        if (
            not self.plot_dirty
            or not self.time_data
        ):
            return

        self.plot_dirty = False

        final_time = self.time_data[-1]

        x_values = [
            value - final_time
            for value in self.time_data
        ]

        self.vin_line.set_data(
            x_values,
            list(self.vin_data),
        )

        self.vout_line.set_data(
            x_values,
            list(self.vout_data),
        )

        self.target_line.set_data(
            x_values,
            list(self.target_data),
        )

        self.duty_line.set_data(
            x_values,
            list(self.duty_data),
        )

        self.ipeak_line.set_data(
            x_values,
            list(self.ipeak_data),
        )

        self.iin_line.set_data(
            x_values,
            list(self.iin_data),
        )

        minimum_time = max(
            -30.0,
            x_values[0],
        )

        for axis in (
            self.voltage_axis,
            self.duty_axis,
            self.current_axis,
        ):
            axis.set_xlim(
                minimum_time,
                0.0,
            )

        self.canvas.draw_idle()


    # ========================================================
    # TEXTO Y ERRORES
    # ========================================================

    def receive_text(
        self,
        text: str,
    ):

        self.log(text)

        if text.startswith("ACK:ON"):
            self.command_label.setText(
                "PWM encendido"
            )

        elif text.startswith("ACK:OFF"):
            self.command_label.setText(
                "PWM apagado"
            )

        elif text.startswith("ACK:CLEAR"):
            self.command_label.setText(
                "Falla limpiada"
            )

        elif text.startswith("FAULT:"):
            self.command_label.setText(
                "Protección activada: " + text
            )

        elif text.startswith("ERROR:"):
            self.command_label.setText(
                "Comando rechazado: " + text
            )


    def serial_error(
        self,
        message: str,
    ):

        self.log(
            "ERROR SERIAL: " + message
        )

        QMessageBox.critical(
            self,
            "Error serial",
            message,
        )


    def log(
        self,
        message: str,
    ):

        timestamp = time.strftime(
            "%H:%M:%S"
        )

        self.console.appendPlainText(
            f"[{timestamp}] {message}"
        )


    def closeEvent(self, event):

        self.disconnect_serial()
        event.accept()


# ============================================================
# MAIN
# ============================================================

def main():

    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    app.setStyleSheet(
        """
        QWidget {
            background-color: #0f172a;
            color: #e5e7eb;
            font-size: 10pt;
        }

        QLabel#title {
            font-size: 22px;
            font-weight: 800;
            color: #f8fafc;
        }

        QGroupBox {
            border: 1px solid #334155;
            border-radius: 8px;
            margin-top: 10px;
            padding-top: 10px;
        }

        QGroupBox::title {
            subcontrol-origin: margin;
            left: 10px;
            padding-left: 5px;
            padding-right: 5px;
        }

        QPushButton,
        QComboBox,
        QDoubleSpinBox,
        QPlainTextEdit {
            background-color: #111827;
            border: 1px solid #334155;
            border-radius: 6px;
            padding: 7px;
        }

        QPushButton:hover {
            border-color: #60a5fa;
        }

        QPushButton#powerOn {
            background-color: #166534;
            border: 2px solid #22c55e;
            font-weight: 800;
            padding: 13px;
        }

        QPushButton#powerOff {
            background-color: #991b1b;
            border: 2px solid #ef4444;
            font-weight: 800;
            padding: 13px;
        }
        """
    )

    window = BoostWindow()
    window.show()

    sys.exit(app.exec())


if __name__ == "__main__":
    main()
