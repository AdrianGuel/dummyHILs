"""Controlador Python para el sistema masa-resorte-amortiguador.

Se conecta con el sketch Arduino "MSD_controlled.ino" y envía una fuerza de
control calculada mediante un PID en forma recursiva. El sketch de Arduino usa
el mismo modelo y la misma integración RK4 que "MSD.ino", pero admite una
fuerza externa que se actualiza en cada paso de muestreo.
"""

from __future__ import annotations

import argparse
import csv
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional

import matplotlib.pyplot as plt
import serial

DEFAULT_PORT = "COM3"  # cámbialo por el puerto correcto en tu sistema
DEFAULT_BAUDRATE = 115200
DEFAULT_DT = 0.01  # debe coincidir con el dt del sketch (10 ms)
DEFAULT_SIM_TIME = 2.0


@dataclass
class PIDGains:
    kp: float
    ki: float
    kd: float


class RecursivePID:
    """Implementación de un PID discreto en forma recursiva.

    La ecuación de control es:
        u[k] = u[k-1] + q0*e[k] + q1*e[k-1] + q2*e[k-2]
    donde los coeficientes q dependen de las ganancias y del tiempo de muestreo.
    """

    def __init__(
        self,
        gains: PIDGains,
        dt: float,
        u_limits: Optional[Iterable[float]] = None,
    ) -> None:
        if dt <= 0.0:
            raise ValueError("El tiempo de muestreo dt debe ser positivo")

        self.gains = gains
        self.dt = dt
        self.q0 = gains.kp + gains.kd / dt + gains.ki * dt
        self.q1 = -gains.kp - 2.0 * gains.kd / dt
        self.q2 = gains.kd / dt

        if u_limits is not None:
            u_min, u_max = list(u_limits)
        else:
            u_min, u_max = float("-inf"), float("inf")

        self.u_min = u_min
        self.u_max = u_max

        self.reset()

    def reset(self) -> None:
        self.e_k1 = 0.0
        self.e_k2 = 0.0
        self.u_k1 = 0.0

    def update(self, error: float) -> float:
        u = self.u_k1 + self.q0 * error + self.q1 * self.e_k1 + self.q2 * self.e_k2

        # Saturación simple
        if u > self.u_max:
            u = self.u_max
        elif u < self.u_min:
            u = self.u_min

        # Preparar para la siguiente iteración
        self.e_k2 = self.e_k1
        self.e_k1 = error
        self.u_k1 = u
        return u


def wait_for_ready(ser: serial.Serial, timeout: float = 5.0) -> bool:
    """Espera a que el Arduino envíe la cadena "ready"."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if not line:
            continue
        if line.lower() == "ready":
            return True
    return False


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Control del MSD por puerto serial")
    parser.add_argument("--port", default=DEFAULT_PORT, help="Puerto serial del Arduino")
    parser.add_argument("--baudrate", type=int, default=DEFAULT_BAUDRATE, help="Baudrate")
    parser.add_argument("--dt", type=float, default=DEFAULT_DT, help="Tiempo de muestreo [s]")
    parser.add_argument("--sim-time", type=float, default=DEFAULT_SIM_TIME, help="Duración máxima de la simulación [s]")
    parser.add_argument("--ref", type=float, default=10.0, help="Referencia de posición [m]")
    parser.add_argument("--kp", type=float, default=2.0, help="Ganancia proporcional")
    parser.add_argument("--ki", type=float, default=0.0, help="Ganancia integral")
    parser.add_argument("--kd", type=float, default=0.0, help="Ganancia derivativa")
    parser.add_argument("--u-min", type=float, default=-100000.0, help="Límite inferior de la fuerza de control")
    parser.add_argument("--u-max", type=float, default=100000.0, help="Límite superior de la fuerza de control")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("msd_data.csv"),
        help="Archivo CSV donde guardar los datos",
    )
    return parser.parse_args()


def configure_plot(ref: float):
    plt.ion()
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)

    line_x, = ax1.plot([], [], label="x (m)")
    ax1.axhline(ref, linestyle="--", color="C1", label="ref")
    ax1.set_ylabel("x [m]")
    ax1.grid(True)
    ax1.legend(loc="upper right")

    line_u, = ax2.plot([], [], label="u (N)")
    ax2.set_ylabel("u [N]")
    ax2.set_xlabel("tiempo [s]")
    ax2.grid(True)
    ax2.legend(loc="upper right")

    return fig, ax1, ax2, line_x, line_u


def main() -> None:
    args = parse_args()
    gains = PIDGains(args.kp, args.ki, args.kd)
    controller = RecursivePID(gains, args.dt, u_limits=(args.u_min, args.u_max))

    print(f"Abriendo puerto serial {args.port} @ {args.baudrate} baudios ...")
    with serial.Serial(args.port, args.baudrate, timeout=0.1) as ser:
        # El Arduino se reinicia al abrir el puerto; esperar un momento
        time.sleep(2.0)
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        print("Esperando a que Arduino envíe 'ready' ...")
        if not wait_for_ready(ser):
            raise RuntimeError("No se recibió 'ready' desde el Arduino a tiempo")

        print("Enviando 'START' ...")
        ser.write(b"START\n")

        # Configuración de logging y gráficas
        args.output.parent.mkdir(parents=True, exist_ok=True)
        csv_file = args.output.open("w", newline="")
        writer = csv.writer(csv_file)
        writer.writerow(["t", "x", "v", "u", "error"])

        fig, ax1, ax2, line_x, line_u = configure_plot(args.ref)

        t_data: list[float] = []
        x_data: list[float] = []
        u_data: list[float] = []

        try:
            while True:
                if t_data and t_data[-1] >= args.sim_time:
                    print("Tiempo máximo de simulación alcanzado")
                    break

                line = ser.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue
                if line == "t,x,v":
                    # encabezado
                    continue

                parts = line.split(",")
                if len(parts) != 3:
                    continue

                try:
                    t = float(parts[0])
                    x = float(parts[1])
                    v = float(parts[2])
                except ValueError:
                    continue

                error = args.ref - x
                u = controller.update(error)
                command = f"U,{u}\n".encode("utf-8")
                ser.write(command)

                t_data.append(t)
                x_data.append(x)
                u_data.append(u)
                writer.writerow([t, x, v, u, error])
                csv_file.flush()

                line_x.set_data(t_data, x_data)
                line_u.set_data(t_data, u_data)

                if len(t_data) > 1:
                    ax1.set_xlim(t_data[0], t_data[-1])
                    ax1.relim()
                    ax1.autoscale_view()

                    ax2.set_xlim(t_data[0], t_data[-1])
                    ax2.relim()
                    ax2.autoscale_view()

                plt.pause(0.001)

        except KeyboardInterrupt:
            print("Simulación interrumpida por el usuario")
        finally:
            csv_file.close()

    plt.ioff()
    plt.show()


if __name__ == "__main__":
    main()
