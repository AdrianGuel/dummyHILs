import serial
import time
import csv
import threading
import matplotlib.pyplot as plt

# =========================
# CONFIG
# =========================
SERIAL_PORT = "COM3"       # <-- cámbialo a tu puerto
BAUDRATE = 115200
SAVE_FILE = "msd_data.csv"
FINAL_SIM_TIME = 50.0      # [s] tiempo máximo de simulación

# =========================
# DATA BUFFERS (sin límite)
# =========================
t_data = []
x_data = []
v_data = []

data_lock = threading.Lock()

running = True   # flag global para el hilo


def serial_reader(ser):
    """Lee del Arduino, guarda en listas y en archivo CSV."""
    global running

    with open(SAVE_FILE, mode='w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(["t", "x", "v"])

        while running:
            line = ser.readline().decode('utf-8').strip()
            if not line:
                continue

            # ignorar headers
            if line.startswith("t,"):
                continue

            parts = line.split(',')
            if len(parts) != 3:
                continue

            try:
                t = float(parts[0])
                x = float(parts[1])
                v = float(parts[2])
            except ValueError:
                continue

            # guardar en memoria (protegido contra condiciones de carrera)
            with data_lock:
                t_data.append(t)
                x_data.append(x)
                v_data.append(v)

            # guardar en archivo
            writer.writerow([t, x, v])
            f.flush()

            # condición de parada por tiempo
            if t >= FINAL_SIM_TIME:
                # avisamos al main que ya
                running = False
                break


def main():
    global running

    print("Opening serial...")
    ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=1)
    time.sleep(2)  # espera a que el Arduino se reinicie
    ser.flushInput()

    # mandamos el trigger
    print("Sending START...")
    ser.write(b"START\n")

    # hilo para leer
    th = threading.Thread(target=serial_reader, args=(ser,))
    th.daemon = True
    th.start()

    # setup plot
    plt.ion()
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(7, 6), sharex=True)
    line_x, = ax1.plot([], [], label='x (m)')
    line_v, = ax2.plot([], [], label='v (m/s)')

    ax1.set_ylabel("Position x [m]")
    ax2.set_ylabel("Velocity v [m/s]")
    ax2.set_xlabel("Time [s]")
    ax1.grid(True)
    ax2.grid(True)
    ax1.legend()
    ax2.legend()

    try:
        while running:
            with data_lock:
                if len(t_data) > 0:
                    t_copy = list(t_data)
                    x_copy = list(x_data)
                    v_copy = list(v_data)
                else:
                    t_copy = []
                    x_copy = []
                    v_copy = []

            if t_copy:
                line_x.set_data(t_copy, x_copy)
                line_v.set_data(t_copy, v_copy)

                # ajustar límites a TODO el historial
                tmin = t_copy[0]
                tmax = t_copy[-1]
                ax1.set_xlim(tmin, tmax)
                ax2.set_xlim(tmin, tmax)

                ax1.relim()
                ax1.autoscale_view()
                ax2.relim()
                ax2.autoscale_view()

            plt.pause(0.01)

    except KeyboardInterrupt:
        print("Interrupted by user.")
        running = False

    # esperamos a que el hilo termine
    th.join(timeout=1.0)
    ser.close()
    print(f"Data saved to {SAVE_FILE}")

    # dejar la figura fija al final
    plt.ioff()
    plt.show()


if __name__ == "__main__":
    main()