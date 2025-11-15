import serial
import time
import csv
import matplotlib.pyplot as plt

SERIAL_PORT = "COM3"     # cámbialo
BAUDRATE = 115200
SAVE_FILE = "msd_data.csv"

REF_POS = 1.0           # [m]
DT = 0.01                # debe coincidir con Arduino
SIM_TIME = 20.0          # <-- límite de simulación en segundos

# PID params
kp = 0.2
ki = 0.1
kd = 0.3

q0 = kp + kd/DT + ki*DT
q1 = -kp - 2.0*kd/DT
q2 = kd/DT

def main():
    print("Opening serial...")
    ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=1)
    time.sleep(2)
    ser.flushInput()

    print("Sending START...")
    ser.write(b"START\n")

    # PID history
    e_k  = 0.0
    e_k1 = 0.0
    e_k2 = 0.0
    u_k  = 0.0
    u_k1 = 0.0

    # data histories
    t_data, x_data, v_data, u_data = [], [], [], []

    f = open(SAVE_FILE, mode='w', newline='')
    writer = csv.writer(f)
    writer.writerow(["t","x","v","u","e"])

    plt.ion()
    fig, (ax1, ax2) = plt.subplots(2,1, figsize=(7,6), sharex=True)

    line_x, = ax1.plot([], [], label='x (m)')
    ax1.axhline(REF_POS, linestyle='--', label='ref')
    ax1.set_ylabel("x [m]")
    ax1.grid(True)
    ax1.legend()

    line_u, = ax2.plot([], [], label='u (N)')
    ax2.set_ylabel("u [N]")
    ax2.set_xlabel("time [s]")
    ax2.grid(True)
    ax2.legend()

    start_wall = time.time()

    try:
        while True:
            # 1) optional stop by time
            if len(t_data) > 0 and t_data[-1] >= SIM_TIME:
                print("Reached simulation time limit.")
                break

            line_raw = ser.readline().decode('utf-8').strip()
            if not line_raw:
                continue

            if line_raw.startswith("t,"):
                continue

            parts = line_raw.split(',')
            if len(parts) != 3:
                continue

            try:
                t = float(parts[0])
                x = float(parts[1])
                v = float(parts[2])
            except ValueError:
                continue

            # 2) PID
            e_k = REF_POS - x
            u_k = u_k1 + q0*e_k + q1*e_k1 + q2*e_k2

            # saturate
            u_min, u_max = -500.0, 500.0
            u_k = max(min(u_k, u_max), u_min)

            # send control to Arduino
            ser.write(f"U,{u_k}\n".encode('utf-8'))

            # store
            t_data.append(t)
            x_data.append(x)
            v_data.append(v)
            u_data.append(u_k)
            writer.writerow([t, x, v, u_k, e_k])
            f.flush()

            # shift PID histories
            e_k2 = e_k1
            e_k1 = e_k
            u_k1 = u_k

            # 3) update plots
            line_x.set_data(t_data, x_data)
            line_u.set_data(t_data, u_data)

            if len(t_data) > 1:
                ax1.set_xlim(t_data[0], t_data[-1])
                ax1.relim(); ax1.autoscale_view()
                ax2.set_xlim(t_data[0], t_data[-1])
                ax2.relim(); ax2.autoscale_view()

            plt.pause(0.001)

    except KeyboardInterrupt:
        print("Stopped by user.")

    f.close()
    ser.close()
    plt.ioff()
    plt.show()

if __name__ == "__main__":
    main()
