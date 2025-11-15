#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

// MSD_controlled.ino - simulación de masa resorte amortiguador controlada
// Implementa la misma dinámica y esquema de integración (RK4) que MSD.ino
// pero añade una fuerza externa recibida desde Python por el puerto serial.

// Parámetros del sistema (idénticos a hadware/MSD/MSD.ino)
const float m = 1.0f;      // masa [kg]
const float c = 0.2f;      // amortiguamiento [N·s/m]
const float k = 1.0f;      // rigidez [N/m]

// Paso de integración
const float dt = 0.01f;    // 10 ms = 100 Hz

// Estado del sistema
float x = 0.1f;            // condición inicial posición [m]
float v = 0.0f;            // condición inicial velocidad [m/s]

// Fuerza de control recibida desde Python
float u_cmd = 0.0f;        // [N]

// Gestión de tiempo
unsigned long prevMillis = 0;
bool started = false;

// Buffer para comandos entrantes ("START" o "U,<valor>")
const size_t CMD_BUF_LEN = 32;
char cmdBuffer[CMD_BUF_LEN];
size_t cmdIndex = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ;
  }
  Serial.println("ready");
}

// Calcula las derivadas para el sistema masa-resorte-amortiguador con fuerza externa
void massSpringDamperDeriv(float x_in, float v_in, float u_in, float &dxdt, float &dvdt) {
  dxdt = v_in;
  dvdt = -(c / m) * v_in - (k / m) * x_in + (1.0f / m) * u_in;
}

void handleCommand(const char *cmd) {
  if (!cmd || cmd[0] == '\0') {
    return;
  }

  if (!started) {
    if (strcmp(cmd, "START") == 0) {
      started = true;
      prevMillis = millis();
      Serial.println("t,x,v");
    }
    return;
  }

  if (cmd[0] == 'U' && cmd[1] == ',') {
    float value = atof(cmd + 2);
    u_cmd = value;
  }
}

void readSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      cmdBuffer[cmdIndex] = '\0';
      handleCommand(cmdBuffer);
      cmdIndex = 0;
      continue;
    }

    if (cmdIndex < CMD_BUF_LEN - 1) {
      cmdBuffer[cmdIndex++] = c;
    } else {
      // si el comando es muy largo reiniciamos el buffer
      cmdIndex = 0;
    }
  }
}

void loop() {
  readSerialCommands();

  if (!started) {
    return;
  }

  unsigned long now = millis();
  if (now - prevMillis >= (unsigned long)(dt * 1000.0f)) {
    prevMillis = now;

    // ===== RK4 =====
    float dx1, dv1;
    massSpringDamperDeriv(x, v, u_cmd, dx1, dv1);

    float dx2, dv2;
    massSpringDamperDeriv(
      x + 0.5f * dt * dx1,
      v + 0.5f * dt * dv1,
      u_cmd,
      dx2, dv2
    );

    float dx3, dv3;
    massSpringDamperDeriv(
      x + 0.5f * dt * dx2,
      v + 0.5f * dt * dv2,
      u_cmd,
      dx3, dv3
    );

    float dx4, dv4;
    massSpringDamperDeriv(
      x + dt * dx3,
      v + dt * dv3,
      u_cmd,
      dx4, dv4
    );

    x = x + (dt / 6.0f) * (dx1 + 2.0f * dx2 + 2.0f * dx3 + dx4);
    v = v + (dt / 6.0f) * (dv1 + 2.0f * dv2 + 2.0f * dv3 + dv4);

    static float t = 0.0f;
    t += dt;

    Serial.print(t, 4);
    Serial.print(',');
    Serial.print(x, 4);
    Serial.print(',');
    Serial.println(v, 4);
  }
}
