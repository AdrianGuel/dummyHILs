// MSD.ino - masa resorte amortiguador controlable desde Python

// Parámetros del sistema
float m = 1.0f;
float c = 0.8f;
float k = 5.0f;

// Estado
float x = 0.0f;
float v = 0.0f;

// Control recibido de Python
float u_cmd = 0.0f;

// Tiempo
float t = 0.0f;
const float dt = 0.01f;   // 10 ms
unsigned long lastMillis = 0;

void setup() {
  Serial.begin(115200);
  // esperar a que Python mande "START"
  while (!Serial.available()) { }
  String s = Serial.readStringUntil('\n');
  // podrías checar si s == "START"
  lastMillis = millis();

  // encabezado
  Serial.println("t,x,v");
}

void loop() {
  // 1) leer si hay un nuevo control desde Python
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    // esperamos algo como: U,0.123
    if (line.startsWith("U,")) {
      float u_in = line.substring(2).toFloat();
      u_cmd = u_in;
    }
  }

  // 2) integración a dt fijo
  unsigned long now = millis();
  if (now - lastMillis >= (unsigned long)(dt * 1000)) {
    lastMillis = now;

    // dinámica MSD: x_dot = v; v_dot = -(c/m)v - (k/m)x + (1/m)u_cmd
    float dxdt = v;
    float dvdt = -(c/m)*v - (k/m)*x + (1.0f/m)*u_cmd;

    x += dxdt * dt;
    v += dvdt * dt;
    t += dt;

    // 3) mandar estado a Python
    Serial.print(t, 4);
    Serial.print(',');
    Serial.print(x, 4);
    Serial.print(',');
    Serial.println(v, 4);
  }
}
