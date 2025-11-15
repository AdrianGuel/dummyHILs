// Simulación de masa-resorte-amortiguador con RK4 en Arduino

// Parámetros del sistema
const float m = 1.0f;      // masa [kg]
const float c = 0.2f;      // amortiguamiento [N·s/m]
const float k = 1.0f;      // rigidez [N/m]
const float p = 0.5f;       // resorte no lineal

// Paso de integración
const float dt = 0.01f;    // 10 ms = 100 Hz

// Estado del sistema
// x = posición, v = velocidad
float x = 0.1f;            // condición inicial de posición [m]
float v = 0.0f;            // condición inicial de velocidad [m/s]

unsigned long prevMillis = 0;
bool started = false;
void setup() {
  Serial.begin(115200);
  // espera a que abra el serial (opcional)
  while (!Serial) {}
  Serial.println("ready");  // to know Arduino is alive
}

//
// función que devuelve la derivada
// dado el estado (x, v) regresa (dxdt, dvdt)
// dx/dt = v
// dv/dt = -(c/m)*v - (k/m)*x
//
void massSpringDamperDeriv(float x, float v, float &dxdt, float &dvdt) {
  dxdt = v;

  // float absx = fabs(x);
  // float spring = k * pow(absx, p - 1) * x;  // k |x|^{p-1} x
  dvdt = -(c/m) * v - (1.0f/m) *k*x;
}

void loop() {

  // wait for command from Python
  if (!started) {
    if (Serial.available()) {
      String cmd = Serial.readStringUntil('\n');
      cmd.trim();
      if (cmd == "START") {
        started = true;
        Serial.println("t,x,v");
      }
    }
    return;
  }
    
  unsigned long now = millis();
  if (now - prevMillis >= (unsigned long)(dt * 1000)) {
    prevMillis = now;

    // ===== RK4 =====
    // k1
    float dx1, dv1;
    massSpringDamperDeriv(x, v, dx1, dv1);

    // k2
    float dx2, dv2;
    massSpringDamperDeriv(
      x + 0.5f * dt * dx1,
      v + 0.5f * dt * dv1,
      dx2, dv2
    );

    // k3
    float dx3, dv3;
    massSpringDamperDeriv(
      x + 0.5f * dt * dx2,
      v + 0.5f * dt * dv2,
      dx3, dv3
    );

    // k4
    float dx4, dv4;
    massSpringDamperDeriv(
      x + dt * dx3,
      v + dt * dv3,
      dx4, dv4
    );

    // actualizar estado
    x = x + (dt / 6.0f) * (dx1 + 2.0f*dx2 + 2.0f*dx3 + dx4);
    v = v + (dt / 6.0f) * (dv1 + 2.0f*dv2 + 2.0f*dv3 + dv4);

    // tiempo (solo para impresión)
    static float t = 0.0f;
    t += dt;

    // imprime en formato CSV para usar Serial Plotter
    Serial.print(t, 4);
    Serial.print(",");
    Serial.print(x, 4);
    Serial.print(",");
    Serial.println(v, 4);
  }
}
