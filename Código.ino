#include <Wire.h>

//////////////////// CONFIGURACIÓN HARDWARE ////////////////////
// [AJUSTAR] Pines según el cableado del robot
// Sensor inercial (I2C)
const int IMU_ADDR = 0x68;  // [AJUSTAR] Dirección I2C

// Motor izquierdo
const int ENA_IZQ = 0;      // [AJUSTAR] PWM motor izquierdo
const int IN1_IZQ = 0;      // [AJUSTAR] Dirección
const int IN2_IZQ = 0;      // [AJUSTAR] Dirección

// Motor derecho
const int ENB_DER = 0;      // [AJUSTAR] PWM motor derecho
const int IN3_DER = 0;      // [AJUSTAR] Dirección
const int IN4_DER = 0;      // [AJUSTAR] Dirección

// Límites de seguridad
const float ANGULO_MAX = 35.0;  // [AJUSTAR] Ángulo límite de seguridad
const int PWM_MIN = 50;         // [AJUSTAR] PWM mínimo efectivo
const int PWM_MAX = 255;        // PWM máximo
const int ZONA_MUERTA = 40;     // [AJUSTAR] Zona donde los motores no responden

//////////////////// PARÁMETROS PID ////////////////////////////
// [AJUSTAR] Valores iniciales conservadores
float Kp = 0.0;        // Ganancia proporcional
float Ki = 0.0;        // Ganancia integral
float Kd = 0.0;        // Ganancia derivativa
float setpoint = 0.0;  // [AJUSTAR] Ángulo objetivo (0 = vertical)

//////////////////// VARIABLES DEL CONTROL /////////////////////
float angulo = 0.0;       // Ángulo actual del robot
float error = 0.0;        // Error actual
float error_prev = 0.0;   // Error anterior
float integral = 0.0;     // Acumulador integral
float derivada = 0.0;     // Componente derivativa
float salida = 0.0;       // Salida del PID

// Control de tiempo
unsigned long lastTime = 0;
const unsigned long sampleTime = 10;  // [AJUSTAR] ms (100 Hz)

//////////////////// FUNCIONES AUXILIARES - MOTORES ////////////
void configurarMotores() {
  // TODO: pinMode de pines de motores
}

void moverMotores(int pwmValue) {
  // TODO: sentido según signo y PWM con zona muerta
}

void detenerMotores() {
  // TODO: detener ambos motores
}

//////////////////// FUNCIONES AUXILIARES - SENSOR /////////////
void configurarIMU() {
  // TODO: inicializar el sensor por I2C
}

void leerIMURaw() {
  // TODO: leer acelerómetro y giroscopio
}

float calcularAngulo(float dt) {
  // TODO: filtro complementario (acelerómetro + giroscopio)
  return 0.0;
}

void calibrarSensor() {
  // TODO: calcular offsets con el robot en reposo
}

//////////////////// SETUP //////////////////////
void setup() {
  Serial.begin(115200);
  Wire.begin();
  configurarMotores();
  configurarIMU();
  calibrarSensor();
  lastTime = millis();
}

//////////////////// LOOP PRINCIPAL //////////////////////
void loop() {
  unsigned long now = millis();
  if (now - lastTime < sampleTime) return;
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  leerIMURaw();
  angulo = calcularAngulo(dt);

  // Seguridad: detener si el robot se inclina demasiado
  if (abs(angulo) > ANGULO_MAX) {
    detenerMotores();
    integral = 0;
    return;
  }

  // PID
  error = setpoint - angulo;
  integral += error * dt;
  derivada = (error - error_prev) / dt;
  salida = Kp * error + Ki * integral + Kd * derivada;
  error_prev = error;

  moverMotores((int)constrain(salida, -PWM_MAX, PWM_MAX));
}
