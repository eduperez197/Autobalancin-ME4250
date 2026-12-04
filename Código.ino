#include <Wire.h>

// ---------- Pines de los motores (L298N) ----------
const int ENA = 9;   // PWM -> velocidad motor A
const int IN1 = 8;
const int IN2 = 7;

const int ENB = 3;   // PWM -> velocidad motor B
const int IN3 = 5;
const int IN4 = 4;

// ---------- Sensor ----------
const int MPU_ADDR = 0x68;

int16_t ax, ay, az;
int16_t gx, gy, gz;
float gxOffset = 0;      // offset del giroscopio (se calibra en setup)

// ---------- Parámetros del control (ajustar probando) ----------
const float KP = 40;           // PWM por cada grado de inclinación
const float KI = 0;           // integral: corrige errores pequeños que persisten (probar 0 a 1)
const float KD = 2;           // PWM por cada °/s de velocidad de giro
const int   PWM_MIN = 65;       // PWM mínimo para que los motores partan
const int   PWM_MAX = 200;      // PWM máximo (protege los motores de 6V)
const float ZONA_MUERTA = 1;  // menos que esto (grados): quieto
const float ANG_CAIDA   = 45.0; // más que esto (grados): se cayó, se detiene

const float SIGNO = -1.0;
const float OFFSET_ROLL = 0.5;

// ---------- Variables del filtro ----------
float angulo = 0;
unsigned long tPrev;
int contadorPrint = 0;

// ---------- Lectura de 16 bits (byte alto primero, orden garantizado) ----------
int16_t leer16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (hi << 8) | lo;
}

void setup() {
  Serial.begin(9600);
  Serial.println("Inicio");

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  detener();

  Wire.begin();
  Wire.setWireTimeout(3000, true);   // si el bus se bloquea, aborta tras 3 ms
  Wire.setClock(400000);

  // Sacar el MPU6050 del modo sleep
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  byte err = Wire.endTransmission(true);
  Serial.print("Error I2C MPU (0 = OK): ");
  Serial.println(err);

  if (err != 0) {
    // Sensor no responde: avisar en bucle para que se vea en el monitor serie
    while (true) {
      Serial.println("MPU6050 no responde. Revisa SDA(A4), SCL(A5), VCC y GND.");
      delay(1000);
    }
  }

  // Filtro pasa-bajos interno (~44 Hz): reduce la vibración de los motores
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission(true);

  // Calibrar offset del giroscopio (mantener el robot quieto ~1.5 s)
  Serial.println("Calibrando giroscopio, no muevas el robot...");
  long suma = 0;
  for (int i = 0; i < 500; i++) {
    readMPU6050();
    suma += gx;
    delay(3);
  }
  gxOffset = suma / 500.0;

  // Partir el filtro con la primera lectura del acelerómetro
  readMPU6050();
  angulo = atan2((float)ay, (float)az) * 180.0 / PI - OFFSET_ROLL;
  tPrev = micros();

  Serial.println("Setup listo");
}

void loop() {
  // Ejecutar el control cada 5 ms
  unsigned long ahora = micros();
  if (ahora - tPrev < 5000) return;
  float dt = (ahora - tPrev) / 1000000.0;
  tPrev = ahora;

  readMPU6050();

  float rollAcc = atan2((float)ay, (float)az) * 180.0 / PI - OFFSET_ROLL;
  float giro = (gx - gxOffset) / 131.0;   // velocidad de giro en °/s

  // Filtro complementario
  angulo = 0.98 * (angulo + giro * dt) + 0.02 * rollAcc;

  controlar(SIGNO * angulo, SIGNO * giro, dt);


  contadorPrint++;
  if (contadorPrint >= 40) {              // ~cada 200 ms
    Serial.print("Roll: ");
    Serial.println(angulo, 2);
    contadorPrint = 0;
  }
}

void frenar() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
}

// ---------- Control PID: calcula dirección y velocidad ----------
const float I_MAX = 30.0;   // límite del aporte integral (en PWM)
float integral = 0;

void controlar(float ang, float giro, float dt) {
  if (fabs(ang) > ANG_CAIDA) {     // se cayó: reinicia la integral
    integral = 0;
    detener();
    return;
  }
  if (fabs(ang) < ZONA_MUERTA) {
    detener();     // ruedas libres en la zona muerta
    return;
  }

  // Integral con anti-windup (limitada para que no se acumule sin control)
  integral += ang * dt;
  float iMax = (KI > 0) ? I_MAX / KI : 0;
  integral = constrain(integral, -iMax, iMax);

  float u = KP * ang + KI * integral + KD * giro;

  int pwm = (int)fabs(u) + PWM_MIN;
  if (pwm > PWM_MAX) pwm = PWM_MAX;

  if (u > 0) avanzar(pwm);
  else       retroceder(pwm);
}

// ---------- Lectura del MPU6050 ----------
void readMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  ax = leer16();
  ay = leer16();
  az = leer16();
  leer16();            // temperatura (se descarta)
  gx = leer16();
  gy = leer16();
  gz = leer16();
}

// ---------- Funciones de movimiento ----------
void avanzar(int velocidad) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, velocidad);
  analogWrite(ENB, velocidad);
}

void retroceder(int velocidad) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, velocidad);
  analogWrite(ENB, velocidad);
}

void detener() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}
