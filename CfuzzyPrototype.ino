#include <Wire.h>
#include <Adafruit_MLX90614.h>

// --- Configuración de pines ---
const int trigPin = 14;       // HC-SR04 Trig
const int echoPin = 12;       // HC-SR04 Echo
const int vibrationPin = 18;  // Sensor binario o botón
const int tempSDA = 21;
const int tempSCL = 22;

// --- Actuadores ---
const int ledVerde = 25;
const int ledRojo = 26;
const int buzzer = 27;

// --- Constantes de clusters ---
#define NORMAL 0
#define INTRUSION 1
#define INCENDIO 2

// --- Variables globales ---
long duration;
float distanceCm;
bool vibrationStatus;
float temperature;

// --- Crear bus I2C para sensor de temperatura ---
TwoWire I2C_TEMP = TwoWire(1);

// --- Escalado y centroides del modelo ---
float centroids[3][3] = {
  { -0.7152284, -0.6875376, 0.9429141 },
  { 1.3893370, -0.6298300, -1.1601688 },
  { -0.7153176, 1.4100410, 0.2148421 }
};

float means[3] = { 0.3388889, 33.6631731, 58.1602412 };
float stds[3] = { 0.4733320, 13.5248089, 28.5980822 };
float weights[3] = { 2.0, 1.0, 1.0 };  // vibración = 2x más importante

// --- Función de normalización ---
float normalize(float value, float mean, float std) {
  return (value - mean) / std;
}

// --- Clasificación por centroides ---
int predictCluster(float vibracion, float temperatura, float distancia) {
  float x[3];
  x[0] = normalize(vibracion, means[0], stds[0]);
  x[1] = normalize(temperatura, means[1], stds[1]);
  x[2] = normalize(distancia, means[2], stds[2]);

  float minDist = 9999;
  int cluster = -1;

  for (int c = 0; c < 3; c++) {
    float dist = 0;
    for (int i = 0; i < 3; i++) {
      float diff = x[i] - centroids[c][i];
      dist += weights[i] * diff * diff;
    }
    if (dist < minDist) {
      minDist = dist;
      cluster = c;
    }
  }

  // --- Regla extra: temperatura corporal + cerca = intrusión ---
  if (cluster == INCENDIO) {
    if (temperatura >= 26 && temperatura <= 38 && distancia < 50) {
      cluster = INTRUSION;
    }
  }

  return cluster;
}

// --- Sensor MLX90614 usando el bus I2C_TEMP ---
Adafruit_MLX90614 mlx = Adafruit_MLX90614();

void setup() {
  Serial.begin(115200);

  // Inicializar bus I2C para sensor de temperatura (pines 21, 22)
  I2C_TEMP.begin(tempSDA, tempSCL, 100000);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  pinMode(vibrationPin, INPUT);
  pinMode(ledVerde, OUTPUT);
  pinMode(ledRojo, OUTPUT);
  pinMode(buzzer, OUTPUT);

  // Iniciar sensor MLX90614 con su bus I2C específico
  if (!mlx.begin(MLX90614_I2CADDR, &I2C_TEMP)) {
    Serial.println("Error al iniciar el sensor de temperatura");
    while (1) delay(10);
  }

  Serial.println("MLX90614 inicializado correctamente");
}

void loop() {
  // --- Lectura ultrasónico ---
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  duration = pulseIn(echoPin, HIGH);
  distanceCm = duration * 0.034 / 2;

  // --- Vibración ---
  vibrationStatus = (digitalRead(vibrationPin) == LOW);

  // --- Lectura de temperatura ---
  temperature = mlx.readObjectTempC();

  float vibracionValue = vibrationStatus ? 1.0 : 0.0;

  // --- Clasificar ---
  int estado = predictCluster(vibracionValue, temperature, distanceCm);

  // --- Lógica para mantener intrusión 1s ---
  static unsigned long intrusionStartTime = 0;
  static bool intrusionActive = false;

  if (estado == INTRUSION) {
    intrusionActive = true;
    intrusionStartTime = millis();
  }

  if (intrusionActive) {
    if (millis() - intrusionStartTime < 2000) {
      estado = INTRUSION;
    } else {
      intrusionActive = false;
    }
  }

  // --- Actuadores ---
  digitalWrite(ledVerde, LOW);
  digitalWrite(ledRojo, LOW);
  noTone(buzzer);

  if (estado == NORMAL) {
    digitalWrite(ledVerde, HIGH);
  } else if (estado == INTRUSION) {
    digitalWrite(ledRojo, HIGH);
    tone(buzzer, 1000);
    delay(200);
    noTone(buzzer);
    digitalWrite(ledRojo, LOW);
  } else if (estado == INCENDIO) {
    digitalWrite(ledRojo, HIGH);
    for (int i = 1000; i <= 2000; i += 100) {
      tone(buzzer, i);
      delay(30);
    }
    for (int i = 2000; i >= 1000; i -= 100) {
      tone(buzzer, i);
      delay(30);
    }
    noTone(buzzer);
  }

  // --- Monitor serie ---
  Serial.print("Temp: ");
  Serial.print(temperature);
  Serial.print(" °C | Dist: ");
  Serial.print(distanceCm);
  Serial.print(" cm | Vibr: ");
  Serial.print(vibrationStatus);
  Serial.print(" | Estado: ");
  if (estado == NORMAL) Serial.println("NORMAL");
  else if (estado == INTRUSION) Serial.println("INTRUSION");
  else if (estado == INCENDIO) Serial.println("INCENDIO");

  delay(50);
}
