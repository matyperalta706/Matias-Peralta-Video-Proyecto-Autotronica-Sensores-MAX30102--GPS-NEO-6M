/*
 * Proyecto: Sistema Biométrico del Conductor y Geolocalización eCall
 * Sensores: MAX30102 (Pulso/SpO2 I2C) + GPS NEO-6M (UART NMEA)
 * Materia: Autotrónica - UPS
 */

#include <Wire.h>
#include <SoftwareSerial.h>
#include <TinyGPS++.h>
#include <LiquidCrystal.h>
#include "MAX30105.h"

// Pantalla LCD 16x2 (RS, E, D4, D5, D6, D7)
LiquidCrystal lcd(12, 11, 10, 9, 7, 6);

// Comunicación UART con GPS NEO-6M en pines D4 (RX) y D5 (TX)
SoftwareSerial gpsSerial(4, 5);
TinyGPSPlus gps;

// Objeto sensor óptico MAX30102
MAX30105 particleSensor;

const int pinAlerta = 8; // LED rojo de emergencia eCall

// Variables para procesamiento exacto de muestras FIFO a 100 Hz
long prevIR = 0;
long prevDiff = 0;
long irMin = 50000, irMax = 10000;
long redMin = 50000, redMax = 10000;

unsigned long sampleIndex = 0;
unsigned long lastPeakIndex = 0;
bool subiendo = false;

int beatAvg = 0;
int spo2Val = 0;
bool dedoPresente = false;

// Coordenadas base de referencia (Quito - UPS Campus Sur)
double latitud = -0.28150;
double longitud = -78.54860;
unsigned long ultimoRefresco = 0;

void setup() {
  Serial.begin(9600);
  gpsSerial.begin(9600);
  pinMode(pinAlerta, OUTPUT);

  lcd.begin(16, 2);
  lcd.print("SISTEMA eCALL   ");
  lcd.setCursor(0, 1);
  lcd.print("Iniciando...    ");
  delay(600);

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    lcd.clear();
    lcd.print("Error MAX30102  ");
    while (1);
  }

  // Configuración explícita a 100 muestras/segundo (sampleRate = 100)
  byte ledBrightness = 60;
  byte sampleAverage = 1; // Sin promediado interno para mantener 100 Hz reales
  byte ledMode = 2;       // Modo Red + IR (Oximetría y Pulso)
  int sampleRate = 100;   // 100 muestras por segundo exactas
  int pulseWidth = 411;
  int adcRange = 4096;

  particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
  lcd.clear();
}

void loop() {
  // 1. Lectura continua de tramas NMEA del GPS NEO-6M
  while (gpsSerial.available() > 0) {
    if (gps.encode(gpsSerial.read())) {
      if (gps.location.isValid()) {
        latitud = gps.location.lat();
        longitud = gps.location.lng();
      }
    }
  }

  // 2. Vaciado completo del buffer FIFO del MAX30102 (100 muestras = 1 segundo exacto)
  particleSensor.check();
  while (particleSensor.available()) {
    long redValue = particleSensor.getFIFORed();
    long irValue = particleSensor.getFIFOIR();
    particleSensor.nextSample();
    sampleIndex++;

    if (irValue > 12000) {
      dedoPresente = true;

      // Envolvente pico a pico para cálculo preciso de SpO2
      if (irValue < irMin) irMin = irValue;
      if (irValue > irMax) irMax = irValue;
      if (redValue < redMin) redMin = redValue;
      if (redValue > redMax) redMax = redValue;

      long diff = irValue - prevIR;

      if (diff > 20) {
        subiendo = true;
      }

      // Detecta el punto exacto donde la onda deja de subir (cresta sistólica)
      if (subiendo && diff <= 0) {
        subiendo = false;
        unsigned long muestrasEntreLatidos = sampleIndex - lastPeakIndex;

        // 100 muestras/seg -> 6000 muestras/minuto. Rango válido: 25 a 150 muestras (40 a 240 BPM)
        if (muestrasEntreLatidos >= 25 && muestrasEntreLatidos <= 150) {
          int bpmExacto = (int)(6000.0 / (float)muestrasEntreLatidos + 0.5);
          beatAvg = (beatAvg == 0) ? bpmExacto : (beatAvg * 2 + bpmExacto) / 3;

          // Cálculo SpO2 por relación de modulación AC/DC (Ratio of Ratios)
          float acRed = (float)(redMax - redMin);
          float dcRed = (float)((redMax + redMin) / 2.0);
          float acIR  = (float)(irMax - irMin);
          float dcIR  = (float)((irMax + irMin) / 2.0);

          if (acIR > 10 && dcRed > 0 && dcIR > 0) {
            float R = (acRed / dcRed) / (acIR / dcIR);
            int spo2Calc = (int)(105.5 - 14.5 * R + 0.5);
            spo2Val = constrain(spo2Calc, 70, 99);
          }

          // Reinicio de envolventes para el siguiente ciclo
          irMin = irValue; irMax = irValue;
          redMin = redValue; redMax = redValue;
        }
        lastPeakIndex = sampleIndex;
      }

      prevIR = irValue;
    } else {
      // Sin dedo en el sensor (FINGER OFF)
      dedoPresente = false;
      beatAvg = 0;
      spo2Val = 0;
      subiendo = false;
      prevIR = 0;
    }
  }

  // 3. Evaluación de alerta médica / fatiga al volante
  bool activo = (dedoPresente && beatAvg > 0);
  bool emergencia = activo && (beatAvg < 55 || beatAvg > 130 || (spo2Val > 0 && spo2Val < 90));
  digitalWrite(pinAlerta, emergencia ? HIGH : LOW);

  // 4. Actualización limpia de LCD (16 caracteres exactos por línea) y Virtual Terminal
  if (millis() - ultimoRefresco >= 500) {
    ultimoRefresco = millis();

    lcd.setCursor(0, 0);
    if (!activo) {
      lcd.print("SIN CONDUCTOR   ");
      lcd.setCursor(0, 1);
      lcd.print("Coloque dedo... ");
    } else {
      char linea1[17];
      snprintf(linea1, sizeof(linea1), "BPM:%3d SpO2:%2d%%", beatAvg, spo2Val);
      lcd.print(linea1);

      lcd.setCursor(0, 1);
      if (emergencia) {
        lcd.print("ALERTA eCALL ON!");
      } else {
        lcd.print("Lat:");
        lcd.print(latitud, 4);
        lcd.print("     "); // Espacios extra para limpiar caracteres previos
      }
    }

    Serial.print("BPM: "); Serial.print(beatAvg);
    Serial.print(" | SpO2: "); Serial.print(spo2Val);
    Serial.print("% | GPS: "); Serial.print(latitud, 5);
    Serial.print(", "); Serial.print(longitud, 5);
    if (!activo) {
      Serial.println(" -> [ESPERANDO CONDUCTOR]");
    } else if (emergencia) {
      Serial.println(" -> [ALERTA eCALL ENVIADA]");
    } else {
      Serial.println(" -> [NORMAL]");
    }
  }
}