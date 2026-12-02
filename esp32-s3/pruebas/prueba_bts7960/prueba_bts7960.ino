// ============================================================
// PRUEBA RÁPIDA DEL PUENTE H BTS7960 — SENTIDO DERECHO (RPWM)
// S.A.D.I · ARDUINO UNO
//
// Enciende la salida del BTS7960 en sentido derecho (RPWM) con un
// arranque suave hasta DUTY_INICIAL. No usa WiFi, sensores ni PID.
//
// Conexiones (Arduino Uno):
//   pin 2  -> R_EN
//   pin 3  -> L_EN
//   pin 5  -> RPWM   (sentido derecho, PWM)
//   pin 6  -> LPWM   (se mantiene en LOW para que solo actúe RPWM)
//   VCC del módulo -> 5 V, GND común entre Arduino, BTS7960 y la fuente
//
// R_EN y L_EN deben estar en HIGH: el medio puente izquierdo tiene que
// estar habilitado (con LPWM en LOW) para cerrar el circuito de la carga.
//
// El PWM usa analogWrite() (pines 5 y 6 = Timer0, ~980 Hz). No se cambia
// la frecuencia del Timer0 porque de él dependen millis() y delay().
//
// Comandos por el monitor serial (115200 baudios, terminar con Enter):
//   0..100  -> fija el duty en %      (ej. "75")
//   0       -> apaga la salida
// ============================================================

#include <stdarg.h>

#define EN_Calentador   2    // BTS7960 R_EN
#define RPWM_Calentador 5    // BTS7960 RPWM (sentido derecho)
#define LEN_Calentador  3    // BTS7960 L_EN
#define LPWM_Calentador 6    // BTS7960 LPWM (fijo en LOW)

const int PWM_MAXIMO = 255;      // analogWrite: 0..255

const int DUTY_INICIAL = 50;     // % al arrancar la prueba (cámbialo aquí)
const int RAMPA_MS = 2000;       // tiempo del arranque suave

int dutyActual = 0;              // % aplicado

// Sustituto de Serial.printf (no existe en el core AVR)
void serialPrintf(const char *fmt, ...) {
  char buf[96];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Serial.print(buf);
}

int pwmDesdePorciento(int porciento) {
  return ((long)porciento * PWM_MAXIMO + 50) / 100;   // redondeo entero
}

void aplicarDuty(int porciento) {
  porciento = constrain(porciento, 0, 100);
  dutyActual = porciento;
  analogWrite(RPWM_Calentador, pwmDesdePorciento(porciento));
}

void rampaHasta(int destino) {
  destino = constrain(destino, 0, 100);
  const int inicio = dutyActual;
  const int pasos = abs(destino - inicio);
  if (pasos == 0) return;
  for (int i = 1; i <= pasos; i++) {
    aplicarDuty(inicio + (destino > inicio ? i : -i));
    delay(RAMPA_MS / pasos);
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // Puente deshabilitado mientras se configura
  pinMode(EN_Calentador, OUTPUT);
  pinMode(LEN_Calentador, OUTPUT);
  digitalWrite(EN_Calentador, LOW);
  digitalWrite(LEN_Calentador, LOW);

  pinMode(RPWM_Calentador, OUTPUT);
  pinMode(LPWM_Calentador, OUTPUT);
  digitalWrite(LPWM_Calentador, LOW);          // sentido izquierdo siempre apagado
  aplicarDuty(0);

  // Habilita ambos medios puentes
  digitalWrite(EN_Calentador, HIGH);
  digitalWrite(LEN_Calentador, HIGH);

  Serial.println();
  Serial.println("=== Prueba BTS7960 · sentido derecho (RPWM) ===");
  serialPrintf("Arranque suave hasta %d %%...\n", DUTY_INICIAL);
  rampaHasta(DUTY_INICIAL);
  serialPrintf("Salida en %d %% (PWM %d/%d). Escribe 0..100 para cambiarla.\n",
               dutyActual, pwmDesdePorciento(dutyActual), PWM_MAXIMO);
}

void loop() {
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    if (s.length() == 0) return;

    char *fin = nullptr;
    long v = strtol(s.c_str(), &fin, 10);
    if (*fin != '\0' || v < 0 || v > 100) {
      Serial.println("Valor no válido: escribe un número de 0 a 100.");
      return;
    }
    rampaHasta((int)v);
    if (v == 0) Serial.println("Salida apagada.");
    else serialPrintf("Salida en %d %%.\n", dutyActual);
  }

  // Estado cada 2 s
  static unsigned long ultimo = 0;
  if (millis() - ultimo >= 2000) {
    ultimo = millis();
    serialPrintf("[%lus] RPWM = %d %%\n", millis() / 1000, dutyActual);
  }
}
