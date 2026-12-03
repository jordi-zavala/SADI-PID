#include <Arduino.h>
#include <cmath>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <WebSocketsServer.h>
#include <LittleFS.h>
#include <time.h>
#include <esp_system.h>
#include "logo_sadi.h"

// ============================================================
// PINES
// ============================================================
// Todos en el header izquierdo (J1) del ESP32-S3-DevKitC-1, agrupados por módulo y sin pines de arranque (3, 46).
#define EN_Calentador 4           // BTS7960 R_EN/L_EN
#define RPWM_Calentador 5         // BTS7960 RPWM
#define IN3_Ventilador 6          // Puente H ventilador IN3
#define ENB_Ventilador 7          // Puente H ventilador ENB
#define Rele_Humedad 15           // IN Señal del módulo relé del humidificador
#define Sensor_DHT22_Sistema 16
#define Sensor_DHT22_Ambiental 17

// Nivel lógico que ENCIENDE el relé (muchos módulos son activos en bajo: cambia a false)
constexpr bool Rele_Activo_En_Alto = true;

// ============================================================
// VARIABLES DEL SISTEMA
// ============================================================
String Nombre_Wifi_Guardado = "";
String Password_Wifi_Guardado = "";

// Configuración Puente H (calentador)
// 20 kHz: por encima del oído humano (a 2 y 15 kHz el foco/módulo se escuchaba) y
// dentro del máximo recomendado del BTS7960 (~25 kHz). Más frecuencia = algo más de
// calor por conmutación (~1 W con este foco), que el disipador aguanta sin problema.
constexpr int FREQ = 20000, RESOLUTION = 8;
constexpr int PWM_MAXIMO = (1 << RESOLUTION) - 1; // 255

// Configuración de los tiempos del sistema (segundos).
constexpr double Tiempo_de_Muestreo = 2;
constexpr double Tiempo_de_Subida_Sistema_Temperatura = 172.0,
                 Tiempo_de_Retardo_Sistema_Temperatura = 4,
                 Tiempo_de_Retardo_Sensor_Temperatura = 4.2;
// Dato identificado del sensor; hoy no entra en la sintonía, se conserva como referencia.
[[maybe_unused]] constexpr double Tiempo_de_Subida_Sensor_Temperatura = 26.38;

// Ganancia de la planta: °C por unidad de entrada normalizada (0 = apagado, 1 = PWM al 100 %).
constexpr double K_Temperatura = 68.50;

// Seguridad
constexpr unsigned long Limite_Sensor_Sin_Datos_ms = 10000; // sin lecturas válidas -> salidas apagadas
constexpr unsigned long Tiempo_Minimo_Rele_ms = 10000;      // protege el relé de conmutaciones rápidas
constexpr unsigned long Rampa_Calentador_ms = 1500;         // arranque suave del foco: 0 -> 100 % en este tiempo

// ============================================================
// PARÁMETROS AJUSTABLES DESDE LA INTERFAZ (se guardan en memoria flash)
// ============================================================
float Setpoint = 37.5;                     // °C
float Setpoint_Humedad = 60.0;             // %HR
float Histeresis_Humedad = 3.0;            // ±%HR alrededor del setpoint
float Temperatura_Maxima_Seguridad = 40.0; // °C: por encima se apaga el calentador
float Kp_Temperatura = 0;                  // se calcula en setup() si no hay valor guardado
float Ti_Temperatura = Tiempo_de_Subida_Sistema_Temperatura; // s
float Potencia_Ventilador_Pct = 50.0;      // % de PWM del ventilador en modo automático

struct Parametro {
  const char* k;       // clave (formulario, JSON y Preferences)
  const char* nombre;
  const char* unidad;
  float min, max, paso;
  float* valor;
};

Parametro PARAMETROS[] = {
  {"sp",    "Setpoint temperatura",          "°C",  30.0, 40.0, 0.1,   &Setpoint},
  {"sph",   "Setpoint humedad",              "%",   30.0, 90.0, 1.0,   &Setpoint_Humedad},
  {"hist",  "Histéresis humedad (±)",        "%",    0.5, 10.0, 0.5,   &Histeresis_Humedad},
  {"tmax",  "Temperatura máxima (corte)",    "°C",  35.0, 45.0, 0.5,   &Temperatura_Maxima_Seguridad},
  {"kp",    "Kp temperatura",                "",   0.005,  0.5, 0.001, &Kp_Temperatura},
  {"ti",    "Ti temperatura",                "s",   20.0, 600.0, 1.0,  &Ti_Temperatura},
  {"vent",  "Potencia ventilador",           "%",    0.0, 100.0, 1.0,  &Potencia_Ventilador_Pct},
};
constexpr size_t N_PARAMETROS = sizeof(PARAMETROS) / sizeof(PARAMETROS[0]);

// ============================================================
// CONTROLADOR PID DE TEMPERATURA (forma de velocidad / incremental)
//
//   u_pid[k] = u_pid[k-1] + (Kp+Ki+Kd)·e[k] - (Kp+2Kd)·e[k-1] + Kd·e[k-2]
//   u[k]     = u_pid[k] + u_ff[k]          (normalizada 0..1)
//
// Anti-windup: u_pid se satura para que u quede dentro de [0, 1].
// La forma de velocidad permite cambiar Kp/Ti en marcha sin saltos en la salida.
// ============================================================
struct Controlador_PID {
  float Kpd = 0, Kid = 0, Kdd = 0; // ganancias discretas
  float e[3] = {0, 0, 0};          // e[k], e[k-1], e[k-2]
  float u_pid = 0;                 // parte PID acumulada
  float u_ff = 0;                  // feed-forward
  float u = 0;                     // salida total 0..1
};

Controlador_PID PID_Temperatura;

// Kp por la regla de sintonía original (se usa como valor por defecto)
float Kp_Sintonia(float Tau, float Retardo_sys, float Retardo_Sensor, float Ganancia_Planta)
{
  return (Tau * 0.6) / (Ganancia_Planta * (Retardo_Sensor + Retardo_sys + Tiempo_de_Muestreo) * 2.0);
}

void Aplicar_Ganancias_PID(Controlador_PID &pid, float Kp, float Ti, float Td = 0.0f)
{
  pid.Kpd = Kp;
  pid.Kid = (Kp * Tiempo_de_Muestreo) / Ti;
  pid.Kdd = (Kp * Td) / Tiempo_de_Muestreo;
}

void Reiniciar_PID(Controlador_PID &pid)
{
  pid.e[0] = pid.e[1] = pid.e[2] = 0;
  pid.u_pid = pid.u = 0;
}

void Calculo_PID(Controlador_PID &pid, float sp, float pv)
{
  pid.e[0] = sp - pv;
  const float du = pid.e[0] * (pid.Kpd + pid.Kid + pid.Kdd) -
                   pid.e[1] * (pid.Kpd + 2 * pid.Kdd) +
                   pid.e[2] * pid.Kdd;

  pid.u_pid = constrain(pid.u_pid + du, -pid.u_ff, 1.0f - pid.u_ff);
  pid.u = constrain(pid.u_pid + pid.u_ff, 0.0f, 1.0f);

  pid.e[2] = pid.e[1];
  pid.e[1] = pid.e[0];
}

// ============================================================
// SENSORES DHT22
// ============================================================
// Lector propio del DHT22. La librería de Adafruit apaga las interrupciones durante
// toda la trama y, si la señal llega con ruido, espera hasta 80 pulsos con timeouts
// de decenas de ms cada uno en el S3: >300 ms sin interrupciones y el watchdog
// reinicia el chip. Aquí cada pulso tiene un límite de 100 µs y la lectura se
// abandona al primer fallo, así la sección crítica dura ~5 ms como máximo.
portMUX_TYPE muxDHT = portMUX_INITIALIZER_UNLOCKED;

// Espera mientras el pin esté en 'nivel'; devuelve la duración en µs o -1 si excede max_us
static inline int32_t DHT_Esperar(uint8_t pin, int nivel, uint32_t max_us) {
  const uint32_t t0 = micros();
  while (digitalRead(pin) == nivel) {
    if (micros() - t0 > max_us) return -1;
  }
  return micros() - t0;
}

bool Leer_DHT22(uint8_t pin, float &T, float &H) {
  uint8_t d[5] = {0, 0, 0, 0, 0};

  // Señal de inicio: LOW ~2 ms (fuera de la sección crítica, se permite ceder la CPU)
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  vTaskDelay(pdMS_TO_TICKS(2));

  bool ok = true;
  portENTER_CRITICAL(&muxDHT);
  pinMode(pin, INPUT_PULLUP);
  // Respuesta del sensor: baja en 20-40 µs, LOW ~80 µs, HIGH ~80 µs
  if (DHT_Esperar(pin, HIGH, 100) < 0 || DHT_Esperar(pin, LOW, 100) < 0 || DHT_Esperar(pin, HIGH, 100) < 0) {
    ok = false;
  }
  // 40 bits: LOW ~50 µs + HIGH ~27 µs (0) o ~70 µs (1)
  for (int i = 0; ok && i < 40; i++) {
    if (DHT_Esperar(pin, LOW, 100) < 0) { ok = false; break; }
    const int32_t alto = DHT_Esperar(pin, HIGH, 100);
    if (alto < 0) { ok = false; break; }
    d[i / 8] <<= 1;
    if (alto > 45) d[i / 8] |= 1;
  }
  portEXIT_CRITICAL(&muxDHT);

  if (!ok) return false;
  if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return false;   // checksum

  H = ((d[0] << 8) | d[1]) * 0.1f;
  T = (((d[2] & 0x7F) << 8) | d[3]) * 0.1f;
  if (d[2] & 0x80) T = -T;
  return H <= 100.0f && T > -40.0f && T < 80.0f;
}

volatile float Point_Value_Humedad_Incubadora = NAN, Point_Value_Temperatura_Incubadora = NAN,
               Point_Value_Temperatura_Ambiental = NAN;
volatile unsigned long Ultima_Lectura_Incubadora_ms = 0, Ultima_Lectura_Ambiental_ms = 0;
portMUX_TYPE muxSensors = portMUX_INITIALIZER_UNLOCKED;

void Lectura_de_sensores(void *)
{
  TickType_t Ultimo = xTaskGetTickCount();
  for (;;)
  {
    float T_inc = NAN, H_inc = NAN, T_amb = NAN, H_amb = NAN;
    if (!Leer_DHT22(Sensor_DHT22_Sistema, T_inc, H_inc)) T_inc = H_inc = NAN;
    if (!Leer_DHT22(Sensor_DHT22_Ambiental, T_amb, H_amb)) T_amb = NAN;
    unsigned long ahora = millis();

    portENTER_CRITICAL(&muxSensors);
    if (!isnan(T_inc) && !isnan(H_inc)) {
      Point_Value_Temperatura_Incubadora = T_inc;
      Point_Value_Humedad_Incubadora = H_inc;
      Ultima_Lectura_Incubadora_ms = ahora;
    }
    if (!isnan(T_amb)) {
      Point_Value_Temperatura_Ambiental = T_amb;
      Ultima_Lectura_Ambiental_ms = ahora;
    }
    portEXIT_CRITICAL(&muxSensors);

    vTaskDelayUntil(&Ultimo, pdMS_TO_TICKS(Tiempo_de_Muestreo * 1000));
  }
}

// ============================================================
// ACTUADORES: calentador (BTS7960, PWM) y humidificador (relé, on/off)
// ============================================================
bool Rele_Humedad_Encendido = false;
unsigned long Ultimo_Cambio_Rele_ms = 0;

int PWM_Calentador_Actual = 0;   // duty realmente aplicado al foco (0..PWM_MAXIMO)
int PWM_Calentador_Objetivo = 0; // duty pedido por el control; la rampa lo alcanza poco a poco

void Escribir_PWM_Calentador(int velocidad) {
  PWM_Calentador_Actual = velocidad;
  ledcWrite(RPWM_Calentador, velocidad);
}

// Fija el duty deseado del foco. Bajar es inmediato (seguridad);
// subir lo hace Actualizar_Rampa_Calentador() con arranque suave.
void Controlar_Calentador_BTS7960(int velocidad) {
  velocidad = constrain(velocidad, 0, PWM_MAXIMO);
  PWM_Calentador_Objetivo = velocidad;
  if (velocidad < PWM_Calentador_Actual) Escribir_PWM_Calentador(velocidad);
}

// Arranque suave: el filamento frío del halógeno consume ~10 veces su corriente
// nominal; un salto de 0 a 100 % dispara la protección de la fuente. Se llama en loop().
void Actualizar_Rampa_Calentador() {
  static unsigned long ultimo = 0;
  const unsigned long ahora = millis();
  if (PWM_Calentador_Actual >= PWM_Calentador_Objetivo) { ultimo = ahora; return; }

  const int paso = (ahora - ultimo) * PWM_MAXIMO / Rampa_Calentador_ms;
  if (paso < 1) return;            // aún no toca subir: se acumula el tiempo
  ultimo = ahora;
  Escribir_PWM_Calentador(min(PWM_Calentador_Actual + paso, PWM_Calentador_Objetivo));
}

void Escribir_Rele_Humedad(bool encender) {
  if (encender != Rele_Humedad_Encendido) Ultimo_Cambio_Rele_ms = millis();
  Rele_Humedad_Encendido = encender;
  digitalWrite(Rele_Humedad, (encender == Rele_Activo_En_Alto) ? HIGH : LOW);
}

void Apagar_Actuadores() {
  Controlar_Calentador_BTS7960(0);
  Escribir_Rele_Humedad(false);
}

// Ventilador por PWM en ENB. Desde parado arranca con un empujón a Arranque_Ventilador_Pct
// (un motor parado puede no arrancar con poco PWM). Pasado Empujon_Ventilador_ms baja a la
// potencia de trabajo si es menor, o sube en rampa si es mayor. Bajar es inmediato.
// Se llama en loop().
constexpr int FREQ_VENTILADOR = 20000;            // Hz
constexpr float Arranque_Ventilador_Pct = 50.0f;  // % del empujón de arranque
constexpr unsigned long Empujon_Ventilador_ms = 1000; // duración mínima del empujón
constexpr unsigned long Rampa_Ventilador_ms = 2000;   // 0 -> 100 % en este tiempo
int Ventilador_Duty = 0;              // duty de trabajo pedido (0..PWM_MAXIMO)
int Ventilador_Duty_Aplicado = 0;     // duty que realmente tiene ENB
bool Ventilador_Empujando = false;    // dentro del empujón de arranque
unsigned long Inicio_Empujon_ms = 0;

void Aplicar_Ventilador(int duty) {
  Ventilador_Duty_Aplicado = duty;
  ledcWrite(ENB_Ventilador, duty);
}

void Escribir_Ventilador(bool encender, float potencia = Potencia_Ventilador_Pct / 100.0f) {
  digitalWrite(IN3_Ventilador, HIGH);
  const int duty = encender ? (int)lroundf(constrain(potencia, 0.0f, 1.0f) * PWM_MAXIMO) : 0;
  Ventilador_Duty = duty;
  if (duty == 0) {
    Ventilador_Empujando = false;
    Aplicar_Ventilador(0);
  } else if (Ventilador_Duty_Aplicado == 0) {
    // venía parado: empujón de arranque
    Ventilador_Empujando = true;
    Inicio_Empujon_ms = millis();
    Aplicar_Ventilador(lroundf(Arranque_Ventilador_Pct / 100.0f * PWM_MAXIMO));
  } else if (!Ventilador_Empujando && duty < Ventilador_Duty_Aplicado) {
    Aplicar_Ventilador(duty);
  }
  // subir (o terminar el empujón) lo hace Actualizar_Ventilador()
}

void Actualizar_Ventilador() {
  static unsigned long ultimo = 0;
  const unsigned long ahora = millis();
  if (Ventilador_Empujando) {
    if (ahora - Inicio_Empujon_ms < Empujon_Ventilador_ms) { ultimo = ahora; return; }
    Ventilador_Empujando = false;
    if (Ventilador_Duty < Ventilador_Duty_Aplicado) Aplicar_Ventilador(Ventilador_Duty);
  }
  if (Ventilador_Duty_Aplicado >= Ventilador_Duty) { ultimo = ahora; return; }

  const int paso = (ahora - ultimo) * PWM_MAXIMO / Rampa_Ventilador_ms;
  if (paso < 1) return;
  ultimo = ahora;
  Aplicar_Ventilador(min(Ventilador_Duty_Aplicado + paso, Ventilador_Duty));
}

// ============================================================
// MODO MANUAL (pestaña de depuración)
// El PID y el on/off de humedad se pausan; las salidas las fija la interfaz.
// Se conservan las protecciones: corte del foco por sobretemperatura o falla
// del sensor, tiempo mínimo entre conmutaciones del relé y arranque suave.
// Si la pestaña deja de comunicarse, se vuelve solo al modo automático.
// ============================================================
constexpr unsigned long Timeout_Manual_ms = 60000;

bool Modo_Manual = false;
unsigned long Ultimo_Latido_Manual_ms = 0;
struct {
  bool foco_on = false;  float foco_pct = 0;
  bool vent_on = true;   float vent_pct = 50.0f;
  bool rele_on = false;
} Manual;

bool Falla_Sensor = true;
bool Sobretemperatura = false;   // T_inc >= Temperatura_Maxima_Seguridad: foco forzado a 0

void Aplicar_Manual() {
  const bool foco_bloqueado = Falla_Sensor || Sobretemperatura;
  Controlar_Calentador_BTS7960((Manual.foco_on && !foco_bloqueado)
                               ? (int)lroundf(Manual.foco_pct / 100.0f * PWM_MAXIMO) : 0);
  Escribir_Ventilador(Manual.vent_on, Manual.vent_pct / 100.0f);
  if (Manual.rele_on != Rele_Humedad_Encendido && millis() - Ultimo_Cambio_Rele_ms >= Tiempo_Minimo_Rele_ms)
    Escribir_Rele_Humedad(Manual.rele_on);
}

// Botón virtual de encendido (interfaz web). Se guarda en flash para que
// tras un corte de luz el sistema vuelva al mismo estado.
bool Sistema_Encendido = true;

// Lazos habilitados (interruptores del Scope, se guardan en flash).
// Deshabilitar un lazo deja su actuador apagado: temperatura -> foco en 0, humedad -> relé abierto.
bool Lazo_Temperatura_On = true;
bool Lazo_Humedad_On = true;

// Control on/off con histéresis:
//   H <= SP - hist  -> enciende     H >= SP + hist  -> apaga     entre ambos -> mantiene
void Control_OnOff_Humedad(float H)
{
  bool deseado = Rele_Humedad_Encendido;
  if (H <= Setpoint_Humedad - Histeresis_Humedad) deseado = true;
  else if (H >= Setpoint_Humedad + Histeresis_Humedad) deseado = false;

  if (deseado != Rele_Humedad_Encendido && millis() - Ultimo_Cambio_Rele_ms >= Tiempo_Minimo_Rele_ms)
    Escribir_Rele_Humedad(deseado);
}

// ============================================================
// FEED-FORWARD DE TEMPERATURA (entrada estacionaria estimada con el ambiente)
// ============================================================
void FeedForward(float T_amb, bool ambiente_valido)
{
  PID_Temperatura.u_ff = ambiente_valido
      ? constrain(0.3f * (Setpoint - T_amb) / (float)K_Temperatura, 0.0f, 1.0f)
      : 0.0f;
}

// ============================================================
// INTERFAZ WEB (incrustada en el firmware)
// ============================================================
const char PAGINA_WIFI[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0">
<title>S.A.D.I · Conexión WiFi</title>
<link rel="icon" type="image/png" href="/favicon.png">
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{background:#0f172a;color:#e2e8f0;font-family:"Segoe UI",system-ui,-apple-system,Roboto,sans-serif;min-height:100vh;padding:16px;display:flex;justify-content:center}
.app{width:100%;max-width:1200px;display:flex;flex-direction:column;gap:12px}
header{display:flex;flex-wrap:wrap;gap:8px;justify-content:space-between;align-items:center;padding:12px 16px;background:#1e293b;border-radius:16px}
header h1{font-size:1.1rem;color:#38bdf8;letter-spacing:.5px}
.head-top{display:flex;align-items:center;gap:16px;flex-wrap:wrap}
.nav{display:flex;gap:8px;flex-wrap:wrap}
.nav a{padding:8px 14px;border-radius:10px;background:#334155;color:#e2e8f0;text-decoration:none;font-size:.8rem;font-weight:700;white-space:nowrap}
.nav a:hover{background:#475569}.nav a.act{background:#0284c7;color:#fff}
.status{background:#ef4444;color:#fff;padding:4px 12px;border-radius:20px;font-size:.72rem;font-weight:600}
.status.ok{background:#22c55e}.status.wait{background:#f59e0b}
.grid{display:grid;gap:12px;grid-template-columns:1fr;grid-template-areas:"welcome" "estado" "form" "features"}
@media(min-width:900px){.grid{grid-template-columns:minmax(0,1fr) minmax(0,1fr);grid-template-areas:"welcome estado" "form features";align-items:stretch}}
.box{background:#1e293b;border-radius:16px;padding:16px}
.welcome{grid-area:welcome;border-left:4px solid #38bdf8}
.logo-full{display:block;width:160px;height:160px;margin:4px auto 14px}
.welcome .nombre-completo{font-size:.95rem;color:#e2e8f0;margin-bottom:8px;line-height:1.4}
.welcome .nombre-completo strong{color:#38bdf8}
.welcome h2{font-size:1rem;font-weight:700;color:#38bdf8;margin-bottom:8px;line-height:1.3}
.welcome p{font-size:.85rem;color:#94a3b8;line-height:1.5}.welcome p strong{color:#e2e8f0}
.estado{grid-area:estado;display:flex;flex-direction:column;gap:10px}
.animales{flex:1;display:flex;align-items:center;justify-content:center;padding:8px 0 0;min-height:90px}
.animales img{display:block;width:335px;max-width:100%;height:auto}
.info-box{display:flex;justify-content:space-between;align-items:center;background:#0f172a;border-radius:12px;padding:12px 14px}
.info-box .left{font-size:.88rem;color:#94a3b8}
.info-box .estado-texto{margin-top:4px;font-size:.78rem;color:#38bdf8;font-weight:600}
.info-box .total{font-size:1.35rem;font-weight:700;color:#38bdf8}
.cards{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
.card{background:#0f172a;border-radius:12px;padding:12px 6px;text-align:center}
.card .number{font-size:1rem;font-weight:700;color:#38bdf8;margin-bottom:2px;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.card .number.small{font-size:.95rem;color:#34d399}
.card .label{font-size:.8rem;color:#94a3b8}
.form{grid-area:form}
.panel-header{display:flex;justify-content:space-between;align-items:center;font-size:.95rem;font-weight:600;color:#38bdf8;margin-bottom:12px}
.panel-header .badge{background:#334155;color:#94a3b8;padding:2px 8px;border-radius:12px;font-size:.72rem;font-weight:600}
label.campo{display:block;font-size:.75rem;text-transform:uppercase;letter-spacing:.5px;color:#94a3b8;margin:6px 0 4px;font-weight:600}
select,input[type=password],input[type=text]{width:100%;padding:11px 12px;border-radius:10px;border:1px solid #334155;background:#0f172a;color:#e2e8f0;font-size:.9rem;margin-bottom:12px;outline:none}
select:focus,input:focus{border-color:#38bdf8}
.fila-pass{position:relative}
.ver-pass{position:absolute;right:10px;top:8px;background:none;border:none;color:#64748b;font-size:.7rem;font-weight:600;cursor:pointer;padding:6px}
.botones{display:flex;gap:10px;flex-wrap:wrap}
.btn-wp{flex:1 1 180px;border:none;padding:12px;border-radius:12px;font-weight:700;font-size:.9rem;cursor:pointer;transition:.15s}
.btn-wp.add{background:#0284c7;color:#fff}.btn-wp.add:hover{background:#0ea5e9}
.btn-wp.ghost{background:#334155;color:#e2e8f0}.btn-wp.ghost:hover{background:#475569}
.btn-wp:active{transform:scale(.97);opacity:.9}
.btn-wp:disabled{background:#475569;opacity:.7;cursor:default}
.features{grid-area:features}
.features h3{font-size:.95rem;font-weight:600;color:#38bdf8;margin-bottom:6px}
.feature{display:flex;gap:10px;align-items:flex-start;padding:10px 0;border-bottom:1px solid #334155;font-size:.82rem;color:#94a3b8;line-height:1.4}
.feature:last-child{border-bottom:none;padding-bottom:0}
.feature .ico{flex:0 0 1.6em;text-align:center;font-size:1rem;line-height:1.2}
.feature strong{display:block;color:#e2e8f0}
.log{font-size:.78rem;margin-bottom:12px;min-height:1em}.log .ok{color:#34d399}.log .err{color:#f87171}
.footnote{font-size:.72rem;color:#64748b;text-align:center;padding:4px 0}
.footnote a{color:#38bdf8;text-decoration:none}
@media(max-width:640px){
  body{padding:10px}
  header{flex-direction:column;align-items:stretch;gap:10px}
  .head-top{justify-content:space-between}
  .nav a{flex:1;text-align:center;padding:10px 6px}
}
.marca{display:flex;align-items:center;gap:12px;margin:0}
.marca img{height:40px;width:auto;display:block}
.marca span{font-size:1rem;color:#94a3b8;font-weight:600;padding-left:12px;border-left:1px solid #334155;letter-spacing:.5px}
@media(max-width:640px){.marca img{height:30px}.marca{gap:8px}.marca span{padding-left:8px;font-size:.9rem}}
</style>
</head>
<body>
<div class="app">
  <header>
    <div class="head-top"><h1 class="marca"><img src="/logo.png" alt="S.A.D.I" width="168" height="40"><span>WiFi</span></h1><div class="status wait" id="status">SIN CONEXIÓN</div></div>
    <nav class="nav"><a href="/scope">📈 Scope</a><a href="/registro">📋 Registro</a><a href="/depuracion">🛠️ Depuración</a><a href="/wifi" class="act">📶 WiFi</a></nav>
  </header>
  <div class="grid">
    <div class="box welcome">
      <img class="logo-full" src="/logo_completo.png" alt="Logo S.A.D.I · Sistema Adaptativo de Incubación" width="160" height="160">
      <h2>Bienvenido al sistema incubador S.A.D.I</h2>
      <p class="nombre-completo"><strong>S</strong>istema <strong>A</strong>daptativo de <strong>I</strong>ncubación para el Control <strong>D</strong>igital de Temperatura y Humedad Relativa</p>
      <p>Control PID de temperatura y control on/off de humedad.</p>
      <p style="margin-top:8px">Para comenzar, selecciona la red WiFi a la que se conectará el sistema incubador.</p>
    </div>
    <div class="box estado">
      <div class="info-box">
        <div class="left">
          <div>Paso: <strong>1 de 2</strong></div>
          <div class="estado-texto" id="estadoModo">Modo configuración (AP)</div>
        </div>
        <div class="total">WiFi</div>
      </div>
      <div class="cards">
        <div class="card"><div class="number" id="estadoRed">--</div><div class="label">Red</div></div>
        <div class="card"><div class="number small" id="numRedes">0</div><div class="label">Redes</div></div>
        <div class="card"><div class="number small" id="modoAP">AP</div><div class="label">Modo</div></div>
      </div>
      <div class="animales"><img src="/animales.png" alt="Cachora y cocodrilo" width="335" height="70"></div>
    </div>
    <div class="box form">
      <div class="panel-header">Red WiFi <span class="badge">ESP32-S3</span></div>
      <form id="configForm">
        <label class="campo" for="ssid">Red disponible</label>
        <select id="ssid" required><option value="">Buscando redes...</option></select>
        <label class="campo" for="password">Contraseña</label>
        <div class="fila-pass">
          <input type="password" id="password" placeholder="••••••••  (vacío si la red es abierta)" autocomplete="off">
          <button type="button" class="ver-pass" id="verPass">VER</button>
        </div>
        <div class="log" id="log"></div>
        <div class="botones">
          <button type="submit" class="btn-wp add" id="btnGuardar">Guardar y conectar</button>
          <button type="button" class="btn-wp ghost" id="btnEscanear">Volver a escanear</button>
        </div>
      </form>
    </div>
    <div class="box features">
      <h3>¿Qué hace el sistema S.A.D.I?</h3>
      <div class="feature"><div class="ico">🌡️</div><div class="txt"><strong>Monitoreo de condiciones</strong>Seguimiento de la temperatura y humedad dentro de la incubadora.</div></div>
      <div class="feature"><div class="ico">👁️</div><div class="txt"><strong>Seguimiento en tiempo real</strong>Gráfica en vivo (Scope) de temperatura, humedad, error, salida PID y estado del humidificador.</div></div>
      <div class="feature"><div class="ico">📍</div><div class="txt"><strong>Control</strong>PID con feed-forward para el foco calentador y on/off con histéresis para el humidificador.</div></div>
      <div class="feature"><div class="ico">⚠️</div><div class="txt"><strong>Aviso de fallas</strong>Si un sensor deja de responder, el sistema apaga los actuadores y lo indica en el Scope.</div></div>
    </div>
  </div>
  <div class="footnote">S.A.D.I · Instituto Tecnológico de Culiacán · Control Digital · <a href="/scope">Scope</a></div>
</div>
<script>
const $=id=>document.getElementById(id);
const statusEl=$('status'),selectEl=$('ssid'),passwordEl=$('password'),btnGuardar=$('btnGuardar'),
      btnEscanear=$('btnEscanear'),verPassBtn=$('verPass'),logEl=$('log'),estadoModoEl=$('estadoModo'),
      numRedesEl=$('numRedes'),estadoRedEl=$('estadoRed'),modoAPEl=$('modoAP'),formEl=$('configForm');
function log(msg,tipo){logEl.innerHTML='';const d=document.createElement('div');if(tipo)d.className=tipo;d.textContent=msg;logEl.appendChild(d);}
function setStatus(t,c){statusEl.textContent=t;statusEl.className='status'+(c?' '+c:'');}
let escaneando=false;
const enPortal=location.hostname==='192.168.4.1';
// Red actual del S.A.D.I: nombre, IP e intensidad de señal
function senal(rssi){return rssi>=-55?'excelente':rssi>=-67?'buena':rssi>=-75?'regular':'débil';}
function mostrarConexion(c){
  if(c&&c.ssid){
    estadoRedEl.textContent=c.ssid;estadoRedEl.title=c.ssid;
    estadoModoEl.textContent='Conectado a "'+c.ssid+'" · IP '+c.ip+' · señal '+senal(c.rssi)+' ('+c.rssi+' dBm)';
    modoAPEl.textContent='STA';
  }else{
    estadoRedEl.textContent='—';estadoRedEl.title='';
    estadoModoEl.textContent=enPortal?'Modo configuración (AP): sin red':'Sin conexión a la red WiFi';
    modoAPEl.textContent=enPortal?'AP':'STA';
  }
}
function mostrarRedes(d,nuevo){
  if('conectado' in d)mostrarConexion(d.conectado);
  const previa=selectEl.value;
  const redes=Array.isArray(d.redes)?d.redes.filter((s,i,a)=>Boolean(s)&&a.indexOf(s)===i):[];
  selectEl.innerHTML='';
  if(redes.length===0){selectEl.innerHTML='<option value="">No se encontraron redes</option>';numRedesEl.textContent='0';
    log('⚠️ No se detectaron redes. Presiona "Volver a escanear".','err');setStatus('SIN REDES');return;}
  redes.forEach(s=>{const op=document.createElement('option');op.value=s;op.textContent=s;selectEl.appendChild(op);});
  if(redes.includes(previa))selectEl.value=previa;
  else if(d.conectado&&redes.includes(d.conectado.ssid))selectEl.value=d.conectado.ssid;
  numRedesEl.textContent=String(redes.length);
  if(nuevo&&d.codigo<0)log('⚠️ El escaneo falló; se muestra la lista anterior ('+redes.length+'). Intenta de nuevo.','err');
  else if(nuevo&&d.codigo===0)log('⚠️ El escaneo no encontró redes; se muestra la lista anterior.','err');
  else log('📶 '+redes.length+' red(es) encontradas.','ok');
  setStatus('LISTO','ok');
}
// nuevo=false: lista guardada.  nuevo=true: escaneo en el ESP32 y se consulta hasta que termina.
function cargarRedes(nuevo){
  if(escaneando)return;escaneando=true;btnEscanear.disabled=true;
  setStatus('ESCANEANDO','wait');if(nuevo)log('⏳ Buscando redes (unos segundos)...');
  const t0=Date.now();
  const fin=()=>{escaneando=false;btnEscanear.disabled=false;};
  const pedir=url=>fetch(url,{cache:'no-store'}).then(r=>r.json()).then(d=>{
    if(d.escaneando&&Date.now()-t0<20000){setTimeout(()=>pedir('/escanear'),800);return;}
    mostrarRedes(d,nuevo);fin();
    if(!nuevo&&!(d.redes&&d.redes.length))cargarRedes(true); // lista vacía al abrir: escanear solo
  }).catch(()=>{
    if(Date.now()-t0<20000){setTimeout(()=>pedir('/escanear'),1500);return;}
    log('❌ No se pudo obtener la lista de redes.','err');setStatus('ERROR');fin();});
  pedir('/escanear'+(nuevo?'?nuevo=1':''));
}
formEl.addEventListener('submit',e=>{
  e.preventDefault();
  const ssid=selectEl.value.trim(),pass=passwordEl.value;
  if(!ssid){log('⚠️ Selecciona una red WiFi.','err');return;}
  btnGuardar.disabled=true;btnGuardar.textContent='Conectando...';setStatus('CONECTANDO','wait');
  estadoModoEl.textContent='Conectando a '+ssid;log('🔗 Conectando a "'+ssid+'"...');
  fetch('/guardar',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body:'ssid='+encodeURIComponent(ssid)+'&password='+encodeURIComponent(pass)})
  .then(r=>r.text()).then(resp=>{
    if(resp.includes('✅')){log(resp+' Conéctate a tu red y abre http://sadi.local/scope','ok');setStatus('GUARDADO','ok');
      estadoModoEl.textContent='Red guardada, reiniciando';modoAPEl.textContent='STA';estadoRedEl.textContent=ssid.substring(0,6);}
    else{log('❌ '+resp,'err');setStatus('ERROR');estadoModoEl.textContent='Verifica la contraseña';
      btnGuardar.disabled=false;btnGuardar.textContent='Guardar y conectar';}
  }).catch(()=>{log('❌ No hubo respuesta del S.A.D.I. Intenta de nuevo.','err');setStatus('ERROR');
    btnGuardar.disabled=false;btnGuardar.textContent='Guardar y conectar';});
});
verPassBtn.addEventListener('click',()=>{const m=passwordEl.type==='password';passwordEl.type=m?'text':'password';verPassBtn.textContent=m?'OCULTAR':'VER';});
btnEscanear.addEventListener('click',()=>cargarRedes(true));
window.addEventListener('load',()=>{
  modoAPEl.textContent=enPortal?'AP':'STA';
  if(!enPortal)estadoModoEl.textContent='Consultando red actual...';
  cargarRedes(false);
  // Refresca la red actual y la señal cada 10 s (sin escanear de nuevo)
  setInterval(()=>{if(escaneando||btnGuardar.disabled)return;
    fetch('/escanear',{cache:'no-store'}).then(r=>r.json()).then(d=>{if('conectado' in d)mostrarConexion(d.conectado);}).catch(()=>{});},10000);
});
</script>
</body>
</html>)rawliteral";

const char PAGINA_SCOPE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>S.A.D.I · Scope</title>
<link rel="icon" type="image/png" href="/favicon.png">
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{background:#0f172a;color:#e2e8f0;font-family:"Segoe UI",system-ui,-apple-system,Roboto,sans-serif;min-height:100vh;padding:16px;display:flex;justify-content:center}
.app{width:100%;max-width:1200px;display:flex;flex-direction:column;gap:12px}
header{display:flex;flex-wrap:wrap;gap:8px;justify-content:space-between;align-items:center;padding:12px 16px;background:#1e293b;border-radius:16px}
header h1{font-size:1.1rem;color:#38bdf8;letter-spacing:.5px}
.status{display:flex;align-items:center;gap:8px;font-size:.8rem;color:#94a3b8}
.nav{display:flex;gap:8px;flex-wrap:wrap}
.nav a{padding:8px 14px;border-radius:10px;background:#334155;color:#e2e8f0;text-decoration:none;font-size:.8rem;font-weight:700;white-space:nowrap}
.nav a:hover{background:#475569}.nav a.act{background:#0284c7;color:#fff}
.dot{width:10px;height:10px;border-radius:50%;background:#ef4444;transition:.2s}
.dot.on{background:#22c55e}
.power{display:flex;align-items:center;gap:8px;padding:8px 16px;border-radius:20px;border:none;font-size:.8rem;font-weight:700;cursor:pointer;color:#fff;background:#475569;transition:.15s}
.power .led{width:10px;height:10px;border-radius:50%;background:#94a3b8}
.power.on{background:#15803d}.power.on .led{background:#86efac;box-shadow:0 0 6px #86efac}
.power.off{background:#7f1d1d}.power.off .led{background:#fca5a5}
.power.armado{background:#b45309}
.pwr{width:36px;height:36px;border-radius:10px;border:none;display:flex;align-items:center;justify-content:center;cursor:pointer;color:#e2e8f0;background:#334155;flex:0 0 auto}
.pwr svg{width:18px;height:18px}
.pwr.on{background:#15803d;color:#fff}
.pwr.off{background:#b91c1c;color:#fff}
.pwr.armado{background:#b45309;color:#fff}
.pwr:disabled{opacity:.5;cursor:default}
.lazos{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:10px}
.lazo{display:flex;justify-content:space-between;align-items:center;gap:12px;background:#0f172a;border-radius:12px;padding:10px 12px}
.lazo strong{display:block;font-size:.88rem}
.lazo span{font-size:.72rem;color:#94a3b8}
.lazo .power span{font-size:.8rem;color:#fff}
.power:disabled{opacity:.6;cursor:default}
.apagado{display:none;background:#334155;color:#e2e8f0;border-radius:12px;padding:10px 14px;font-size:.85rem;font-weight:600}
.apagado.show{display:block}
.falla{display:none;background:#7f1d1d;color:#fecaca;border-radius:12px;padding:10px 14px;font-size:.85rem;font-weight:600}
.falla.show{display:block}
.toolbar{display:flex;flex-direction:column;gap:10px;padding:10px 12px;background:#1e293b;border-radius:12px}
.chips,.tb-btns{display:flex;flex-wrap:wrap;gap:10px;align-items:center}
.tb-btns{padding-top:10px;border-top:1px solid #334155}
.ch{display:flex;align-items:center;gap:6px;padding:6px 12px;border-radius:20px;background:#0f172a;font-size:.78rem;cursor:pointer;user-select:none;border:1px solid #334155;transition:.15s}
.ch:hover{border-color:#38bdf8}.ch.off{opacity:.35}
.sw{width:12px;height:12px;border-radius:3px}
.spacer{flex:1}
.btn{padding:8px 14px;border-radius:10px;border:none;background:#334155;color:#e2e8f0;font-size:.78rem;font-weight:600;cursor:pointer;transition:.15s}
.btn:hover{background:#475569}.btn:active{transform:scale(.95)}
.btn:disabled{opacity:.5;cursor:default}
.btn.primary{background:#0284c7}.btn.primary:hover{background:#0ea5e9}
.btn.warn{background:#b45309}.btn.warn:hover{background:#d97706}
.scope-wrap{background:#1e293b;border-radius:16px;padding:12px;position:relative}
canvas{width:100%;height:min(55vh,460px);display:block;border-radius:8px;background:#060b14}
.overlay{position:absolute;inset:12px;display:flex;align-items:center;justify-content:center;background:#060b14;border-radius:8px;font-size:.9rem;color:#94a3b8;pointer-events:none;transition:opacity .3s}
.overlay.hidden{opacity:0}
.stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:10px}
.stat{background:#1e293b;border-radius:12px;padding:10px 14px}
.stat .label{font-size:.7rem;color:#94a3b8;text-transform:uppercase;letter-spacing:.5px;margin-bottom:4px}
.stat .value{font-size:1.15rem;font-weight:700;font-variant-numeric:tabular-nums}
.stat .value.editable{display:inline-block;cursor:pointer;padding:0 8px;margin-left:-8px;border-radius:8px;border:1px dashed #334155}
.stat .value.editable:hover{border-color:#38bdf8;background:#0f172a}
.panel{background:#1e293b;border-radius:16px;padding:14px 16px}
.panel h2{font-size:.95rem;color:#38bdf8;margin-bottom:4px}
.panel .sub{font-size:.75rem;color:#94a3b8;margin-bottom:12px}
.ajustes{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:10px}
.ajuste{background:#0f172a;border-radius:12px;padding:10px 12px;border:1px solid transparent}
.ajuste.cambiado{border-color:#f59e0b}
.aj-top{display:flex;justify-content:space-between;gap:8px;font-size:.8rem}
.aj-val{font-weight:700;font-variant-numeric:tabular-nums;color:#38bdf8}
.ajuste.cambiado .aj-val{color:#fbbf24}
.ajuste input[type=range]{width:100%;margin:8px 0 4px;accent-color:#38bdf8}
.aj-act{font-size:.7rem;color:#64748b;display:flex;justify-content:space-between}
.acciones{display:flex;flex-wrap:wrap;gap:10px;align-items:center;margin-top:12px}
.msg{font-size:.8rem}.msg.ok{color:#34d399}.msg.err{color:#f87171}
.confirm{position:fixed;inset:0;background:rgba(2,6,23,.7);display:flex;align-items:center;justify-content:center;z-index:10;padding:16px}
.confirm[hidden]{display:none}
.confirm-box{background:#1e293b;border:1px solid #f59e0b;border-radius:16px;padding:16px;width:100%;max-width:420px;max-height:90vh;overflow:auto;box-shadow:0 10px 40px rgba(0,0,0,.5)}
.confirm h3{font-size:1rem;color:#fbbf24;margin-bottom:10px}
.confirm ul{list-style:none;font-size:.85rem;margin-bottom:12px;background:#0f172a;border-radius:10px;padding:8px 12px}
.confirm li{padding:4px 0;font-variant-numeric:tabular-nums;border-bottom:1px solid #1e293b}
.confirm li:last-child{border-bottom:none}
.confirm .aviso{font-size:.78rem;color:#fca5a5;margin-bottom:12px}
.confirm-acc{display:flex;gap:10px;justify-content:flex-end;flex-wrap:wrap}
.confirm .msg{margin-bottom:10px}
.confirm .msg:empty{display:none}
.aj-val{cursor:pointer;padding:2px 8px;border-radius:8px;background:#1e293b;border:1px dashed #334155}
.aj-val:hover{border-color:#38bdf8}
.pad-bg{position:fixed;inset:0;background:rgba(2,6,23,.7);display:flex;align-items:center;justify-content:center;z-index:10;padding:16px}
.pad-bg[hidden]{display:none}
.pad{background:#1e293b;border-radius:16px;padding:14px;width:100%;max-width:300px;box-shadow:0 10px 40px rgba(0,0,0,.5)}
.pad h3{font-size:.9rem;color:#38bdf8;margin-bottom:2px}
.pad .rango{font-size:.7rem;color:#94a3b8;margin-bottom:8px}
.pad-disp{background:#060b14;border-radius:10px;padding:10px 12px;font-size:1.6rem;font-weight:700;text-align:right;font-variant-numeric:tabular-nums;min-height:52px;color:#e2e8f0;border:1px solid #334155;overflow:hidden}
.pad-disp.mal{border-color:#ef4444;color:#fca5a5}
.pad-err{font-size:.72rem;color:#f87171;min-height:1.1em;margin:4px 0 6px}
.pad-keys{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.pad-keys button{padding:14px 0;font-size:1.15rem;border-radius:10px;border:none;background:#334155;color:#e2e8f0;font-weight:600;cursor:pointer;touch-action:manipulation}
.pad-keys button:hover{background:#475569}.pad-keys button:active{transform:scale(.95)}
.pad-keys button:disabled{opacity:.3;cursor:default}
.pad-keys .ok{background:#0284c7}.pad-keys .ok:hover{background:#0ea5e9}
.pad-keys .cancel{background:#0f172a;border:1px solid #334155}
@media(max-width:640px){
  body{padding:10px}
  header{flex-direction:column;align-items:stretch;gap:10px}
  .head-top{justify-content:space-between}
  .nav a{flex:1;text-align:center;padding:10px 6px}
}
.head-top{display:flex;align-items:center;gap:16px;flex-wrap:wrap}
.marca{display:flex;align-items:center;gap:12px;margin:0}
.marca img{height:40px;width:auto;display:block}
.marca span{font-size:1rem;color:#94a3b8;font-weight:600;padding-left:12px;border-left:1px solid #334155;letter-spacing:.5px}
@media(max-width:640px){.marca img{height:30px}.marca{gap:8px}.marca span{padding-left:8px;font-size:.9rem}}
</style>
</head>
<body>
<div class="app">
  <header>
    <div class="head-top"><h1 class="marca"><img src="/logo.png" alt="S.A.D.I" width="168" height="40"><span>Scope</span></h1>
    <div class="status"><span class="dot" id="dot"></span><span id="statusText">Desconectado</span></div>
    <button class="pwr" id="btnPower" disabled title="Sistema" aria-label="Sistema"><svg viewBox="0 0 24 24" width="22" height="22" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round"><path d="M12 3v8"/><path d="M6.6 6.6a7.5 7.5 0 1 0 10.8 0"/></svg></button></div>
    <nav class="nav"><a href="/scope" class="act">📈 Scope</a><a href="/registro">📋 Registro</a><a href="/depuracion">🛠️ Depuración</a><a href="/wifi">📶 WiFi</a></nav>
  </header>
  <div class="apagado" id="apagado">🔌 Sistema apagado: foco, humidificador y ventilador desactivados. Los sensores siguen registrando.</div>
  <div class="apagado" id="manual" style="background:#78350f;color:#fde68a">🛠️ Modo manual activo: el PID y el control de humedad están pausados. <a href="/depuracion" style="color:#fff">Ir a Depuración</a></div>
  <div class="falla" id="falla">⚠️ Falla de sensor DHT22 de la incubadora: actuadores apagados.</div>
  <div class="toolbar" id="toolbar">
    <div class="chips" id="chips"></div>
    <div class="tb-btns">
      <button class="btn" id="btnPause">Pausar</button>
      <button class="btn" id="btnClear">Limpiar</button>
      <button class="btn primary" id="btnConnect">Desconectar</button>
    </div>
  </div>
  <div class="scope-wrap">
    <canvas id="scope"></canvas>
    <div class="overlay" id="overlay">Conectando...</div>
  </div>
  <div class="stats" id="stats"></div>

  <div class="panel">
    <h2>Lazos de control</h2>
    <div class="lazos" style="margin-top:10px">
      <div class="lazo"><div><strong>🌡️ Temperatura</strong><span>PID</span></div>
        <button class="power" id="btnLt" disabled><span class="led"></span><span>…</span></button></div>
      <div class="lazo"><div><strong>💧 Humedad</strong><span>On/Off</span></div>
        <button class="power" id="btnLh" disabled><span class="led"></span><span>…</span></button></div>
    </div>
  </div>

  <div class="panel">
    <h2>Ajustes del sistema</h2>
    <div class="sub">Mueve los deslizadores o toca el valor para escribirlo con el teclado numérico; nada cambia en la incubadora hasta que presionas <strong>Enviar datos</strong> y confirmas.</div>
    <div class="ajustes" id="ajustes"><div class="msg">Cargando configuración...</div></div>
    <div class="acciones">
      <button class="btn" id="btnRevertir">Restablecer</button>
      <button class="btn primary" id="btnEnviar">Enviar datos</button>
      <span class="msg" id="msgAjustes"></span>
    </div>
  </div>
</div>
<div class="confirm" id="confirm" hidden>
  <div class="confirm-box" role="dialog" aria-modal="true">
    <h3>¿Confirmas estos cambios?</h3>
    <ul id="listaCambios"></ul>
    <div class="aviso" id="avisoGanancias" hidden>⚠️ Cambiar Kp o Ti modifica la dinámica del lazo de temperatura y puede volverlo oscilatorio.</div>
    <div class="msg" id="msgConfirm"></div>
    <div class="confirm-acc">
      <button class="btn" id="btnCancelar">Cancelar</button>
      <button class="btn warn" id="btnConfirmar">Confirmar envío</button>
    </div>
  </div>
</div>
<div class="pad-bg" id="padBg" hidden>
  <div class="pad" role="dialog" aria-modal="true">
    <h3 id="padTit"></h3>
    <div class="rango" id="padRango"></div>
    <div class="pad-disp" id="padDisp"></div>
    <div class="pad-err" id="padErr"></div>
    <div class="pad-keys" id="padKeys">
      <button data-k="7">7</button><button data-k="8">8</button><button data-k="9">9</button>
      <button data-k="4">4</button><button data-k="5">5</button><button data-k="6">6</button>
      <button data-k="1">1</button><button data-k="2">2</button><button data-k="3">3</button>
      <button data-k="-" id="padNeg">±</button><button data-k="0">0</button><button data-k="." id="padDot">.</button>
      <button data-k="C">C</button><button data-k="B">⌫</button><button data-k="X" class="cancel">✕</button>
    </div>
    <div class="pad-keys" style="margin-top:8px;grid-template-columns:1fr"><button data-k="OK" class="ok">Aceptar</button></div>
  </div>
</div>
<script>
const WS_URL='ws://'+(location.hostname||'192.168.4.1')+':81';
const VENTANA=300;          // segundos visibles; lo más viejo que -300 s se descarta
const N=1600;               // capacidad: historial (1 Hz) + vivo (4 Hz) dentro de la ventana
const HUECO=3;              // s sin datos a partir de los que se corta la línea
const RECONEXION_MS=3000;
const CH=[
  {k:'sp',   name:'Setpoint T',     u:' °C', color:'#fbbf24', on:true, p:'sp'},
  {k:'pv',   name:'Temperatura',    u:' °C', color:'#38bdf8', on:true},
  {k:'sp2',  name:'Setpoint HR',    u:' %',  color:'#a78bfa', on:false, p:'sph'},
  {k:'pv2',  name:'Humedad',        u:' %',  color:'#FFA500', on:true},
  {k:'err',  name:'Error T',        u:' °C', color:'#ef4444', on:true},
  {k:'ctrl', name:'Salida PID T',   u:' %',  color:'#34d399', on:false},
  {k:'foco', name:'Foco halógeno',  u:' %',  color:'#f97316', on:true, fmt:v=>v>0?v.toFixed(0)+' %':'OFF'},
  {k:'rele', name:'Humidificador',  u:'',    color:'#f472b6', on:true, fmt:v=>v>0?'ON':'OFF'}
];
const $=id=>document.getElementById(id);
const canvas=$('scope'),ctx=canvas.getContext('2d'),overlay=$('overlay'),dot=$('dot'),statusText=$('statusText');
const btnPause=$('btnPause'),btnConnect=$('btnConnect'),toolbar=$('toolbar'),stats=$('stats'),falla=$('falla');
let head=0,count=0,paused=false,ws=null,manual=false,timer=null,dirty=true;

const tbuf=new Float64Array(N).fill(NaN);   // hora de llegada de cada muestra (s)
// Canales visibles: se recuerdan en este navegador (sobreviven recargas y reinicios del S.A.D.I)
const CLAVE_CANALES='sadi_scope_canales';
try{const g=JSON.parse(localStorage.getItem(CLAVE_CANALES)||'{}');CH.forEach(c=>{if(typeof g[c.k]==='boolean')c.on=g[c.k];});}catch(e){}
function guardarCanales(){try{const g={};CH.forEach(c=>{g[c.k]=c.on;});localStorage.setItem(CLAVE_CANALES,JSON.stringify(g));}catch(e){}}
CH.forEach(c=>{
  c.buf=new Float32Array(N).fill(NaN);
  const chip=document.createElement('div');chip.className='ch'+(c.on?'':' off');
  chip.innerHTML='<span class="sw" style="background:'+c.color+'"></span>'+c.name;
  chip.onclick=()=>{c.on=!c.on;chip.classList.toggle('off',!c.on);dirty=true;guardarCanales();};
  $('chips').appendChild(chip);
  const st=document.createElement('div');st.className='stat';
  st.innerHTML='<div class="label">'+c.name+'</div><div class="value" style="color:'+c.color+'">—</div>';
  stats.appendChild(st);c.val=st.querySelector('.value');
  if(c.p){c.val.classList.add('editable');c.val.title='Toca para cambiar el setpoint';
    c.val.onclick=()=>{const p=params.find(q=>q.k===c.p);if(p)abrirPad(p,true);else mensaje('Configuración aún no cargada.','err');};}
});

function setConn(on,txt){dot.classList.toggle('on',on);statusText.textContent=txt;overlay.classList.toggle('hidden',on);
  if(!on)overlay.textContent=txt;btnConnect.textContent=on||!manual?'Desconectar':'Conectar';}

function conectar(){
  clearTimeout(timer);manual=false;
  try{ws=new WebSocket(WS_URL);}catch(e){programar();return;}
  setConn(false,'Conectando...');
  ws.onopen=()=>setConn(true,'Conectado');
  ws.onmessage=ev=>{let d;try{d=JSON.parse(ev.data);}catch(e){return;}if(d.hist)cargarHistorial(d.hist);else agregar(d);};
  ws.onclose=()=>{ws=null;setConn(false,manual?'Desconectado — presiona Conectar':'Sin conexión — reintentando...');if(!manual)programar();};
  ws.onerror=()=>{if(ws)ws.close();};
}
function programar(){clearTimeout(timer);timer=setTimeout(conectar,RECONEXION_MS);}
btnConnect.onclick=()=>{if(ws||!manual){manual=true;clearTimeout(timer);if(ws)ws.close();setConn(false,'Desconectado — presiona Conectar');}else conectar();};
btnPause.onclick=()=>{paused=!paused;btnPause.textContent=paused?'Reanudar':'Pausar';};
function vaciar(){CH.forEach(c=>c.buf.fill(NaN));tbuf.fill(NaN);head=0;count=0;dirty=true;}
$('btnClear').onclick=vaciar;

// Guarda una muestra con su hora t (s) y descarta las que ya quedaron antes de -VENTANA
function empujar(d,t){
  CH.forEach(c=>{const v=d[c.k];c.buf[head]=(typeof v==='number')?v:NaN;});
  tbuf[head]=t;head=(head+1)%N;if(count<N)count++;
  while(count&&tbuf[(head-count+N)%N]<t-VENTANA)count--;
  dirty=true;
}

// ---------------- Botón de encendido ----------------
const btnPower=$('btnPower'),apagadoEl=$('apagado');
let encendido=null,armadoPower=null,cambiandoPower=false;
// El botón solo lleva el símbolo; el texto va en el tooltip y en aria-label
function powerTitulo(t){btnPower.title=t;btnPower.setAttribute('aria-label',t);}
function pintarPower(){
  if(armadoPower||cambiandoPower)return;
  btnPower.disabled=encendido===null;
  btnPower.className='pwr'+(encendido===null?'':encendido?' on':' off');
  powerTitulo(encendido===null?'Sistema …':encendido?'Sistema encendido · toca para apagar':'Sistema apagado · toca para encender');
  apagadoEl.classList.toggle('show',encendido===false);
}
function desarmarPower(){clearTimeout(armadoPower);armadoPower=null;pintarPower();}
// Dos toques para confirmar (confirm() no funciona en algunos navegadores de portal cautivo)
btnPower.onclick=()=>{
  if(encendido===null||cambiandoPower)return;
  if(!armadoPower){
    armadoPower=setTimeout(desarmarPower,4000);
    btnPower.className='pwr armado';
    powerTitulo(encendido?'¿Apagar? Toca otra vez':'¿Encender? Toca otra vez');
    return;
  }
  const quiero=!encendido;desarmarPower();
  cambiandoPower=true;btnPower.disabled=true;powerTitulo(quiero?'Encendiendo...':'Apagando...');
  fetch('/sistema',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'on='+(quiero?1:0)})
  .then(r=>r.json()).then(d=>{encendido=!!d.on;})
  .catch(()=>mensaje('❌ No hubo respuesta del S.A.D.I. El estado no cambió.','err'))
  .finally(()=>{cambiandoPower=false;pintarPower();});
};

// ---------------- Lazos de control (temperatura / humedad) ----------------
const LAZOS=[{k:'lt',b:$('btnLt'),v:null,armado:null,ocupado:false},{k:'lh',b:$('btnLh'),v:null,armado:null,ocupado:false}];
function pintarLazo(L){
  if(L.armado||L.ocupado)return;
  L.b.disabled=L.v===null;
  L.b.className='power'+(L.v===null?'':L.v?' on':' off');
  L.b.lastElementChild.textContent=L.v===null?'…':L.v?'Activo':'Inactivo';
}
LAZOS.forEach(L=>{
  L.b.onclick=()=>{
    if(L.v===null||L.ocupado)return;
    if(!L.armado){
      L.armado=setTimeout(()=>{L.armado=null;pintarLazo(L);},4000);
      L.b.className='power armado';L.b.lastElementChild.textContent=L.v?'¿Desactivar?':'¿Activar?';
      return;
    }
    clearTimeout(L.armado);L.armado=null;
    const quiero=!L.v;L.ocupado=true;L.b.disabled=true;L.b.lastElementChild.textContent='Enviando...';
    fetch('/sistema',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:L.k+'='+(quiero?1:0)})
    .then(r=>r.json()).then(d=>{LAZOS.forEach(o=>{if(typeof d[o.k]==='number')o.v=d[o.k]===1;});})
    .catch(()=>mensaje('❌ No hubo respuesta del S.A.D.I. El lazo no cambió.','err'))
    .finally(()=>{L.ocupado=false;LAZOS.forEach(pintarLazo);});
  };
});

function agregar(d){
  if(typeof d.on==='number'){encendido=d.on===1;pintarPower();}
  LAZOS.forEach(L=>{if(typeof d[L.k]==='number'){L.v=d[L.k]===1;pintarLazo(L);}});
  falla.classList.toggle('show',!!d.falla&&d.on!==0&&d.man!==1);
  $('manual').classList.toggle('show',d.man===1);
  CH.forEach(c=>{const v=(typeof d[c.k]==='number')?d[c.k]:NaN;c.val.textContent=isNaN(v)?'—':(c.fmt?c.fmt(v):v.toFixed(2)+c.u);});
  if(paused)return;
  empujar(d,performance.now()/1000);
}

// Historial que manda el S.A.D.I al conectar (últimos 300 s, la fila más reciente al final)
function cargarHistorial(h){
  if(paused||!h.d||!h.d.length)return;
  vaciar();
  const ahora=performance.now()/1000,n=h.d.length;
  h.d.forEach((fila,i)=>{
    const d={};h.k.forEach((k,j)=>{d[k]=fila[j];});
    empujar(d,ahora-h.age/1000-(n-1-i)*h.dt/1000);
  });
}

function dibujar(){
  requestAnimationFrame(dibujar);
  const dpr=window.devicePixelRatio||1,w=canvas.clientWidth,h=canvas.clientHeight;
  if(canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)){canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);dirty=true;}
  if(!dirty)return;dirty=false;
  ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
  // Referencia de tiempo: la muestra más reciente (0 s); se dibuja de -VENTANA a 0
  const tRef=count?tbuf[(head-1+N)%N]:0,tMin=tRef-VENTANA;
  let lo=Infinity,hi=-Infinity;
  CH.forEach(c=>{if(!c.on)return;for(let i=0;i<count;i++){const k=(head-count+i+N)%N;if(tbuf[k]<tMin)continue;const v=c.buf[k];if(!isNaN(v)){if(v<lo)lo=v;if(v>hi)hi=v;}}});
  if(lo===Infinity){lo=0;hi=50;}
  if(hi-lo<2){const m=(hi+lo)/2;lo=m-1;hi=m+1;}
  const pad=(hi-lo)*0.1;lo-=pad;hi+=pad;
  const L=48,R=8,T=8,B=26,pw=w-L-R,ph=h-T-B;
  const y=v=>T+(hi-v)/(hi-lo)*ph;
  ctx.font='11px system-ui,sans-serif';ctx.fillStyle='#64748b';ctx.strokeStyle='#1e293b';ctx.lineWidth=1;
  ctx.textAlign='right';ctx.textBaseline='middle';
  for(let i=0;i<=5;i++){const v=lo+(hi-lo)*i/5,yy=Math.round(y(v))+.5;
    ctx.beginPath();ctx.moveTo(L,yy);ctx.lineTo(w-R,yy);ctx.stroke();ctx.fillText(v.toFixed(1),L-6,yy);}
  for(let i=0;i<=10;i++){const xx=Math.round(L+pw*i/10)+.5;ctx.beginPath();ctx.moveTo(xx,T);ctx.lineTo(xx,h-B);ctx.stroke();}
  // Eje X: segundos respecto a la muestra más reciente (0 s = ahora)
  ctx.textBaseline='top';ctx.fillStyle='#64748b';
  for(let i=0;i<=10;i++){
    const xx=L+pw*i/10;ctx.textAlign=i===0?'left':i===10?'right':'center';
    ctx.fillText((i<10?-VENTANA*(10-i)/10:0)+' s',xx,h-B+6);
  }
  const xT=t=>L+pw*(t-tMin)/VENTANA;
  ctx.textAlign='right';ctx.textBaseline='middle';
  if(lo<0&&hi>0){ctx.strokeStyle='#334155';const y0=Math.round(y(0))+.5;ctx.beginPath();ctx.moveTo(L,y0);ctx.lineTo(w-R,y0);ctx.stroke();}
  ctx.lineWidth=2;ctx.lineJoin='round';
  CH.forEach(c=>{if(!c.on)return;ctx.strokeStyle=c.color;ctx.beginPath();let pen=false,tPrev=NaN;
    for(let i=0;i<count;i++){const k=(head-count+i+N)%N,t=tbuf[k],v=c.buf[k];
      if(t<tMin||isNaN(v)){pen=false;continue;}
      if(t-tPrev>HUECO)pen=false;tPrev=t;                  // hueco sin datos: no unir con línea
      const xx=xT(t),yy=y(v);if(pen)ctx.lineTo(xx,yy);else{ctx.moveTo(xx,yy);pen=true;}}
    ctx.stroke();});
}
window.addEventListener('resize',()=>{dirty=true;});

// ---------------- Ajustes del sistema ----------------
const ajustesEl=$('ajustes'),msgEl=$('msgAjustes'),confirmEl=$('confirm'),listaEl=$('listaCambios'),
      btnEnviar=$('btnEnviar'),btnConfirmar=$('btnConfirmar'),avisoG=$('avisoGanancias');
let params=[],enviando=false;
const decs=p=>{const s=String(p.step);return s.includes('.')?s.split('.')[1].length:0;};
const fmtP=(p,v)=>v.toFixed(decs(p))+(p.u?' '+p.u:'');
const nuevo=p=>parseFloat(p.input.value);
const cambiado=p=>Math.abs(nuevo(p)-p.v)>p.step/2;
function mensaje(t,c){[msgEl,$('msgConfirm')].forEach(e=>{e.textContent=t;e.className='msg'+(c?' '+c:'');});}

function construir(){
  ajustesEl.innerHTML='';
  params.forEach(p=>{
    const row=document.createElement('div');row.className='ajuste';
    row.innerHTML='<div class="aj-top"><span></span><span class="aj-val"></span></div>'+
      '<input type="range"><div class="aj-act"><span class="mn"></span><span class="ac"></span><span class="mx"></span></div>';
    row.querySelector('span').textContent=p.n;
    p.row=row;p.out=row.querySelector('.aj-val');p.act=row.querySelector('.ac');
    p.input=row.querySelector('input');
    p.input.min=p.min;p.input.max=p.max;p.input.step=p.step;p.input.value=p.v;
    row.querySelector('.mn').textContent=fmtP(p,p.min);row.querySelector('.mx').textContent=fmtP(p,p.max);
    p.input.oninput=()=>{pintar(p);confirmEl.hidden=true;};
    p.out.title='Toca para escribir el valor';p.out.onclick=()=>abrirPad(p);
    pintar(p);ajustesEl.appendChild(row);
  });
}
// ---------------- Teclado numérico ----------------
const padBg=$('padBg'),padDisp=$('padDisp'),padErr=$('padErr');
let padP=null,padTxt='',padEnviar=false;
function abrirPad(p,enviar){
  padP=p;padTxt='';padEnviar=!!enviar;
  $('padTit').textContent=p.n+(p.u?' ('+p.u+')':'');
  $('padRango').textContent='Rango: '+fmtP(p,p.min)+' a '+fmtP(p,p.max)+' · paso '+p.step+' · actual '+fmtP(p,p.v);
  $('padNeg').disabled=!(p.min<0);$('padDot').disabled=decs(p)===0;
  padMostrar();padBg.hidden=false;
}
function cerrarPad(){padBg.hidden=true;padP=null;}
function padMostrar(){
  const p=padP;padDisp.textContent=padTxt===''?nuevo(p).toFixed(decs(p)):padTxt;
  padDisp.style.color=padTxt===''?'#64748b':'';padErr.textContent='';padDisp.classList.remove('mal');
}
function padTecla(k){
  const p=padP;if(!p)return;
  if(k==='X'){cerrarPad();return;}
  if(k==='OK'){
    if(padTxt===''||padTxt==='-'||padTxt==='.'||padTxt==='-.'){cerrarPad();return;}
    let v=parseFloat(padTxt);
    if(isNaN(v)||v<p.min||v>p.max){padErr.textContent='Fuera de rango ('+fmtP(p,p.min)+' a '+fmtP(p,p.max)+')';padDisp.classList.add('mal');return;}
    v=parseFloat((Math.round((v-p.min)/p.step)*p.step+p.min).toFixed(decs(p)));
    v=Math.min(p.max,Math.max(p.min,v));
    const env=padEnviar;p.input.value=v;pintar(p);confirmEl.hidden=true;cerrarPad();
    if(env)btnEnviar.onclick();   // desde las lecturas: pasar directo a confirmar
    return;
  }
  if(k==='C')padTxt='';
  else if(k==='B')padTxt=padTxt.slice(0,-1);
  else if(k==='-'){if(p.min<0)padTxt=padTxt.startsWith('-')?padTxt.slice(1):'-'+padTxt;}
  else if(k==='.'){if(decs(p)>0&&!padTxt.includes('.'))padTxt=(padTxt===''||padTxt==='-'?padTxt+'0':padTxt)+'.';}
  else if(/^[0-9]$/.test(k)){
    const i=padTxt.indexOf('.');
    if(i>=0&&padTxt.length-i-1>=decs(p))return;      // no más decimales que el paso
    if(padTxt.replace(/[-.]/g,'').length>=8)return;
    padTxt=(padTxt==='0'?'':padTxt==='-0'?'-':padTxt)+k;
  }
  padMostrar();
}
$('padBg').addEventListener('click',e=>{if(e.target===padBg){cerrarPad();return;}const b=e.target.closest('button[data-k]');if(b&&!b.disabled)padTecla(b.dataset.k);});
document.addEventListener('keydown',e=>{
  if(padBg.hidden)return;
  const m={Enter:'OK',Escape:'X',Backspace:'B',Delete:'C',',':'.'};
  const k=m[e.key]||e.key;
  if(/^[0-9.\-]$/.test(k)||['OK','X','B','C'].includes(k)){e.preventDefault();padTecla(k);}
});

function pintar(p){p.out.textContent=fmtP(p,nuevo(p));p.act.textContent='actual: '+fmtP(p,p.v);p.row.classList.toggle('cambiado',cambiado(p));}
function actualizar(lista){lista.forEach(n=>{const p=params.find(q=>q.k===n.k);if(p){p.v=n.v;p.input.value=n.v;pintar(p);}});}

function cargarConfig(){
  fetch('/config').then(r=>r.json()).then(d=>{params=d.params;construir();mensaje('');})
  .catch(()=>{mensaje('No se pudo leer la configuración, reintentando...','err');setTimeout(cargarConfig,RECONEXION_MS);});
}
$('btnRevertir').onclick=()=>{params.forEach(p=>{p.input.value=p.v;pintar(p);});confirmEl.hidden=true;mensaje('');};
btnEnviar.onclick=()=>{
  const c=params.filter(cambiado);
  if(c.length===0){mensaje('No hay cambios que enviar.');confirmEl.hidden=true;return;}
  listaEl.innerHTML='';
  c.forEach(p=>{const li=document.createElement('li');li.textContent=p.n+': '+fmtP(p,p.v)+' → '+fmtP(p,nuevo(p));listaEl.appendChild(li);});
  avisoG.hidden=!c.some(p=>p.k==='kp'||p.k==='ti');
  confirmEl.hidden=false;mensaje('');
};
$('btnCancelar').onclick=()=>{if(!enviando){confirmEl.hidden=true;mensaje('');}};
confirmEl.addEventListener('click',e=>{if(e.target===confirmEl&&!enviando){confirmEl.hidden=true;mensaje('');}});
document.addEventListener('keydown',e=>{if(e.key==='Escape'&&!confirmEl.hidden&&!enviando){confirmEl.hidden=true;mensaje('');}});
btnConfirmar.onclick=()=>{
  if(enviando)return;
  const c=params.filter(cambiado);
  if(c.length===0){confirmEl.hidden=true;return;}
  enviando=true;btnConfirmar.disabled=btnEnviar.disabled=true;mensaje('Enviando...');
  fetch('/config',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body:c.map(p=>p.k+'='+encodeURIComponent(nuevo(p))).join('&')})
  .then(r=>r.json()).then(d=>{
    if(d.params)actualizar(d.params);
    if(d.ok){confirmEl.hidden=true;mensaje('✅ Datos aplicados y guardados en el S.A.D.I.','ok');}
    else mensaje('❌ '+(d.msg||'El S.A.D.I rechazó los datos.'),'err');
  }).catch(()=>mensaje('❌ No hubo respuesta del S.A.D.I. No se aplicó ningún cambio.','err'))
  .finally(()=>{enviando=false;btnConfirmar.disabled=btnEnviar.disabled=false;});
};

requestAnimationFrame(dibujar);
conectar();
cargarConfig();
</script>
</body>
</html>)rawliteral";

const char PAGINA_REGISTRO[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>S.A.D.I · Registro</title>
<link rel="icon" type="image/png" href="/favicon.png">
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{background:#0f172a;color:#e2e8f0;font-family:"Segoe UI",system-ui,-apple-system,Roboto,sans-serif;min-height:100vh;padding:16px;display:flex;justify-content:center}
.app{width:100%;max-width:1200px;display:flex;flex-direction:column;gap:12px}
header{display:flex;flex-wrap:wrap;gap:8px;justify-content:space-between;align-items:center;padding:12px 16px;background:#1e293b;border-radius:16px}
header h1{font-size:1.1rem;color:#38bdf8;letter-spacing:.5px}
.nav{display:flex;gap:8px;flex-wrap:wrap}
.nav a{padding:8px 14px;border-radius:10px;background:#334155;color:#e2e8f0;text-decoration:none;font-size:.8rem;font-weight:700;white-space:nowrap}
.nav a:hover{background:#475569}.nav a.act{background:#0284c7;color:#fff}
.panel{background:#1e293b;border-radius:16px;padding:14px 16px}
.bar{display:flex;flex-wrap:wrap;gap:10px;align-items:center}
.btn{padding:8px 14px;border-radius:10px;border:none;background:#334155;color:#e2e8f0;font-size:.78rem;font-weight:600;cursor:pointer;text-decoration:none}
.btn:hover{background:#475569}.btn.primary{background:#0284c7}.btn.danger{background:#b91c1c}
#info{font-size:.78rem;color:#94a3b8;margin-top:10px}
.wrap{max-height:65vh;overflow:auto;border-radius:10px}
table{border-collapse:collapse;width:100%;font-size:.8rem;font-variant-numeric:tabular-nums}
th,td{padding:7px 10px;border-bottom:1px solid #334155;text-align:left;white-space:nowrap}
th{background:#0f172a;color:#94a3b8;position:sticky;top:0;font-weight:600}
.ok{color:#34d399;font-weight:600}.warn{color:#fbbf24;font-weight:600}.err{color:#f87171;font-weight:600}
@media(max-width:640px){
  body{padding:10px}
  header{flex-direction:column;align-items:stretch;gap:10px}
  .head-top{justify-content:space-between}
  .nav a{flex:1;text-align:center;padding:10px 6px}
}
.head-top{display:flex;align-items:center;gap:16px;flex-wrap:wrap}
.marca{display:flex;align-items:center;gap:12px;margin:0}
.marca img{height:40px;width:auto;display:block}
.marca span{font-size:1rem;color:#94a3b8;font-weight:600;padding-left:12px;border-left:1px solid #334155;letter-spacing:.5px}
@media(max-width:640px){.marca img{height:30px}.marca{gap:8px}.marca span{padding-left:8px;font-size:.9rem}}
</style>
</head>
<body>
<div class="app">
  <header>
    <div class="head-top"><h1 class="marca"><img src="/logo.png" alt="S.A.D.I" width="168" height="40"><span>Registro</span></h1></div>
    <nav class="nav"><a href="/scope">📈 Scope</a><a href="/registro" class="act">📋 Registro</a><a href="/depuracion">🛠️ Depuración</a><a href="/wifi">📶 WiFi</a></nav>
  </header>
  <div class="panel">
    <div class="bar">
      <a class="btn primary" href="/download">⬇️ Descargar CSV</a>
      <a class="btn" href="/download?ant=1">⬇️ CSV anterior</a>
      <button class="btn" id="btnAct">🔄 Actualizar</button>
      <button class="btn danger" id="btnBorrar">🗑️ Borrar registro</button>
    </div>
    <p id="info">Cargando...</p>
  </div>
  <div class="panel">
    <div class="wrap">
      <table>
        <thead><tr><th>Fecha / tiempo</th><th>T inc (°C)</th><th>H inc (%)</th><th>T amb (°C)</th>
          <th>SP T (°C)</th><th>Salida PID (%)</th><th>Foco (%)</th><th>Humidificador</th><th>Estado</th></tr></thead>
        <tbody id="tbody"></tbody>
      </table>
    </div>
  </div>
</div>
<script>
const $=id=>document.getElementById(id);
const info=$('info'),tb=$('tbody'),btnBorrar=$('btnBorrar');
function cargar(){
  fetch('/api/data',{cache:'no-store'}).then(r=>r.text()).then(txt=>{
    const lines=txt.split('\n').filter(l=>l.length>0);
    tb.innerHTML='';
    for(let i=lines.length-1;i>=0;i--){
      const p=lines[i].split(',');if(p.length<9)continue;
      const tr=document.createElement('tr');
      p.slice(0,9).forEach((v,j)=>{const td=document.createElement('td');td.textContent=v||'—';
        if(j===8)td.className=v==='OK'?'ok':(v==='FALLA_INC'||v==='AMBOS'||v==='SOBRETEMP'?'err':'warn');tr.appendChild(td);});
      tb.appendChild(tr);
    }
    info.textContent='Mostrando '+lines.length+' registros recientes (el CSV tiene el historial completo).';
  }).catch(()=>{info.textContent='❌ No hubo respuesta del S.A.D.I.';});
}
// Borrado en dos pasos (confirm() no funciona en algunos navegadores de portal cautivo)
let armado=null;
btnBorrar.onclick=()=>{
  if(!armado){btnBorrar.textContent='¿Seguro? Toca otra vez';armado=setTimeout(()=>{armado=null;btnBorrar.textContent='🗑️ Borrar registro';},4000);return;}
  clearTimeout(armado);armado=null;btnBorrar.textContent='🗑️ Borrar registro';
  fetch('/borrar',{method:'POST'}).then(cargar);
};
$('btnAct').onclick=cargar;
cargar();setInterval(cargar,2000);
</script>
</body>
</html>)rawliteral";

const char PAGINA_DEPURACION[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>S.A.D.I · Depuración</title>
<link rel="icon" type="image/png" href="/favicon.png">
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{background:#0f172a;color:#e2e8f0;font-family:"Segoe UI",system-ui,-apple-system,Roboto,sans-serif;min-height:100vh;padding:16px;display:flex;justify-content:center}
.app{width:100%;max-width:1200px;display:flex;flex-direction:column;gap:12px}
header{display:flex;flex-wrap:wrap;gap:8px;justify-content:space-between;align-items:center;padding:12px 16px;background:#1e293b;border-radius:16px}
.nav{display:flex;gap:8px;flex-wrap:wrap}
.nav a{padding:8px 14px;border-radius:10px;background:#334155;color:#e2e8f0;text-decoration:none;font-size:.8rem;font-weight:700;white-space:nowrap}
.nav a:hover{background:#475569}.nav a.act{background:#0284c7;color:#fff}
.head-top{display:flex;align-items:center;gap:16px;flex-wrap:wrap}
.marca{display:flex;align-items:center;gap:12px;margin:0}
.marca img{height:40px;width:auto;display:block}
.marca span{font-size:1rem;color:#94a3b8;font-weight:600;padding-left:12px;border-left:1px solid #334155;letter-spacing:.5px}
.panel{background:#1e293b;border-radius:16px;padding:14px 16px}
.modo{display:flex;flex-wrap:wrap;gap:12px;align-items:center;justify-content:space-between}
.modo h2{font-size:.95rem;color:#38bdf8;margin-bottom:4px}
.modo p{font-size:.78rem;color:#94a3b8;max-width:640px;line-height:1.45}
.lect{display:flex;gap:16px;font-size:.85rem;color:#94a3b8;flex-wrap:wrap}
.lect b{color:#e2e8f0;font-variant-numeric:tabular-nums}
.aviso{display:none;border-radius:12px;padding:10px 14px;font-size:.85rem;font-weight:600}
.aviso.show{display:block}
.aviso.warn{background:#78350f;color:#fde68a}.aviso.err{background:#7f1d1d;color:#fecaca}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:12px}
.card{background:#1e293b;border-radius:16px;padding:14px 16px;display:flex;flex-direction:column;gap:10px;transition:opacity .2s}
.card.dis{opacity:.45}
.card-top{display:flex;justify-content:space-between;align-items:center;gap:8px}
.card h3{font-size:.95rem;color:#e2e8f0}
.real{font-size:.75rem;color:#94a3b8}.real b{color:#38bdf8;font-variant-numeric:tabular-nums}
.big{font-size:2rem;font-weight:700;font-variant-numeric:tabular-nums;color:#38bdf8}
input[type=range]{width:100%;accent-color:#38bdf8}
.pasos{display:flex;gap:6px;flex-wrap:wrap}
.pasos button{flex:1;padding:6px 0;border-radius:8px;border:none;background:#334155;color:#e2e8f0;font-size:.75rem;font-weight:600;cursor:pointer}
.pasos button:hover{background:#475569}.pasos button:disabled{opacity:.4;cursor:default}
.tg{display:flex;align-items:center;gap:8px;padding:8px 16px;border-radius:20px;border:none;font-size:.8rem;font-weight:700;cursor:pointer;color:#fff;background:#475569;white-space:nowrap}
.tg .led{width:10px;height:10px;border-radius:50%;background:#94a3b8}
.tg.on{background:#15803d}.tg.on .led{background:#86efac;box-shadow:0 0 6px #86efac}
.tg.man{background:#b45309}.tg.man .led{background:#fde68a;box-shadow:0 0 6px #fde68a}
.tg:disabled{opacity:.5;cursor:default}
.nota{font-size:.72rem;color:#64748b;min-height:1em}
.msg{font-size:.8rem;color:#f87171;min-height:1em}
@media(max-width:640px){
  body{padding:10px}
  header{flex-direction:column;align-items:stretch;gap:10px}
  .head-top{justify-content:space-between}
  .nav a{flex:1;text-align:center;padding:10px 6px}
  .marca img{height:30px}.marca{gap:8px}.marca span{padding-left:8px;font-size:.9rem}
}
</style>
</head>
<body>
<div class="app">
  <header>
    <div class="head-top"><h1 class="marca"><img src="/logo.png" alt="S.A.D.I" width="168" height="40"><span>Depuración</span></h1></div>
    <nav class="nav"><a href="/scope">📈 Scope</a><a href="/registro">📋 Registro</a><a href="/depuracion" class="act">🛠️ Depuración</a><a href="/wifi">📶 WiFi</a></nav>
  </header>

  <div class="panel modo">
    <h2 style="margin:0">Modo de control</h2>
    <button class="tg" id="btnManual" disabled><span class="led"></span><span id="txtManual">Cargando…</span></button>
  </div>
  <div class="aviso err" id="avBloqueo"></div>
  <div class="aviso warn" id="avApagado">🔌 El sistema está apagado. Enciéndelo desde el Scope para usar el modo manual.</div>
  <div class="panel lect">
    <span>T incubadora: <b id="lT">—</b></span><span>H incubadora: <b id="lH">—</b></span><span>Corte foco: <b id="lTmax">—</b></span>
  </div>
  <div class="msg" id="msg"></div>

  <div class="cards">
    <div class="card dis" id="cFoco">
      <div class="card-top"><h3>💡 Foco halógeno</h3><button class="tg" id="tgFoco" disabled><span class="led"></span><span>OFF</span></button></div>
      <div class="big"><span id="vFoco">0</span> %</div>
      <input type="range" id="rFoco" min="0" max="100" step="1" value="0" disabled>
      <div class="pasos" data-r="rFoco"><button>0</button><button>25</button><button>50</button><button>75</button><button>100</button></div>
      <div class="real">Aplicado: <b id="aFoco">—</b></div>
    </div>
    <div class="card dis" id="cVent">
      <div class="card-top"><h3>🌀 Ventilador</h3><button class="tg" id="tgVent" disabled><span class="led"></span><span>OFF</span></button></div>
      <div class="big"><span id="vVent">0</span> %</div>
      <input type="range" id="rVent" min="0" max="100" step="1" value="50" disabled>
      <div class="pasos" data-r="rVent"><button>0</button><button>25</button><button>50</button><button>75</button><button>100</button></div>
      <div class="real">Aplicado: <b id="aVent">—</b></div>
    </div>
    <div class="card dis" id="cRele">
      <div class="card-top"><h3>💧 Humidificador</h3><button class="tg" id="tgRele" disabled><span class="led"></span><span>OFF</span></button></div>
      <div class="big" id="vRele">OFF</div>
      <div class="real">Relé: <b id="aRele">—</b></div>
      <div class="nota" id="nRele"></div>
    </div>
  </div>
</div>
<script>
const $=id=>document.getElementById(id);
let st=null,ocupado=0,arrastrando={};
function tg(b,on,txtOn,txtOff){b.classList.toggle('on',on);b.querySelector('span:last-child').textContent=on?(txtOn||'ON'):(txtOff||'OFF');}
const pct=v=>(typeof v==='number')?v.toFixed(0)+' %':'—';

function pintar(d){
  st=d;const man=d.manual===1,sis=d.sistema===1;
  const bm=$('btnManual');bm.disabled=!sis&&!man;
  bm.className='tg'+(man?' man':'');$('txtManual').textContent=man?'Manual':'Automático';
  $('avApagado').classList.toggle('show',!sis);
  const av=$('avBloqueo');
  av.textContent=d.bloqueo==='sobretemp'?'🔥 Sobretemperatura: el foco está cortado hasta que baje de '+d.tmax+' °C.'
               :d.bloqueo==='falla'?'⚠️ Falla del sensor de la incubadora: el foco no se puede encender.':'';
  av.classList.toggle('show',man&&d.bloqueo!=='');
  $('lT').textContent=d.t===null?'—':d.t.toFixed(1)+' °C';$('lH').textContent=d.h===null?'—':d.h.toFixed(1)+' %';
  $('lTmax').textContent=d.tmax.toFixed(1)+' °C';
  ['cFoco','cVent','cRele'].forEach(id=>$(id).classList.toggle('dis',!man));
  [['Foco','foco'],['Vent','vent']].forEach(([n,k])=>{
    const tb=$('tg'+n),r=$('r'+n);tb.disabled=r.disabled=!man;
    document.querySelectorAll('[data-r="r'+n+'"] button').forEach(b=>b.disabled=!man);
    tg(tb,d[k+'_on']===1);
    if(!arrastrando[n]&&!ocupado){r.value=d[k+'_pct'];$('v'+n).textContent=Math.round(d[k+'_pct']);}
    $('a'+n).textContent=pct(d[k+'_real']);
  });
  $('tgRele').disabled=!man;tg($('tgRele'),d.rele_on===1);
  $('vRele').textContent=d.rele_on===1?'ON':'OFF';
  $('aRele').textContent=d.rele_real===1?'ON':'OFF';
  $('nRele').textContent=(man&&d.rele_on!==d.rele_real)?'⏳ Cambia en '+d.rele_espera+' s (protección del relé).':'';
  if(d.msg)$('msg').textContent='⚠️ '+d.msg;
}
function enviar(campos){
  ocupado++;$('msg').textContent='';
  const body=Object.entries(campos).map(([k,v])=>k+'='+encodeURIComponent(v)).join('&');
  return fetch('/api/depuracion',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body})
    .then(r=>r.json()).then(d=>{ocupado--;pintar(d);})
    .catch(()=>{ocupado--;$('msg').textContent='❌ No hubo respuesta del S.A.D.I.';});
}
function leer(){if(ocupado)return;fetch('/api/depuracion',{cache:'no-store'}).then(r=>r.json()).then(pintar).catch(()=>{$('msg').textContent='❌ Sin conexión con el S.A.D.I, reintentando...';});}

$('btnManual').onclick=()=>{if(st)enviar({manual:st.manual===1?0:1});};
$('tgFoco').onclick=()=>{if(st)enviar({foco_on:st.foco_on===1?0:1});};
$('tgVent').onclick=()=>{if(st)enviar({vent_on:st.vent_on===1?0:1});};
$('tgRele').onclick=()=>{if(st)enviar({rele_on:st.rele_on===1?0:1});};

// Deslizadores: se envía al soltar y, mientras se arrastra, como mucho cada 300 ms
[['Foco','foco_pct'],['Vent','vent_pct']].forEach(([n,k])=>{
  const r=$('r'+n);let t=null;
  const mandar=()=>{t=null;enviar({[k]:r.value});};
  r.oninput=()=>{arrastrando[n]=true;$('v'+n).textContent=r.value;if(!t)t=setTimeout(mandar,300);};
  r.onchange=()=>{arrastrando[n]=false;clearTimeout(t);mandar();};
  document.querySelectorAll('[data-r="r'+n+'"] button').forEach(b=>b.onclick=()=>{r.value=b.textContent;$('v'+n).textContent=r.value;enviar({[k]:r.value});});
});

leer();setInterval(leer,1000);
</script>
</body>
</html>)rawliteral";

// ============================================================
// REGISTRO DE DATOS (LittleFS + últimas lecturas en RAM)
// ============================================================
const char* LOG_FILE     = "/registro.csv";
const char* LOG_FILE_ANT = "/registro_ant.csv";
const char* LOG_ENCABEZADO = "fecha,t_inc,h_inc,t_amb,sp_t,u_pid_pct,foco_pct,rele,estado";
constexpr unsigned long Registro_Intervalo_ms = 2000;   // una fila cada 2 s (= muestreo de los DHT22)
constexpr unsigned long Registro_CSV_ms       = 10000;  // al CSV en flash solo cada 10 s (cabe ~2 días)
constexpr unsigned long Registro_Flush_ms     = 60000;  // escribe a flash cada 60 s
constexpr size_t Registro_Max_Bytes = 768 * 1024;       // al llenarse pasa a registro_ant.csv

constexpr int REG_RAM = 300;
constexpr int REG_LARGO = 96;
char Registro_RAM[REG_RAM][REG_LARGO];
int Registro_Head = 0, Registro_Count = 0;
String Registro_Pendiente;
bool fsOk = false;
unsigned long Ultimo_Registro_ms = 0, Ultimo_CSV_ms = 0, Ultimo_Flush_ms = 0;

void Crear_Archivo_Registro() {
    File f = LittleFS.open(LOG_FILE, FILE_WRITE);
    if (f) { f.println(LOG_ENCABEZADO); f.close(); }
}

void Flush_Registro(bool forzar = false) {
    if (!forzar && millis() - Ultimo_Flush_ms < Registro_Flush_ms) return;
    Ultimo_Flush_ms = millis();
    if (!fsOk || Registro_Pendiente.length() == 0) return;

    File f = LittleFS.open(LOG_FILE, FILE_READ);
    size_t tam = f ? f.size() : 0;
    if (f) f.close();
    if (tam >= Registro_Max_Bytes) {
        LittleFS.remove(LOG_FILE_ANT);
        LittleFS.rename(LOG_FILE, LOG_FILE_ANT);
        Crear_Archivo_Registro();
    }

    f = LittleFS.open(LOG_FILE, FILE_APPEND);
    if (!f) { Serial.println("No se pudo abrir el registro."); return; }
    f.print(Registro_Pendiente);
    f.close();
    Registro_Pendiente = "";
}

// Fecha real si ya hay hora por NTP (modo red); si no, segundos desde el arranque
void Marca_Tiempo(char* buf, size_t n) {
    struct tm t;
    if (getLocalTime(&t, 0) && t.tm_year > 120) strftime(buf, n, "%Y-%m-%d %H:%M:%S", &t);
    else snprintf(buf, n, "t=%lus", millis() / 1000UL);
}

String numCsv(float v, unsigned int dec = 1) { return std::isfinite(v) ? String(v, dec) : String(""); }

// ============================================================
// WIFI, SERVIDOR WEB Y WEBSOCKET
// ============================================================
bool WiFi_Conectado = false;
bool Modo_Portal = false;
const byte DNS_PORT = 53;

const char* AP_SSID = "SADI_Config";
const char* HOST_MDNS = "sadi";

const char* RUTA_WIFI  = "/wifi";
const char* RUTA_SCOPE = "/scope";
const char* RUTA_REGISTRO = "/registro";
const char* RUTA_DEPURACION = "/depuracion";

DNSServer dnsServer;
WebServer webServer(80);
WebSocketsServer wsServer(81);
Preferences preferences;

unsigned long ultimoWS = 0;

// ============================================================
// UTILIDADES
// ============================================================
String escaparJson(const String& s) {
    String r;
    r.reserve(s.length() + 4);
    for (size_t i = 0; i < s.length(); i++) {
        char c = s[i];
        if (c == '"' || c == '\\') { r += '\\'; r += c; }
        else if ((uint8_t)c < 0x20) r += ' ';
        else r += c;
    }
    return r;
}

String numJson(float v, unsigned int decimales = 2) {
    return std::isfinite(v) ? String(v, decimales) : String("null");
}

void redirigir(const String& destino) {
    webServer.sendHeader("Location", destino, true);
    webServer.send(302, "text/plain", "");
}

void enviarPng(const uint8_t* datos, size_t largo) {
    webServer.sendHeader("Cache-Control", "max-age=86400");
    webServer.send_P(200, "image/png", (PGM_P)datos, largo);
}
void manejarLogo()    { enviarPng(LOGO_SADI_PNG, LOGO_SADI_PNG_LEN); }
void manejarLogoCompleto() { enviarPng(LOGO_SADI_COMPLETO_PNG, LOGO_SADI_COMPLETO_PNG_LEN); }
void manejarAnimales() { enviarPng(ANIMALES_PNG, ANIMALES_PNG_LEN); }
void manejarFavicon() { enviarPng(FAVICON_SADI_PNG, FAVICON_SADI_PNG_LEN); }

void enviarPagina(const char* pagina) {
    webServer.sendHeader("Cache-Control", "no-cache");
    webServer.send(200, "text/html; charset=utf-8", pagina);
}

// ============================================================
// PARÁMETROS: carga, guardado y API /config
// ============================================================
void Cargar_Parametros() {
    preferences.begin("control", true);
    for (auto &p : PARAMETROS) {
        float v = preferences.getFloat(p.k, *p.valor);
        *p.valor = std::isfinite(v) ? constrain(v, p.min, p.max) : constrain(*p.valor, p.min, p.max);
    }
    preferences.end();
    if (Temperatura_Maxima_Seguridad < Setpoint + 0.5f)
        Temperatura_Maxima_Seguridad = constrain(Setpoint + 2.5f, 35.0f, 45.0f);
}

void Guardar_Parametros() {
    preferences.begin("control", false);
    for (auto &p : PARAMETROS) preferences.putFloat(p.k, *p.valor);
    preferences.end();
}

String jsonParametros() {
    String j = "[";
    for (size_t i = 0; i < N_PARAMETROS; i++) {
        const Parametro &p = PARAMETROS[i];
        if (i) j += ",";
        j += "{\"k\":\"" + String(p.k) + "\",\"n\":\"" + escaparJson(p.nombre) + "\",\"u\":\"" + escaparJson(p.unidad) +
             "\",\"min\":" + numJson(p.min, 3) + ",\"max\":" + numJson(p.max, 3) +
             ",\"step\":" + numJson(p.paso, 3) + ",\"v\":" + numJson(*p.valor, 4) + "}";
    }
    return j + "]";
}

void responderConfig(bool ok, const String& msg) {
    String j = "{\"ok\":" + String(ok ? "true" : "false");
    if (msg.length()) j += ",\"msg\":\"" + escaparJson(msg) + "\"";
    j += ",\"params\":" + jsonParametros() + "}";
    webServer.sendHeader("Cache-Control", "no-cache");
    webServer.send(ok ? 200 : 400, "application/json; charset=utf-8", j);
}

void manejarLeerConfig() { responderConfig(true, ""); }

// ---- Botón virtual de encendido ----
void Aplicar_Encendido(bool encender, bool guardar) {
    Sistema_Encendido = encender;
    if (!encender) {
        Modo_Manual = false;       // apagar el sistema también sale del modo manual
        // Apagado inmediato, sin esperar al siguiente periodo del lazo
        Reiniciar_PID(PID_Temperatura);
        Apagar_Actuadores();
    }
    Escribir_Ventilador(encender);
    if (guardar) {
        preferences.begin("control", false);
        preferences.putBool("on", encender);
        preferences.end();
    }
    Serial.println(encender ? "Sistema ENCENDIDO (web)" : "Sistema APAGADO (web)");
}

void Aplicar_Lazos(bool temp, bool hum, bool guardar) {
    if (Lazo_Temperatura_On && !temp && !Modo_Manual) {
        Reiniciar_PID(PID_Temperatura);
        Controlar_Calentador_BTS7960(0);       // efecto inmediato
    }
    if (Lazo_Humedad_On && !hum && !Modo_Manual) Escribir_Rele_Humedad(false);
    Lazo_Temperatura_On = temp;
    Lazo_Humedad_On = hum;
    if (guardar) {
        preferences.begin("control", false);
        preferences.putBool("lt", temp);
        preferences.putBool("lh", hum);
        preferences.end();
        Serial.printf("Lazos: temperatura(PID)=%s humedad(on/off)=%s\n", temp ? "ON" : "OFF", hum ? "ON" : "OFF");
    }
}

String jsonSistema() {
    return String("{\"on\":") + (Sistema_Encendido ? 1 : 0) + ",\"lt\":" + (Lazo_Temperatura_On ? 1 : 0) +
           ",\"lh\":" + (Lazo_Humedad_On ? 1 : 0) + "}";
}

// POST /sistema  on=1|0, lt=1|0 (lazo temperatura), lh=1|0 (lazo humedad) -> {"on":..,"lt":..,"lh":..}
void manejarSistema() {
    for (const char* k : {"on", "lt", "lh"}) {
        if (webServer.hasArg(k) && webServer.arg(k) != "0" && webServer.arg(k) != "1") {
            webServer.send(400, "application/json", String("{\"error\":\"") + k + " debe ser 0 o 1\"}");
            return;
        }
    }
    if (webServer.hasArg("on")) {
        const bool quiero = webServer.arg("on") == "1";
        if (quiero != Sistema_Encendido) Aplicar_Encendido(quiero, true);
    }
    if (webServer.hasArg("lt") || webServer.hasArg("lh")) {
        const bool lt = webServer.hasArg("lt") ? webServer.arg("lt") == "1" : Lazo_Temperatura_On;
        const bool lh = webServer.hasArg("lh") ? webServer.arg("lh") == "1" : Lazo_Humedad_On;
        if (lt != Lazo_Temperatura_On || lh != Lazo_Humedad_On) Aplicar_Lazos(lt, lh, true);
    }
    webServer.sendHeader("Cache-Control", "no-cache");
    webServer.send(200, "application/json", jsonSistema());
}

// ---- Depuración: modo manual ----
void Entrar_Modo_Manual() {
    // Parte de las salidas actuales para que no haya saltos
    Manual.foco_pct = PWM_Calentador_Objetivo * 100.0f / PWM_MAXIMO;
    Manual.foco_on  = PWM_Calentador_Objetivo > 0;
    Manual.vent_on  = Ventilador_Duty > 0;
    Manual.vent_pct = Ventilador_Duty > 0 ? Ventilador_Duty * 100.0f / PWM_MAXIMO : Potencia_Ventilador_Pct;
    Manual.rele_on  = Rele_Humedad_Encendido;
    Reiniciar_PID(PID_Temperatura);
    Modo_Manual = true;
    Serial.println("Modo manual ACTIVADO (depuración)");
}

void Salir_Modo_Manual() {
    Modo_Manual = false;
    Reiniciar_PID(PID_Temperatura);
    Controlar_Calentador_BTS7960(0);        // el PID retoma desde cero en el siguiente periodo
    Escribir_Ventilador(Sistema_Encendido); // vuelve a la potencia normal
    Serial.println("Modo manual DESACTIVADO: control automático");
}

String jsonDepuracion(const String& msg) {
    float T, H;
    portENTER_CRITICAL(&muxSensors);
    T = Point_Value_Temperatura_Incubadora;
    H = Point_Value_Humedad_Incubadora;
    portEXIT_CRITICAL(&muxSensors);
    if (Falla_Sensor) T = H = NAN;

    const unsigned long desde_rele = millis() - Ultimo_Cambio_Rele_ms;
    const unsigned long espera_rele = desde_rele >= Tiempo_Minimo_Rele_ms ? 0 : (Tiempo_Minimo_Rele_ms - desde_rele + 999) / 1000;
    const char* bloqueo = Falla_Sensor ? "falla" : Sobretemperatura ? "sobretemp" : "";

    String j = "{";
    j += "\"sistema\":" + String(Sistema_Encendido ? 1 : 0);
    j += ",\"manual\":" + String(Modo_Manual ? 1 : 0);
    j += ",\"foco_on\":" + String(Manual.foco_on ? 1 : 0) + ",\"foco_pct\":" + numJson(Manual.foco_pct, 0);
    j += ",\"vent_on\":" + String(Manual.vent_on ? 1 : 0) + ",\"vent_pct\":" + numJson(Manual.vent_pct, 0);
    j += ",\"rele_on\":" + String(Manual.rele_on ? 1 : 0);
    j += ",\"foco_real\":" + numJson(PWM_Calentador_Actual * 100.0f / PWM_MAXIMO, 0);
    j += ",\"vent_real\":" + numJson(Ventilador_Duty_Aplicado * 100.0f / PWM_MAXIMO, 0);
    j += ",\"rele_real\":" + String(Rele_Humedad_Encendido ? 1 : 0);
    j += ",\"rele_espera\":" + String(espera_rele);
    j += ",\"bloqueo\":\"" + String(bloqueo) + "\"";
    j += ",\"t\":" + numJson(T, 1) + ",\"h\":" + numJson(H, 1) + ",\"tmax\":" + numJson(Temperatura_Maxima_Seguridad, 1);
    j += ",\"timeout\":" + String(Timeout_Manual_ms / 1000);
    if (msg.length()) j += ",\"msg\":\"" + escaparJson(msg) + "\"";
    return j + "}";
}

bool argBool(const char* k, bool &dest) {
    if (!webServer.hasArg(k)) return false;
    dest = webServer.arg(k) == "1";
    return true;
}
bool argPct(const char* k, float &dest) {
    if (!webServer.hasArg(k)) return false;
    const float v = webServer.arg(k).toFloat();
    if (!std::isfinite(v)) return false;
    dest = constrain(v, 0.0f, 100.0f);
    return true;
}

// GET  /api/depuracion -> estado      POST -> manual, foco_on, foco_pct, vent_on, vent_pct, rele_on (opcionales)
// Cualquier petición cuenta como "latido": la pestaña abierta mantiene el modo manual.
void manejarDepuracion() {
    Ultimo_Latido_Manual_ms = millis();
    String msg;

    bool quiere_manual;
    if (argBool("manual", quiere_manual) && quiere_manual != Modo_Manual) {
        if (quiere_manual && !Sistema_Encendido) msg = "Enciende el sistema primero (botón en Scope).";
        else if (quiere_manual) Entrar_Modo_Manual();
        else Salir_Modo_Manual();
    }

    if (Modo_Manual) {
        bool cambio = false;
        cambio |= argBool("foco_on", Manual.foco_on);
        cambio |= argPct("foco_pct", Manual.foco_pct);
        cambio |= argBool("vent_on", Manual.vent_on);
        cambio |= argPct("vent_pct", Manual.vent_pct);
        cambio |= argBool("rele_on", Manual.rele_on);
        if (cambio) Aplicar_Manual();   // efecto inmediato, sin esperar al lazo
    } else if (msg.length() == 0 && (webServer.hasArg("foco_on") || webServer.hasArg("foco_pct") ||
               webServer.hasArg("vent_on") || webServer.hasArg("vent_pct") || webServer.hasArg("rele_on"))) {
        msg = "Activa el modo manual para mover las salidas.";
    }

    webServer.sendHeader("Cache-Control", "no-cache");
    webServer.send(200, "application/json; charset=utf-8", jsonDepuracion(msg));
}

// Valida TODOS los valores antes de aplicar alguno: o se aplica todo o nada.
void manejarGuardarConfig() {
    float nuevos[N_PARAMETROS];
    for (size_t i = 0; i < N_PARAMETROS; i++) {
        const Parametro &p = PARAMETROS[i];
        nuevos[i] = *p.valor;
        if (!webServer.hasArg(p.k)) continue;

        String s = webServer.arg(p.k);
        char *fin = nullptr;
        float v = strtof(s.c_str(), &fin);
        if (s.length() == 0 || fin == s.c_str() || *fin != '\0' || !std::isfinite(v) ||
            v < p.min - p.paso * 0.01f || v > p.max + p.paso * 0.01f) {
            responderConfig(false, String(p.nombre) + ": valor fuera de rango (" + String(p.min, 3) + " a " + String(p.max, 3) + ").");
            return;
        }
        nuevos[i] = constrain(v, p.min, p.max);
    }

    // Restricción cruzada: el corte de seguridad debe quedar por encima del setpoint.
    auto nuevoValor = [&](const float *var) {
        for (size_t i = 0; i < N_PARAMETROS; i++) if (PARAMETROS[i].valor == var) return nuevos[i];
        return *var;
    };
    if (nuevoValor(&Temperatura_Maxima_Seguridad) < nuevoValor(&Setpoint) + 0.5f) {
        responderConfig(false, "La temperatura máxima debe ser al menos 0.5 °C mayor que el setpoint de temperatura.");
        return;
    }

    for (size_t i = 0; i < N_PARAMETROS; i++) *PARAMETROS[i].valor = nuevos[i];
    Aplicar_Ganancias_PID(PID_Temperatura, Kp_Temperatura, Ti_Temperatura);
    Guardar_Parametros();
    if (Sistema_Encendido && !Modo_Manual) Escribir_Ventilador(true);   // nueva potencia al instante

    Serial.printf("Config: SP=%.1f SPH=%.0f hist=%.1f Tmax=%.1f Kp=%.4f Ti=%.0f Vent=%.0f%%\n",
                  Setpoint, Setpoint_Humedad, Histeresis_Humedad, Temperatura_Maxima_Seguridad, Kp_Temperatura, Ti_Temperatura, Potencia_Ventilador_Pct);
    responderConfig(true, "");
}

// ============================================================
// FUNCIONES DEL SERVIDOR WEB
// ============================================================
void manejarRaiz()         { redirigir(Modo_Portal ? RUTA_WIFI : RUTA_SCOPE); }
void manejarPaginaWifi()   { enviarPagina(PAGINA_WIFI); }
void manejarPaginaScope()  { enviarPagina(PAGINA_SCOPE); }
void manejarPaginaRegistro() { enviarPagina(PAGINA_REGISTRO); }
void manejarPaginaDepuracion() { enviarPagina(PAGINA_DEPURACION); }

// ---- Registro ----
void manejarApiDatos() {
    String out;
    out.reserve(Registro_Count * 64 + 16);
    const int inicio = (Registro_Count < REG_RAM) ? 0 : Registro_Head;
    for (int i = 0; i < Registro_Count; i++) {
        out += Registro_RAM[(inicio + i) % REG_RAM];
        out += '\n';
    }
    webServer.sendHeader("Cache-Control", "no-cache");
    webServer.send(200, "text/plain; charset=utf-8", out);
}

void manejarDescarga() {
    Flush_Registro(true);
    if (!fsOk) { webServer.send(503, "text/plain", "Sistema de archivos no disponible"); return; }
    const bool anterior = webServer.hasArg("ant");
    const char* ruta = anterior ? LOG_FILE_ANT : LOG_FILE;
    File f = LittleFS.open(ruta, FILE_READ);
    if (!f) { webServer.send(404, "text/plain; charset=utf-8", "Sin datos todavía."); return; }
    webServer.sendHeader("Content-Disposition", String("attachment; filename=\"") +
                         (anterior ? "sadi_registro_anterior.csv" : "sadi_registro.csv") + "\"");
    webServer.streamFile(f, "text/csv");
    f.close();
}

void manejarBorrar() {
    Registro_Pendiente = "";
    Registro_Count = Registro_Head = 0;
    if (fsOk) {
        LittleFS.remove(LOG_FILE);
        LittleFS.remove(LOG_FILE_ANT);
        Crear_Archivo_Registro();
    }
    webServer.send(200, "text/plain", "OK");
}

// ---- Escaneo de redes ----
String Redes_Cache = "[]";
int Ultimo_Codigo_Scan = 0;

String construirListaRedes(int n) {
    String json = "[";
    bool primero = true;
    for (int i = 0; i < n; ++i) {
        String nombre = WiFi.SSID(i);
        if (nombre.length() == 0) continue;
        if (!primero) json += ",";
        json += "\"" + escaparJson(nombre) + "\"";
        primero = false;
    }
    json += "]";
    return json;
}

// Escaneo con reintento si falla o devuelve 0 redes
int escanearRedes() {
    WiFi.setSleep(false);
    int n = WiFi.scanNetworks();
    if (n <= 0) {
        Serial.println("Escaneo fallido o vacío (codigo " + String(n) + "), reintentando...");
        WiFi.scanDelete();
        delay(500);
        n = WiFi.scanNetworks();
    }
    Ultimo_Codigo_Scan = n;
    return n;
}

void escaneoInicial() {
    int n = escanearRedes();
    Serial.println("Escaneo inicial: " + String(n) + " redes (solo 2.4 GHz)");
    if (n >= 0) Redes_Cache = construirListaRedes(n);
    WiFi.scanDelete();
}

// ---- Escaneo asíncrono: no apaga el AP ni bloquea el control/servidor ----
bool Escaneo_En_Curso = false;
unsigned long Inicio_Escaneo_ms = 0;
constexpr unsigned long Escaneo_Timeout_ms = 15000;

void Revisar_Escaneo() {
    if (!Escaneo_En_Curso) return;
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING && millis() - Inicio_Escaneo_ms < Escaneo_Timeout_ms) return;

    Escaneo_En_Curso = false;
    if (n == WIFI_SCAN_RUNNING) n = WIFI_SCAN_FAILED;  // se pasó del tiempo
    Ultimo_Codigo_Scan = n;
    if (n > 0) Redes_Cache = construirListaRedes(n);   // con 0 o fallo se conserva la lista anterior
    WiFi.scanDelete();
    Serial.println("Escaneo -> " + String(n) + " redes");
}

bool Iniciar_Escaneo() {
    if (Escaneo_En_Curso) return true;
    WiFi.scanDelete();
    // En el portal la parte STA no debe estar intentando conectarse, o el escaneo falla (-2)
    if (Modo_Portal) WiFi.disconnect(false, false);
    int r = WiFi.scanNetworks(true /*async*/, false /*ocultas*/);
    if (r == WIFI_SCAN_FAILED) {
        delay(200);
        r = WiFi.scanNetworks(true, false);
    }
    Escaneo_En_Curso = (r == WIFI_SCAN_RUNNING);
    Inicio_Escaneo_ms = millis();
    if (!Escaneo_En_Curso) Ultimo_Codigo_Scan = r;
    return Escaneo_En_Curso;
}

// GET /escanear          -> estado + última lista
// GET /escanear?nuevo=1  -> además inicia un escaneo nuevo
// Respuesta: {"escaneando":bool,"codigo":n,"redes":[...]}
void manejarEscanear() {
    if (webServer.hasArg("nuevo")) Iniciar_Escaneo();
    else Revisar_Escaneo();
    String j = "{\"escaneando\":" + String(Escaneo_En_Curso ? "true" : "false") +
               ",\"codigo\":" + String(Ultimo_Codigo_Scan) + ",\"redes\":" + Redes_Cache;
    // Red a la que está conectado el S.A.D.I (null en modo portal o si se cayó la conexión)
    if (!Modo_Portal && WiFi.status() == WL_CONNECTED)
        j += ",\"conectado\":{\"ssid\":\"" + escaparJson(WiFi.SSID()) + "\",\"ip\":\"" + WiFi.localIP().toString() +
             "\",\"rssi\":" + String(WiFi.RSSI()) + "}";
    else
        j += ",\"conectado\":null";
    j += "}";
    webServer.sendHeader("Cache-Control", "no-cache");
    webServer.send(200, "application/json; charset=utf-8", j);
}

const char* Motivo_Reinicio() {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON:  return "POWERON (se conecto la alimentacion)";
        case ESP_RST_BROWNOUT: return "BROWNOUT (bajo voltaje en el ESP32)";
        case ESP_RST_PANIC:    return "PANIC (error del programa)";
        case ESP_RST_INT_WDT:  return "WATCHDOG INT (interrupciones apagadas demasiado tiempo)";
        case ESP_RST_TASK_WDT: return "WATCHDOG TAREA (una tarea no soltó la CPU)";
        case ESP_RST_WDT:      return "WATCHDOG (programa trabado)";
        case ESP_RST_SW:       return "SOFTWARE (reinicio por codigo)";
        case ESP_RST_EXT:      return "EXTERNO (boton RESET)";
        default:               return "OTRO";
    }
}

void manejarDiag() {
    String t;
    t += "encendido_hace=" + String(millis() / 1000) + " s\n";
    t += "ultimo_reinicio=" + String(Motivo_Reinicio()) + "\n";
    t += "foco_pwm=" + String(PWM_Calentador_Actual * 100.0f / PWM_MAXIMO, 1) + " %  (objetivo " +
         String(PWM_Calentador_Objetivo * 100.0f / PWM_MAXIMO, 1) + " %)\n";
    t += "falla_sensor=" + String(Falla_Sensor ? "SI" : "no") +
         "  sobretemperatura=" + String(Sobretemperatura ? "SI" : "no") + "\n";
    t += "modo=" + String((int)WiFi.getMode()) + "  (1=STA, 2=AP, 3=AP+STA)\n";
    t += "portal=" + String(Modo_Portal ? "si" : "no") + "\n";
    t += "sta_status=" + String((int)WiFi.status()) + "  (3=conectado, 1=no encontro red, 6=desconectado)\n";
    t += "ap_ip=" + WiFi.softAPIP().toString() + "\n";
    t += "ap_clientes=" + String(WiFi.softAPgetStationNum()) + "\n";
    t += "ultimo_escaneo=" + String(Ultimo_Codigo_Scan) + "  (>=0 redes, -2 fallo)\n";
    t += "redes=" + Redes_Cache + "\n";
    t += "heap_libre=" + String(ESP.getFreeHeap()) + "\n";
    t += "pid_T: Kp=" + String(PID_Temperatura.Kpd, 5) + " Ki=" + String(PID_Temperatura.Kid, 6) +
         " u_ff=" + String(PID_Temperatura.u_ff, 3) + " u=" + String(PID_Temperatura.u, 3) + "\n";
    t += "sistema=" + String(Sistema_Encendido ? "ENCENDIDO" : "APAGADO") + "\n";
    t += "humedad: SP=" + String(Setpoint_Humedad, 1) + " hist=±" + String(Histeresis_Humedad, 1) +
         " rele=" + String(Rele_Humedad_Encendido ? "ON" : "OFF") + "\n";
    webServer.send(200, "text/plain; charset=utf-8", t);
}

void manejarGuardar() {
    String ssid = webServer.arg("ssid");
    String password = webServer.arg("password");

    if (ssid.length() == 0) {
        webServer.send(400, "text/plain; charset=utf-8", "❌ Falta el nombre de la red.");
        return;
    }

    preferences.begin("wifi", false);
    preferences.putString("ssid", ssid);
    preferences.putString("password", password);
    preferences.end();

    webServer.send(200, "text/plain; charset=utf-8", "✅ Red guardada. Reiniciando sistema...");
    Apagar_Actuadores();
    Flush_Registro(true);
    delay(1000);
    ESP.restart();
}

// Redirige a la IP real del AP para evitar que el Portal Cautivo se trabe
void manejarPortalCautivo() {
    redirigir("http://" + WiFi.softAPIP().toString() + RUTA_WIFI);
}

void manejarNoEncontrado() {
    if (Modo_Portal) {
        manejarPortalCautivo();
        return;
    }
    webServer.send(404, "text/plain", "404: Archivo no encontrado");
}

// ============================================================
// FUNCIONES WEBSOCKET
// ============================================================
// Historial del scope: últimos 300 s a 1 muestra/s. Se envía a cada cliente al conectarse,
// así la gráfica se reconstruye al volver a /scope desde otra pestaña de la interfaz.
constexpr int SCOPE_CANALES = 8;
const char* const SCOPE_CLAVES[SCOPE_CANALES] = {"sp", "pv", "err", "ctrl", "sp2", "pv2", "foco", "rele"};
constexpr int HIST_N = 300;
constexpr unsigned long HIST_DT_MS = 1000;
float Historial_Scope[HIST_N][SCOPE_CANALES];
int Hist_Head = 0, Hist_Count = 0;
unsigned long Ultima_Hist_ms = 0;

void enviarHistorialScope(uint8_t num) {
    String j;
    j.reserve(Hist_Count * 48 + 160);
    j = "{\"hist\":{\"dt\":" + String(HIST_DT_MS) + ",\"age\":" + String(millis() - Ultima_Hist_ms) + ",\"k\":[";
    for (int c = 0; c < SCOPE_CANALES; c++) { if (c) j += ","; j += "\""; j += SCOPE_CLAVES[c]; j += "\""; }
    j += "],\"d\":[";
    for (int i = 0; i < Hist_Count; i++) {
        const float *m = Historial_Scope[(Hist_Head - Hist_Count + i + HIST_N) % HIST_N];
        if (i) j += ",";
        j += "[";
        for (int c = 0; c < SCOPE_CANALES; c++) { if (c) j += ","; j += numJson(m[c]); }
        j += "]";
    }
    j += "]}}";
    wsServer.sendTXT(num, j);
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
    if (type == WStype_CONNECTED) {
        enviarHistorialScope(num);
    } else if (type == WStype_TEXT && length == 4 && memcmp(payload, "ping", 4) == 0) {
        wsServer.sendTXT(num, "pong");
    }
}

void enviarDatosScope() {
    if (millis() - ultimoWS < 250) return;
    ultimoWS = millis();

    float pv, hum;
    portENTER_CRITICAL(&muxSensors);
    pv  = Point_Value_Temperatura_Incubadora;
    hum = Point_Value_Humedad_Incubadora;
    portEXIT_CRITICAL(&muxSensors);
    if (Falla_Sensor) pv = hum = NAN;

    const float m[SCOPE_CANALES] = {
        Setpoint, pv, Setpoint - pv, PID_Temperatura.u * 100.0f,
        Setpoint_Humedad, hum, PWM_Calentador_Actual * 100.0f / PWM_MAXIMO,
        Rele_Humedad_Encendido ? 100.0f : 0.0f
    };

    // El historial se llena siempre, aunque nadie esté mirando el scope
    if (Hist_Count == 0 || millis() - Ultima_Hist_ms >= HIST_DT_MS) {
        Ultima_Hist_ms = millis();
        memcpy(Historial_Scope[Hist_Head], m, sizeof(m));
        Hist_Head = (Hist_Head + 1) % HIST_N;
        if (Hist_Count < HIST_N) Hist_Count++;
    }

    if (wsServer.connectedClients() == 0) return;

    String json = "{";
    for (int c = 0; c < SCOPE_CANALES; c++) {
        json += "\""; json += SCOPE_CLAVES[c]; json += "\":"; json += numJson(m[c]); json += ",";
    }
    json += "\"falla\":" + String(Falla_Sensor ? 1 : 0);
    json += ",\"on\":" + String(Sistema_Encendido ? 1 : 0);
    json += ",\"man\":" + String(Modo_Manual ? 1 : 0);
    json += ",\"lt\":" + String(Lazo_Temperatura_On ? 1 : 0);
    json += ",\"lh\":" + String(Lazo_Humedad_On ? 1 : 0);
    json += "}";

    wsServer.broadcastTXT(json);
}

unsigned long Tiempo_Actual, Tiempo_Anterior;

// ============================================================
// LAZO DE CONTROL (se ejecuta cada Tiempo_de_Muestreo)
// ============================================================
void Lazo_de_Control()
{
  float T_inc, H_inc, T_amb;
  unsigned long t_inc, t_amb;
  portENTER_CRITICAL(&muxSensors);
  T_inc = Point_Value_Temperatura_Incubadora;
  H_inc = Point_Value_Humedad_Incubadora;
  T_amb = Point_Value_Temperatura_Ambiental;
  t_inc = Ultima_Lectura_Incubadora_ms;
  t_amb = Ultima_Lectura_Ambiental_ms;
  portEXIT_CRITICAL(&muxSensors);

  const unsigned long ahora = millis();
  const bool incubadora_ok = !isnan(T_inc) && !isnan(H_inc) && (ahora - t_inc) < Limite_Sensor_Sin_Datos_ms;
  const bool ambiente_ok   = !isnan(T_amb) && (ahora - t_amb) < Limite_Sensor_Sin_Datos_ms;

  Falla_Sensor = !incubadora_ok;
  Sobretemperatura = false;
  if (!Sistema_Encendido) {
    // Apagado desde la interfaz: sensores y registro siguen, actuadores no.
    Reiniciar_PID(PID_Temperatura);
    Apagar_Actuadores();
    return;
  }
  if (Modo_Manual && millis() - Ultimo_Latido_Manual_ms >= Timeout_Manual_ms) {
    Salir_Modo_Manual();
    Serial.println("Modo manual: la pestaña de depuración dejó de responder, vuelve a automático.");
  }
  if (Modo_Manual) {
    Reiniciar_PID(PID_Temperatura);   // al volver a automático arranca limpio
    Sobretemperatura = incubadora_ok && (T_inc >= Temperatura_Maxima_Seguridad);
    Aplicar_Manual();
    return;
  }
  if (!incubadora_ok) {
    // Sin medición confiable no se puede cerrar el lazo: todo apagado y PID reiniciado.
    Reiniciar_PID(PID_Temperatura);
    Apagar_Actuadores();
    return;
  }

  // Temperatura: PID + feed-forward sobre el foco (PWM)
  Sobretemperatura = (T_inc >= Temperatura_Maxima_Seguridad);
  if (Lazo_Temperatura_On) {
    FeedForward(T_amb, ambiente_ok);
    Calculo_PID(PID_Temperatura, Setpoint, T_inc);
    if (Sobretemperatura) PID_Temperatura.u = 0;
    Controlar_Calentador_BTS7960(lroundf(PID_Temperatura.u * PWM_MAXIMO));
  } else {
    Reiniciar_PID(PID_Temperatura);    // sin acumular error mientras está deshabilitado
    Controlar_Calentador_BTS7960(0);
  }

  // Humedad: on/off con histéresis sobre el relé
  if (Lazo_Humedad_On) Control_OnOff_Humedad(H_inc);
  else if (Rele_Humedad_Encendido) Escribir_Rele_Humedad(false);
}

// Una fila de registro: lecturas, setpoint, salida del PID, relé y estado de los sensores
void Registrar_Datos(bool a_csv)
{
  float T_inc, H_inc, T_amb;
  unsigned long t_amb;
  portENTER_CRITICAL(&muxSensors);
  T_inc = Point_Value_Temperatura_Incubadora;
  H_inc = Point_Value_Humedad_Incubadora;
  T_amb = Point_Value_Temperatura_Ambiental;
  t_amb = Ultima_Lectura_Ambiental_ms;
  portEXIT_CRITICAL(&muxSensors);

  const bool ambiente_ok = !isnan(T_amb) && (millis() - t_amb) < Limite_Sensor_Sin_Datos_ms;
  const char* estado = !Sistema_Encendido ? "APAGADO"
                    : Modo_Manual      ? (Sobretemperatura ? "MANUAL_SOBRETEMP" : "MANUAL")
                    : Falla_Sensor     ? (ambiente_ok ? "FALLA_INC" : "AMBOS")
                    : Sobretemperatura ? "SOBRETEMP"
                    : (ambiente_ok ? "OK" : "FALLA_AMB");

  char fecha[24];
  Marca_Tiempo(fecha, sizeof(fecha));
  char *linea = Registro_RAM[Registro_Head];
  snprintf(linea, REG_LARGO, "%s,%s,%s,%s,%.1f,%.1f,%.1f,%s,%s",
           fecha,
           numCsv(Falla_Sensor ? NAN : T_inc).c_str(),
           numCsv(Falla_Sensor ? NAN : H_inc).c_str(),
           numCsv(ambiente_ok ? T_amb : NAN).c_str(),
           Setpoint, PID_Temperatura.u * 100.0f,
           PWM_Calentador_Actual * 100.0f / PWM_MAXIMO,
           Rele_Humedad_Encendido ? "ON" : "OFF", estado);

  if (a_csv) {
    Registro_Pendiente += linea;
    Registro_Pendiente += '\n';
  }
  Registro_Head = (Registro_Head + 1) % REG_RAM;
  if (Registro_Count < REG_RAM) Registro_Count++;
}

// ============================================================
// SETUP Y LOOP PRINCIPAL
// ============================================================
void setup()
{
  Serial.begin(115200);
  Serial.println();
  Serial.println("Motivo del reinicio: " + String(Motivo_Reinicio()));

  pinMode(EN_Calentador, OUTPUT);
  pinMode(RPWM_Calentador, OUTPUT);
  pinMode(Rele_Humedad, OUTPUT);
  pinMode(IN3_Ventilador, OUTPUT);
  pinMode(ENB_Ventilador, OUTPUT);

  Escribir_Rele_Humedad(false);
  digitalWrite(EN_Calentador, HIGH);

  pinMode(Sensor_DHT22_Sistema, INPUT_PULLUP);    // línea de datos en reposo (alto)
  pinMode(Sensor_DHT22_Ambiental, INPUT_PULLUP);

  ledcAttach(RPWM_Calentador, FREQ, RESOLUTION);
  ledcAttach(ENB_Ventilador, FREQ_VENTILADOR, RESOLUTION);
  Apagar_Actuadores();

  // Parámetros: valores por defecto -> sobrescritos por los guardados en flash
  Kp_Temperatura = Kp_Sintonia(Tiempo_de_Subida_Sistema_Temperatura, Tiempo_de_Retardo_Sistema_Temperatura,
                               Tiempo_de_Retardo_Sensor_Temperatura, K_Temperatura);
  Cargar_Parametros();
  Aplicar_Ganancias_PID(PID_Temperatura, Kp_Temperatura, Ti_Temperatura);

  // Estado del botón virtual de encendido (por defecto encendido)
  preferences.begin("control", true);
  const bool encendido_guardado = preferences.getBool("on", true);
  Lazo_Temperatura_On = preferences.getBool("lt", true);
  Lazo_Humedad_On = preferences.getBool("lh", true);
  preferences.end();
  Aplicar_Encendido(encendido_guardado, false);

  // Registro de datos en flash
  fsOk = LittleFS.begin(true);
  if (!fsOk) Serial.println("Fallo al montar LittleFS: el registro solo queda en RAM.");
  else if (!LittleFS.exists(LOG_FILE)) Crear_Archivo_Registro();
  else {
    // Si el CSV es de una versión con otras columnas, se archiva como registro_ant.csv
    File f = LittleFS.open(LOG_FILE, FILE_READ);
    String encabezado = f ? f.readStringUntil('\n') : String();
    if (f) f.close();
    encabezado.trim();
    if (encabezado != LOG_ENCABEZADO) {
      LittleFS.remove(LOG_FILE_ANT);
      LittleFS.rename(LOG_FILE, LOG_FILE_ANT);
      Crear_Archivo_Registro();
    }
  }
  Registro_Pendiente.reserve(1024);

  // Los sensores se leen desde el inicio (aunque el WiFi tarde en conectar)
  xTaskCreatePinnedToCore(Lectura_de_sensores, "DHT", 4096, nullptr, 1, nullptr, 0);

  preferences.begin("wifi", false);
  Nombre_Wifi_Guardado = preferences.getString("ssid", "");
  Password_Wifi_Guardado = preferences.getString("password", "");
  preferences.end();

  Nombre_Wifi_Guardado.trim();
  Password_Wifi_Guardado.trim();

  // ====== ENRUTAMIENTO WEB ======
  webServer.on("/", HTTP_GET, manejarRaiz);
  webServer.on(RUTA_WIFI, HTTP_GET, manejarPaginaWifi);
  webServer.on(RUTA_SCOPE, HTTP_GET, manejarPaginaScope);
  webServer.on(RUTA_REGISTRO, HTTP_GET, manejarPaginaRegistro);
  webServer.on("/logo.png", HTTP_GET, manejarLogo);
  webServer.on("/logo_completo.png", HTTP_GET, manejarLogoCompleto);
  webServer.on("/animales.png", HTTP_GET, manejarAnimales);
  webServer.on("/favicon.png", HTTP_GET, manejarFavicon);
  webServer.on("/favicon.ico", HTTP_GET, manejarFavicon);
  webServer.on("/api/data", HTTP_GET, manejarApiDatos);
  webServer.on("/download", HTTP_GET, manejarDescarga);
  webServer.on("/borrar", HTTP_POST, manejarBorrar);
  webServer.on("/escanear", HTTP_GET, manejarEscanear);
  webServer.on("/diag", HTTP_GET, manejarDiag);
  webServer.on("/guardar", HTTP_POST, manejarGuardar);
  webServer.on("/config", HTTP_GET, manejarLeerConfig);
  webServer.on("/config", HTTP_POST, manejarGuardarConfig);
  webServer.on("/sistema", HTTP_GET, manejarSistema);
  webServer.on("/sistema", HTTP_POST, manejarSistema);
  webServer.on(RUTA_DEPURACION, HTTP_GET, manejarPaginaDepuracion);
  webServer.on("/api/depuracion", HTTP_GET, manejarDepuracion);
  webServer.on("/api/depuracion", HTTP_POST, manejarDepuracion);
  // --- PORTAL CAUTIVO ---
  webServer.on("/generate_204", HTTP_GET, manejarPortalCautivo);        // Android
  webServer.on("/hotspot-detect.html", HTTP_GET, manejarPortalCautivo); // Apple (iOS/Mac)
  webServer.on("/connecttest.txt", HTTP_GET, manejarPortalCautivo);     // Windows 10/11
  webServer.on("/fwlink", HTTP_GET, manejarPortalCautivo);              // Windows
  webServer.on("/ncsi.txt", HTTP_GET, manejarPortalCautivo);            // Windows antiguo

  webServer.onNotFound(manejarNoEncontrado);

  // ====== CONEXIÓN WIFI ======
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);

  bool ok = false;
  if (Nombre_Wifi_Guardado != "") {
    Serial.println("Conectando a: " + Nombre_Wifi_Guardado);
    WiFi.mode(WIFI_STA);
    WiFi.begin(Nombre_Wifi_Guardado.c_str(), Password_Wifi_Guardado.c_str());
    int intentos = 0;
    while (WiFi.status() != WL_CONNECTED && intentos < 30) {
      delay(500);
      Serial.print(".");
      intentos++;
    }
    Serial.println();
    ok = (WiFi.status() == WL_CONNECTED);
    if (!ok) Serial.println("No conecto. Estado WiFi = " + String((int)WiFi.status()));
  }

  if (!ok) {
    Modo_Portal = true;
    WiFi_Conectado = false;
    WiFi.setAutoReconnect(false);
    WiFi.disconnect(false, true);
    delay(200);
    WiFi.mode(WIFI_STA);
    delay(300);
    escaneoInicial();
    Serial.println("Portal AP: " + String(AP_SSID));
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID);
    dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
  } else {
    Modo_Portal = false;
    WiFi_Conectado = true;
    configTzTime("MST7", "pool.ntp.org", "time.nist.gov"); // hora de Culiacán (UTC-7, sin horario de verano)
    escaneoInicial();
  }

  if (MDNS.begin(HOST_MDNS)) {
    MDNS.addService("http", "tcp", 80);
  }

  IPAddress ipActual = Modo_Portal ? WiFi.softAPIP() : WiFi.localIP();
  Serial.println("--- Links ---");
  Serial.println("WiFi : http://" + ipActual.toString() + RUTA_WIFI);
  Serial.println("Scope: http://" + ipActual.toString() + RUTA_SCOPE);
  Serial.println("Registro: http://" + ipActual.toString() + RUTA_REGISTRO);
  Serial.println("Depuracion: http://" + ipActual.toString() + RUTA_DEPURACION);
  Serial.println("(o con nombre: http://" + String(HOST_MDNS) + ".local" + RUTA_SCOPE + ")");

  // ====== INICIO SERVIDORES Y WEBSOCKET ======
  webServer.begin();
  wsServer.onEvent(onWsEvent);
  wsServer.begin();

  Tiempo_Anterior = micros();
}

void loop()
{
  if (Modo_Portal) dnsServer.processNextRequest();

  webServer.handleClient();
  wsServer.loop();

  Tiempo_Actual = micros();
  if (Tiempo_Actual - Tiempo_Anterior >= (unsigned long)(Tiempo_de_Muestreo * 1000000))
  {
    Tiempo_Anterior = Tiempo_Actual;
    Lazo_de_Control();
  }
  Actualizar_Rampa_Calentador();
  Actualizar_Ventilador();

  if (millis() - Ultimo_Registro_ms >= Registro_Intervalo_ms) {
    Ultimo_Registro_ms = millis();
    const bool a_csv = (millis() - Ultimo_CSV_ms >= Registro_CSV_ms);
    if (a_csv) Ultimo_CSV_ms = millis();
    Registrar_Datos(a_csv);
  }
  Flush_Registro();
  Revisar_Escaneo();

  enviarDatosScope();
}
