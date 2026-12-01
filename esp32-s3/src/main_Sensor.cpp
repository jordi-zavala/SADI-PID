#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <math.h>
#include "DHT.h"

// ==========================================
// ACCESS POINT (ESP32-S3 = módem)
// ==========================================
const char* AP_SSID     = "ESP32-DHT22";
const char* AP_PASS     = "";   // red abierta (deja "" o pon >=8 chars para WPA2)
const int   AP_CHANNEL  = 1;
const int   AP_MAX_CONN = 4;
const bool  AP_HIDDEN   = false;

// ==========================================
// PINES / ACTUADORES  (todos válidos en ESP32-S3)
// ==========================================
#define TIPO_DHT DHT22
#define Dosificador_de_Humedad_EN_A 4
#define IN1_Humedad 5
#define IN3_Ventilador 6
#define Ventilador_EN_B 7
#define Sensor_DHT22_Sistema 15
#define Sensor_DHT22_Ambiental 16
#define RPWM_Calentador 17

DHT dht1(Sensor_DHT22_Sistema, TIPO_DHT);
DHT dht2(Sensor_DHT22_Ambiental, TIPO_DHT);

// ==========================================
// ESTADOS DE LOS ACTUADORES (editables)
// HIGH = encendido  /  LOW = apagado
// (si tu relé es activo-bajo, invierte el valor)
// ==========================================
int estadoDosificador    = HIGH;   // GPIO 4
int estadoIN1_Humedad    = HIGH;   // GPIO 5
int estadoIN3_Ventilador = LOW;    // GPIO 6
int estadoVentilador     = HIGH;   // GPIO 7

unsigned long ultimo_registro = 0;

// ==========================================
// SERVIDOR Y LOG
// ==========================================
WebServer server(80);
const char* LOG_FILE = "/registro.csv";

String bufferPendiente = "";
unsigned long ultimoFlush = 0;
const unsigned long FLUSH_INTERVAL = 30000;   // 30 s (súbelo a 300000 si quieres menos desgaste)

const int MAX_RAM_ENTRIES = 300;
String ramLog[MAX_RAM_ENTRIES];
int ramHead  = 0;
int ramCount = 0;

bool fsOk = false;

// ==========================================
// APLICAR ESTADOS A LOS PINES
// ==========================================
void aplicarEstados() {
  digitalWrite(Dosificador_de_Humedad_EN_A, estadoDosificador);
  digitalWrite(IN1_Humedad,                 estadoIN1_Humedad);
  digitalWrite(IN3_Ventilador,              estadoIN3_Ventilador);
  digitalWrite(Ventilador_EN_B,             estadoVentilador);
}

// ==========================================
// TIMESTAMP (por millis, sin NTP)
// ==========================================
String timestampActual() {
  char buf[24];
  snprintf(buf, sizeof(buf), "t=%lus", millis() / 1000UL);
  return String(buf);
}

// ==========================================
// LOG
// ==========================================
void agregarLinea(const String &linea) {
  ramLog[ramHead] = linea;
  ramHead = (ramHead + 1) % MAX_RAM_ENTRIES;
  if (ramCount < MAX_RAM_ENTRIES) ramCount++;

  bufferPendiente += linea;
  bufferPendiente += "\n";
}

void flushArchivo(bool forzar = false) {
  if (!fsOk) { ultimoFlush = millis(); return; }
  if (bufferPendiente.length() == 0) { ultimoFlush = millis(); return; }
  if (!forzar && (millis() - ultimoFlush < FLUSH_INTERVAL)) return;

  File f = LittleFS.open(LOG_FILE, FILE_APPEND);
  if (!f) { Serial.println("⚠️ No se pudo abrir el log."); return; }
  f.print(bufferPendiente);
  f.close();
  bufferPendiente = "";
  ultimoFlush = millis();
}

// ==========================================
// PÁGINA HTML
// ==========================================
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Registro DHT22 - ESP32-S3 AP</title>
<style>
  body{font-family:-apple-system,system-ui,sans-serif;margin:0;padding:16px;background:#f5f5f5;color:#222}
  h1{font-size:19px;margin-top:0}
  .card{background:#fff;border-radius:12px;padding:14px;box-shadow:0 1px 3px rgba(0,0,0,.1);margin-bottom:14px}
  .bar{display:flex;gap:10px;flex-wrap:wrap}
  a.btn,button{background:#2563eb;color:#fff;border:none;padding:10px 16px;border-radius:8px;
    font-size:14px;text-decoration:none;cursor:pointer}
  button.danger{background:#dc2626}
  table{border-collapse:collapse;width:100%;font-size:13px}
  th,td{padding:6px 8px;border-bottom:1px solid #eee;text-align:left}
  th{background:#fafafa;position:sticky;top:0}
  tr:hover{background:#f9fafb}
  .err{color:#dc2626;font-weight:600}.ok{color:#16a34a;font-weight:600}.warn{color:#d97706;font-weight:600}
  .wrap{max-height:65vh;overflow:auto;border:1px solid #eee;border-radius:8px}
  #info{color:#666;font-size:13px;margin:10px 0 0}
</style>
</head>
<body>
<h1>📊 Registro DHT22 — ESP32-S3 (AP)</h1>
<div class="card">
  <div class="bar">
    <a class="btn" href="/download">⬇️ Descargar CSV completo</a>
    <button onclick="cargar()">🔄 Actualizar</button>
    <button class="danger" onclick="borrar()">🗑️ Borrar registro</button>
  </div>
  <p id="info">Cargando…</p>
</div>
<div class="card">
  <div class="wrap">
    <table>
      <thead><tr>
        <th>Timestamp</th><th>T Sist (°C)</th><th>H Sist (%)</th>
        <th>T Amb (°C)</th><th>H Amb (%)</th><th>Estado</th>
      </tr></thead>
      <tbody id="tbody"></tbody>
    </table>
  </div>
</div>
<script>
async function cargar(){
  try{
    const r = await fetch('/api/data',{cache:'no-store'});
    const txt = await r.text();
    const lines = txt.split('\n').filter(l=>l.length>0);
    const tb = document.getElementById('tbody');
    tb.innerHTML='';
    for(let i=lines.length-1;i>=0;i--){
      const p = lines[i].split(',');
      if(p.length<6) continue;
      const est = p[5]||'';
      const cls = est==='OK' ? 'ok' : (est.indexOf('AMBOS')>=0 ? 'err' : 'warn');
      const tr=document.createElement('tr');
      tr.innerHTML=`<td>${p[0]}</td><td>${p[1]||'—'}</td><td>${p[2]||'—'}</td>
                    <td>${p[3]||'—'}</td><td>${p[4]||'—'}</td>
                    <td class="${cls}">${est}</td>`;
      tb.appendChild(tr);
    }
    document.getElementById('info').textContent=`Mostrando ${lines.length} registros recientes.`;
  }catch(e){document.getElementById('info').textContent='Error: '+e;}
}
async function borrar(){
  if(!confirm('¿Borrar todo el registro?')) return;
  await fetch('/borrar',{method:'POST'});
  cargar();
}
cargar(); setInterval(cargar, 5000);
</script>
</body>
</html>
)rawliteral";

void handleRoot()        { server.send_P(200, "text/html", HTML_PAGE); }

void handleDownload() {
  flushArchivo(true);
  if (!fsOk) { server.send(503, "text/plain", "FS no disponible"); return; }
  File f = LittleFS.open(LOG_FILE, FILE_READ);
  if (!f) { server.send(404, "text/plain", "Sin datos"); return; }
  server.sendHeader("Content-Disposition","attachment; filename=\"registro.csv\"");
  server.streamFile(f, "text/csv");
  f.close();
}

void handleApiData() {
  String out;
  out.reserve(ramCount * 65 + 64);
  int start = (ramCount < MAX_RAM_ENTRIES) ? 0 : ramHead;
  for (int i = 0; i < ramCount; i++) {
    out += ramLog[(start + i) % MAX_RAM_ENTRIES];
    out += "\n";
  }
  server.send(200, "text/plain", out);
}

void handleBorrar() {
  if (fsOk) {
    LittleFS.remove(LOG_FILE);
    File f = LittleFS.open(LOG_FILE, FILE_WRITE);
    if (f) { f.println("timestamp,t_sist,h_sist,t_amb,h_amb,estado"); f.close(); }
  }
  bufferPendiente = "";
  ramCount = 0; ramHead = 0;
  server.send(200, "text/plain", "OK");
}

// ==========================================
// LECTURA DHT — detecta NaN e Inf
// ==========================================
bool leerDHT(DHT &sensor, const char *nombre, float &temp, float &hum) {
  temp = sensor.readTemperature();
  hum  = sensor.readHumidity();

  bool errorT = isnan(temp) || isinf(temp);
  bool errorH = isnan(hum)  || isinf(hum);

  if (errorT && errorH) {
    Serial.print("❌ "); Serial.print(nombre);
    Serial.println(": FALLO TOTAL (T y H inválidas).");
    return false;
  }
  if (errorT) {
    Serial.print("⚠️  "); Serial.print(nombre);
    Serial.println(": TEMPERATURA inválida.");
    return false;
  }
  if (errorH) {
    Serial.print("⚠️  "); Serial.print(nombre);
    Serial.println(": HUMEDAD inválida.");
    return false;
  }
  return true;
}

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32-S3 DHT22 Logger (AP) ===");

  dht1.begin();
  dht2.begin();

  // Configurar los 4 actuadores como salidas digitales
  pinMode(Dosificador_de_Humedad_EN_A, OUTPUT);
  pinMode(IN1_Humedad,                 OUTPUT);
  pinMode(IN3_Ventilador,              OUTPUT);
  pinMode(Ventilador_EN_B,             OUTPUT);

  // Aplicar estados definidos al inicio del archivo
  aplicarEstados();

  // Mostrar estados por serial
  Serial.println("Estados iniciales:");
  Serial.printf("  Dosificador     (GPIO4): %s\n", estadoDosificador    == HIGH ? "HIGH" : "LOW");
  Serial.printf("  IN1 Humedad     (GPIO5): %s\n", estadoIN1_Humedad    == HIGH ? "HIGH" : "LOW");
  Serial.printf("  IN3 Ventilador  (GPIO6): %s\n", estadoIN3_Ventilador == HIGH ? "HIGH" : "LOW");
  Serial.printf("  Ventilador_EN_B (GPIO7): %s\n", estadoVentilador     == HIGH ? "HIGH" : "LOW");

  // Sistema de archivos
  fsOk = LittleFS.begin(true);
  if (!fsOk) {
    Serial.println("❌ Fallo al montar LittleFS — log en archivo deshabilitado.");
  } else {
    if (!LittleFS.exists(LOG_FILE)) {
      File f = LittleFS.open(LOG_FILE, FILE_WRITE);
      if (f) { f.println("timestamp,t_sist,h_sist,t_amb,h_amb,estado"); f.close(); }
    }
  }

  for (int i = 0; i < MAX_RAM_ENTRIES; i++) ramLog[i].reserve(80);
  bufferPendiente.reserve(2048);

  Serial.printf("Heap libre al inicio: %u bytes\n", ESP.getFreeHeap());

  // ---- WiFi: SOLO AP ----
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);

  bool ok = WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, AP_HIDDEN, AP_MAX_CONN);
  if (ok) {
    Serial.println("✅ Access Point creado");
    Serial.print("   SSID: "); Serial.println(AP_SSID);
    Serial.print("   Pass: "); Serial.println(AP_PASS);
    Serial.print("   URL:  http://"); Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("❌ Fallo al crear el AP");
  }

  server.on("/",         handleRoot);
  server.on("/download", handleDownload);
  server.on("/api/data", handleApiData);
  server.on("/borrar",   HTTP_POST, handleBorrar);
  server.begin();

  Serial.println("Esperando 10 s…");
  unsigned long tEst = millis();
  while (millis() - tEst < 10000) {
    server.handleClient();
    delay(10);
  }

  Serial.println("---------------------------------------------------------");
  Serial.println("Sistema (T/H)          ||      Ambiental (T/H)");
  Serial.println("---------------------------------------------------------");
  ultimo_registro = millis();
  ultimoFlush    = millis();
}

// ==========================================
// LOOP
// ==========================================
void loop() {
  server.handleClient();

  static unsigned long ultHeap = 0;
  if (millis() - ultHeap > 60000) {
    ultHeap = millis();
    Serial.printf("Heap libre: %u bytes\n", ESP.getFreeHeap());
  }

  // Margen real sobre los 2 s mínimos del DHT22
  if (millis() - ultimo_registro >= 2500) {
    ultimo_registro = millis();

    float t_sist = NAN, h_sist = NAN;
    float t_amb  = NAN, h_amb  = NAN;

    bool ok_sist = leerDHT(dht1, "SISTEMA (GPIO15)", t_sist, h_sist);
    bool ok_amb  = leerDHT(dht2, "AMBIENTAL (GPIO16)", t_amb, h_amb);

    Serial.print("Sistema: ");
    if (ok_sist) {
      Serial.print(t_sist, 1); Serial.print("C / ");
      Serial.print(h_sist, 1); Serial.print("%");
    } else Serial.print("ERROR");
    Serial.print("    ||    Ambiental: ");
    if (ok_amb) {
      Serial.print(t_amb, 1); Serial.print("C / ");
      Serial.print(h_amb, 1); Serial.print("%");
    } else Serial.print("ERROR");
    Serial.println();

    char ts[32];
    String tsStr = timestampActual();
    strncpy(ts, tsStr.c_str(), sizeof(ts) - 1);
    ts[sizeof(ts) - 1] = '\0';

    char bufLinea[160];

    if (ok_sist && ok_amb) {
      snprintf(bufLinea, sizeof(bufLinea),
               "%s,%.1f,%.1f,%.1f,%.1f,OK",
               ts, t_sist, h_sist, t_amb, h_amb);
    } else if (ok_sist) {
      snprintf(bufLinea, sizeof(bufLinea),
               "%s,%.1f,%.1f,,,ERROR_AMB", ts, t_sist, h_sist);
    } else if (ok_amb) {
      snprintf(bufLinea, sizeof(bufLinea),
               "%s,,,%.1f,%.1f,ERROR_SIST", ts, t_amb, h_amb);
    } else {
      snprintf(bufLinea, sizeof(bufLinea),
               "%s,,,,,AMBOS_ERROR", ts);
    }

    agregarLinea(String(bufLinea));
  }

  flushArchivo();
}