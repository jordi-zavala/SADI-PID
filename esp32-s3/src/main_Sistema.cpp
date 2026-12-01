#include <Arduino.h>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <DHT.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WiFiClientSecure.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <WebSocketsServer.h>

// ============================================================
// PINES
// ============================================================
#define TIPO_DHT DHT22
#define EN_Calentador 5
#define RPWM_Calentador 6
#define IN2_Humedad 7
#define IN4_Ventilador 15
#define Sensor_DHT22_Sistema 16
#define Sensor_DHT22_Ambiental 17
#define Ventilador_EN_B 18
#define Dosificador_de_Humedad_EN_A 8

// ============================================================
// VARIABLES DEL SISTEMA
// ============================================================
String usuarios_Permitidos[20];
String Nombre_Wifi_Guardado = "";
String Password_Wifi_Guardado = "";

// Configuración Puente H
constexpr int FREQ = 15000, RESOLUTION = 8;

float Feed_Forward_Temperatura, Feed_Forward_Humedad, Setpoint = 37.5, Setpoint_Humedad = 60.0, Temperatura_Ambiental;

// Configuración de los tiempos del sistema.
constexpr double Tiempo_Maximo_Ejecucion = 1.2e3, Tiempo_de_Muestreo = 2;
constexpr double Tiempo_de_Subida_Sistema = 172.0;
constexpr double Tiempo_de_Subida_Sistema_Temperatura = 172.0,
                 Tiempo_de_Retardo_Sistema_Temperatura = 4,
                 Tiempo_de_Subida_Sensor_Temperatura = 26.38,
                 Tiempo_de_Retardo_Sensor_Temperatura = 4.2;

constexpr double Tiempo_de_Subida_Sistema_Humedad = 100.0,
                 Tiempo_de_Retardo_Sistema_Humedad = 4.2,
                 Tiempo_de_Subida_Sensor_Humedad = 26.38,
                 Tiempo_de_Retardo_Sensor_Humedad = 5.0;

constexpr double K_Temperatura = 68.50, K_Humedad = 40;

// ============================================================
// VARIABLES PID
// ============================================================
float a0_T1 = 1 - exp(-Tiempo_de_Muestreo / Tiempo_de_Subida_Sistema_Temperatura);
float b0_T1 = 0.1;

float a0_H1 = 1 - exp(-Tiempo_de_Muestreo / Tiempo_de_Subida_Sistema_Humedad);
float b0_H1 = 0.1;

float Kpd = 0, Kid = 0, Kdd = 0;

float X0_Temperatura[4] = {0, 0, 0, 0};
float Y0_Temperatura[4] = {0, 0, 0, 0};
float X0_Humedad[4] = {0, 0, 0, 0};
float Y0_Humedad[4] = {0, 0, 0, 0};

float X0_PID_Temperatura[4] = {0, 0, 0, 0};
float Y0_PID_Temperatura[4] = {0, 0, 0, 0};
float X0_PID_Humedad[4] = {0, 0, 0, 0};
float Y0_PID_Humedad[4] = {0, 0, 0, 0};

float Offset_Temperatura = 0.0;
float Offset_Humedad = 0.0;

// ============================================================
// SENSORES DHT22
// ============================================================
DHT dht1(Sensor_DHT22_Sistema, TIPO_DHT);
DHT dht2(Sensor_DHT22_Ambiental, TIPO_DHT);

volatile float Point_Value_Humedad_Incubadora = NAN, Point_Value_Temperatura_Incubadora = NAN, Point_Value_Temperatura_Ambiental = NAN;
portMUX_TYPE muxSensors = portMUX_INITIALIZER_UNLOCKED;

// ============================================================
// TAREA DE SENSORES
// ============================================================
void Lectura_de_sensores(void *)
{
  TickType_t Ultimo = xTaskGetTickCount();
  for (;;)
  {
    float Lectura_De_Temperatura_Incubadora = dht1.readTemperature();
    float Lectura_De_Humedad_Incubadora = dht1.readHumidity();
    float Lectura_De_Temperatura_Ambiental = dht2.readTemperature();

    portENTER_CRITICAL(&muxSensors);
    if (!isnan(Lectura_De_Humedad_Incubadora)) Point_Value_Humedad_Incubadora = Lectura_De_Humedad_Incubadora;
    if (!isnan(Lectura_De_Temperatura_Incubadora)) Point_Value_Temperatura_Incubadora = Lectura_De_Temperatura_Incubadora;
    if (!isnan(Lectura_De_Temperatura_Ambiental)) Point_Value_Temperatura_Ambiental = Lectura_De_Temperatura_Ambiental;
    portEXIT_CRITICAL(&muxSensors);

    vTaskDelayUntil(&Ultimo, pdMS_TO_TICKS(Tiempo_de_Muestreo * 1000));
  }
}

// ============================================================
// CONTROL DE ACTUADORES (BTS7960 y L298N)
// ============================================================
void Controlar_Calentador_BTS7960(int velocidad) {
  ledcWrite(RPWM_Calentador, velocidad);
}

void Controlar_Humedificador_L298N(int velocidad) {
  digitalWrite(IN2_Humedad, HIGH);
  ledcWrite(Dosificador_de_Humedad_EN_A, velocidad);
}

// ============================================================
// FEED-FORWARD Y CÁLCULO DE OFFSET DINÁMICO
// ============================================================
void FeedForward()
{
  portENTER_CRITICAL(&muxSensors);
  Temperatura_Ambiental = Point_Value_Temperatura_Ambiental;
  portEXIT_CRITICAL(&muxSensors);

  Feed_Forward_Temperatura = 0.3 * (Setpoint - Temperatura_Ambiental) / K_Temperatura;
  Feed_Forward_Humedad = 0.3 * (Setpoint_Humedad - Temperatura_Ambiental) / K_Humedad;

  Offset_Temperatura = (1.0 - a0_T1) * Temperatura_Ambiental - b0_T1 * Feed_Forward_Temperatura;
  Offset_Humedad = (1.0 - a0_H1) * 50.0 - b0_H1 * Feed_Forward_Humedad;
}

// ============================================================
// ECUACIONES DE DIFERENCIAS Y PID
// ============================================================
void Calculo_Temperatura()
{
  Y0_Temperatura[0] = Y0_Temperatura[1] * a0_T1 + X0_Temperatura[1] * b0_T1 + Offset_Temperatura;
  for (int i = 3; i > 0; i--) {
    X0_Temperatura[i] = X0_Temperatura[i - 1];
    Y0_Temperatura[i] = Y0_Temperatura[i - 1];
  }
}

void Calculo_Humedad()
{
  Y0_Humedad[0] = Y0_Humedad[1] * a0_H1 + X0_Humedad[1] * b0_H1 + Offset_Humedad;
  for (int i = 3; i > 0; i--) {
    X0_Humedad[i] = X0_Humedad[i - 1];
    Y0_Humedad[i] = Y0_Humedad[i - 1];
  }
}

void Calculo_PID_Temperatura()
{
  Calculo_Temperatura();
  X0_PID_Temperatura[0] = Setpoint - Point_Value_Temperatura_Incubadora;
  Y0_PID_Temperatura[0] = Y0_PID_Temperatura[1] +
                          X0_PID_Temperatura[0] * (Kpd + Kid + Kdd) -
                          X0_PID_Temperatura[1] * (Kpd + 2 * Kdd) +
                          X0_PID_Temperatura[2] * Kdd;
  for (int i = 3; i > 0; i--) {
    X0_PID_Temperatura[i] = X0_PID_Temperatura[i - 1];
    Y0_PID_Temperatura[i] = Y0_PID_Temperatura[i - 1];
  }
}

void Calculo_PID_Humedad()
{
  Calculo_Humedad();
  X0_PID_Humedad[0] = Setpoint_Humedad - Point_Value_Humedad_Incubadora;
  Y0_PID_Humedad[0] = Y0_PID_Humedad[1] +
                      X0_PID_Humedad[0] * (Kpd + Kid + Kdd) -
                      X0_PID_Humedad[1] * (Kpd + 2 * Kdd) +
                      X0_PID_Humedad[2] * Kdd;
  for (int i = 3; i > 0; i--) {
    X0_PID_Humedad[i] = X0_PID_Humedad[i - 1];
    Y0_PID_Humedad[i] = Y0_PID_Humedad[i - 1];
  }
}

void Configuracion_PID(float Tau, float Retardo_sys, float Retardo_Sensor, float Gananica_Planta)
{
  const double Kp = (Tau * 0.6) / (Gananica_Planta * (Retardo_Sensor + Retardo_sys + Tiempo_de_Muestreo) * 2.0),
               Ti = Tiempo_de_Subida_Sistema,
               Td = 0.0;
  Kid = (Kp * Tiempo_de_Muestreo) / Ti;
  Kdd = (Kp * Td) / Tiempo_de_Muestreo;
  Kpd = Kp;
}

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
const char* ARCHIVO_WIFI  = "/WIFI/Interfaz_WiFi.html";
const char* ARCHIVO_SCOPE = "/Scope/Interfaz_Scope.html";

DNSServer dnsServer;
WebServer webServer(80);
WebSocketsServer wsServer(81);
Preferences preferences;

unsigned long ultimoWS = 0;

// ============================================================
// UTILIDADES
// ============================================================
String tipoMime(const String& path) {
    if (path.endsWith(".html")) return "text/html";
    if (path.endsWith(".css"))  return "text/css";
    if (path.endsWith(".js"))   return "application/javascript";
    if (path.endsWith(".json")) return "application/json";
    if (path.endsWith(".png"))  return "image/png";
    if (path.endsWith(".webp")) return "image/webp";
    if (path.endsWith(".svg"))  return "image/svg+xml";
    if (path.endsWith(".ico"))  return "image/x-icon";
    return "text/plain";
}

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

String numJson(float v) {
    return isfinite(v) ? String(v, 2) : String("null");
}

bool enviarArchivo(String path) {
    if (path.endsWith("/")) path += "index.html";
    if (path.startsWith("/Proyecto_Incubadora")) path.remove(0, strlen("/Proyecto_Incubadora"));
    if (path.startsWith("/data/")) path.remove(0, 5);

    if (!LittleFS.exists(path)) return false;
    File file = LittleFS.open(path, "r");
    if (!file || file.isDirectory()) { if (file) file.close(); return false; }

    webServer.sendHeader("Cache-Control", "no-cache");
    webServer.streamFile(file, tipoMime(path));
    file.close();
    return true;
}

void redirigir(const String& destino) {
    webServer.sendHeader("Location", destino, true);
    webServer.send(302, "text/plain", "");
}

// ============================================================
// FUNCIONES DEL SERVIDOR WEB
// ============================================================
void manejarRaiz() {
    redirigir(Modo_Portal ? RUTA_WIFI : RUTA_SCOPE);
}

void manejarPaginaWifi() {
    if (!enviarArchivo(ARCHIVO_WIFI))
        webServer.send(404, "text/plain", "404: falta /WIFI/Interfaz_WiFi.html (ejecuta: pio run --target uploadfs)");
}

void manejarPaginaScope() {
    if (!enviarArchivo(ARCHIVO_SCOPE))
        webServer.send(404, "text/plain", "404: falta /Scope/Interfaz_Scope.html (ejecuta: pio run --target uploadfs)");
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
    WiFi.setSleep(false); // Desactiva el ahorro de energía para mejorar el escaneo
    int n = WiFi.scanNetworks();
    
    // Si devuelve menos de 0 (error) o 0 (sin redes), reintentar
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

// Cada pulsación de "Volver a escanear" reinicia el radio WiFi para evitar conflictos
void manejarEscanear() {
    bool eraPortal = Modo_Portal;
    
    // 1. Apagar el WiFi por completo para resetear el hardware
    WiFi.mode(WIFI_OFF);
    delay(1000);
    
    // 2. Poner en modo STA para escanear
    WiFi.mode(WIFI_STA);
    delay(100);

    // 3. Escanear
    int n = escanearRedes();
    
    // 4. Restaurar modo AP+STA si estábamos en el portal
    if (eraPortal) {
        WiFi.mode(WIFI_AP_STA);
        WiFi.softAP(AP_SSID);
    }

    if (n >= 0) Redes_Cache = construirListaRedes(n);
    WiFi.scanDelete();
    Serial.println("/escanear -> " + String(n) + " redes");
    webServer.send(200, "application/json", Redes_Cache);
}

void manejarDiag() {
    String t;
    t += "modo=" + String((int)WiFi.getMode()) + "  (1=STA, 2=AP, 3=AP+STA)\n";
    t += "portal=" + String(Modo_Portal ? "si" : "no") + "\n";
    t += "sta_status=" + String((int)WiFi.status()) + "  (3=conectado, 1=no encontro red, 6=desconectado)\n";
    t += "ap_ip=" + WiFi.softAPIP().toString() + "\n";
    t += "ap_clientes=" + String(WiFi.softAPgetStationNum()) + "\n";
    t += "ultimo_escaneo=" + String(Ultimo_Codigo_Scan) + "  (>=0 redes, -2 fallo)\n";
    t += "redes=" + Redes_Cache + "\n";
    t += "heap_libre=" + String(ESP.getFreeHeap()) + "\n";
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
    delay(1000);
    ESP.restart();
}

// Redirige a la IP real del AP para evitar que el Portal Cautivo se trabe
void manejarPortalCautivo() {
    String url = "http://" + WiFi.softAPIP().toString() + RUTA_WIFI;
    webServer.sendHeader("Location", url, true);
    webServer.send(302, "text/plain", "");
}

void manejarNoEncontrado() {
    if (enviarArchivo(webServer.uri())) return;

    if (Modo_Portal) {
        redirigir("http://" + WiFi.softAPIP().toString() + RUTA_WIFI);
        return;
    }
    webServer.send(404, "text/plain", "404: Archivo no encontrado");
}

// ============================================================
// FUNCIONES WEBSOCKET
// ============================================================
void onWsEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
    if (type == WStype_TEXT) {
        String msg = String((char*)payload);
        if (msg == "ping") {
            wsServer.sendTXT(num, "pong");
        }
    }
}

void enviarDatosScope() {
    if (millis() - ultimoWS < 250) return;
    ultimoWS = millis();

    if (wsServer.connectedClients() == 0) return;

    float pv, hum;
    portENTER_CRITICAL(&muxSensors);
    pv  = Point_Value_Temperatura_Incubadora;
    hum = Point_Value_Humedad_Incubadora;
    portEXIT_CRITICAL(&muxSensors);

    String json = "{";
    json += "\"sp\":"   + numJson(Setpoint) + ",";
    json += "\"pv\":"   + numJson(pv) + ",";
    json += "\"err\":"  + numJson(Setpoint - pv) + ",";
    json += "\"ctrl\":" + numJson(Y0_PID_Temperatura[0]) + ",";
    json += "\"pv2\":"  + numJson(hum);
    json += "}";

    wsServer.broadcastTXT(json);
}

unsigned long Tiempo_Actual, Tiempo_Anterior;

// ============================================================
// SETUP Y LOOP PRINCIPAL
// ============================================================
void setup()
{
  Serial.begin(115200);
  Tiempo_Anterior = micros();

  pinMode(EN_Calentador, OUTPUT);
  pinMode(RPWM_Calentador, OUTPUT);
  pinMode(IN2_Humedad, OUTPUT);
  pinMode(Dosificador_de_Humedad_EN_A, OUTPUT);
  pinMode(IN4_Ventilador, OUTPUT);
  pinMode(Ventilador_EN_B, OUTPUT);
  pinMode(Sensor_DHT22_Sistema, INPUT);
  pinMode(Sensor_DHT22_Ambiental, INPUT);

  digitalWrite(EN_Calentador, HIGH);     
  digitalWrite(IN4_Ventilador, HIGH);    
  digitalWrite(Ventilador_EN_B, HIGH);
  digitalWrite(IN2_Humedad, LOW);
  digitalWrite(Dosificador_de_Humedad_EN_A, LOW);

  dht1.begin();
  dht2.begin();

  ledcAttach(RPWM_Calentador, FREQ, RESOLUTION);
  ledcAttach(Dosificador_de_Humedad_EN_A, FREQ, RESOLUTION);

  Configuracion_PID(Tiempo_de_Subida_Sistema_Temperatura, Tiempo_de_Retardo_Sistema_Temperatura, Tiempo_de_Retardo_Sensor_Temperatura, K_Temperatura);

  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS mount falló");
  }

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
  webServer.on("/escanear", HTTP_GET, manejarEscanear);
  webServer.on("/diag", HTTP_GET, manejarDiag);
  webServer.on("/guardar", HTTP_POST, manejarGuardar);
  
  // --- PORTAL CAUTIVO (Evita que las apps del sistema se queden trabadas) ---
  webServer.on("/generate_204", HTTP_GET, manejarPortalCautivo);        // Android
  webServer.on("/hotspot-detect.html", HTTP_GET, manejarPortalCautivo); // Apple (iOS/Mac)
  webServer.on("/connecttest.txt", HTTP_GET, manejarPortalCautivo);     // Windows 10/11
  webServer.on("/fwlink", HTTP_GET, manejarPortalCautivo);              // Windows
  webServer.on("/ncsi.txt", HTTP_GET, manejarPortalCautivo);            // Windows antiguo

  webServer.onNotFound(manejarNoEncontrado);

  // ====== CONEXIÓN WIFI ======
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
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
    escaneoInicial();
  }

  if (MDNS.begin(HOST_MDNS)) {
    MDNS.addService("http", "tcp", 80);
  }

  IPAddress ipActual = Modo_Portal ? WiFi.softAPIP() : WiFi.localIP();
  Serial.println("--- Links ---");
  Serial.println("WiFi : http://" + ipActual.toString() + RUTA_WIFI);
  Serial.println("Scope: http://" + ipActual.toString() + RUTA_SCOPE);
  Serial.println("(o con nombre: http://" + String(HOST_MDNS) + ".local" + RUTA_SCOPE + ")");

  // ====== INICIO SERVIDORES, WEBSOCKET Y TAREAS ======
  webServer.begin();
  wsServer.onEvent(onWsEvent);
  wsServer.begin();
  xTaskCreatePinnedToCore(Lectura_de_sensores, "DHT", 4096, nullptr, 1, nullptr, 0);
}

void loop()
{
  if (Modo_Portal) dnsServer.processNextRequest();

  webServer.handleClient();
  wsServer.loop();

  Tiempo_Actual = micros();

  if (Tiempo_Actual - Tiempo_Anterior >= Tiempo_de_Muestreo * 1000000)
  {
    Tiempo_Anterior = Tiempo_Actual;

    FeedForward();

    if (!isnan(Point_Value_Temperatura_Incubadora) && !isnan(Point_Value_Humedad_Incubadora))
    {
      Calculo_PID_Temperatura();
      Calculo_PID_Humedad();

      int Salida_Calentador = constrain((int)Y0_PID_Temperatura[0], 0, 255);
      int Salida_Humedad = constrain((int)Y0_PID_Humedad[0], 0, 255);

      Controlar_Calentador_BTS7960(Salida_Calentador);
      Controlar_Humedificador_L298N(Salida_Humedad);
    }
  }

  enviarDatosScope();
}