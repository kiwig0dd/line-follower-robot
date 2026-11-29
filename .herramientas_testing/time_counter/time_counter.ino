
#include <WiFi.h>
#include <Preferences.h>
#include <string.h>
#include <stdlib.h>

const char* ssid = "parangaricutirimicuaro";
const char* password = "88888888";

WiFiServer server(80);
Preferences preferencias;

#define LED 8
#define LED_ON LOW
#define LED_OFF HIGH
#define BUZZER 7

const int VUELTAS = 3;
const int SENSOR = 0;
const int LEDS[VUELTAS] = { 1, 3, 4 };

const unsigned long BLOQUEO_MS = 3000;
const unsigned long TIEMPO_MAX_VUELTA_MS = 20000;

enum Funciones {
  PARADO,
  ARMADO,
  CORRIENDO,
  TERMINADO
};

Funciones funcionActual = PARADO;

unsigned long tiemposVuelta[VUELTAS];
int vueltaActual = 0;
unsigned long tiempoReferencia = 0;

volatile bool sensorActivo = false;
volatile bool hayDeteccion = false;
volatile unsigned long tiempoDeteccion = 0;
volatile unsigned long ultimaAceptada = 0;

const size_t MAX_LINEA = 32;
char linea[MAX_LINEA];
size_t largo = 0;

const size_t MAX_BODY = 256;

// ====================== ESTADÍSTICAS QTR ======================

struct EstadisticasCalibracion {
  uint16_t minimoMasBajo;
  uint16_t maximoMasAlto;
  uint16_t rangoMasPequeno;
  bool valida;
};

EstadisticasCalibracion estadisticas;
bool estadisticasRecibidas = false;

// ====================== INTERRUPCIÓN ======================

void IRAM_ATTR alDetectar() {
  if (!sensorActivo) return;

  unsigned long ahora = millis();

  if (ahora - ultimaAceptada >= BLOQUEO_MS) {
    ultimaAceptada = ahora;
    tiempoDeteccion = ahora;
    hayDeteccion = true;
  }
}

bool leerDeteccion(unsigned long& t) {
  if (!hayDeteccion) return false;

  noInterrupts();
  t = tiempoDeteccion;
  hayDeteccion = false;
  interrupts();

  return true;
}

// ====================== LEDS ======================

void apagarLeds() {
  for (int i = 0; i < VUELTAS; i++) {
    digitalWrite(LEDS[i], LOW);
  }
}

// ====================== BUZZER ======================

void sonido(int frecuencia, int duracion) {
  tone(BUZZER, frecuencia, duracion);
  delay(duracion);
  noTone(BUZZER);
}

void sonidoVuelta() {
  sonido(1500, 120);
}

void sonidoFinal() {
  sonido(1000, 180);
  delay(70);
  sonido(1400, 180);
  delay(70);
  sonido(1900, 450);
}

void sonidoCalibracion() {
  sonido(1800, 120);
  delay(60);
  sonido(2200, 250);
}

// ====================== SECUENCIA LED PARADO ======================

const unsigned long PASO_APAGADO_MS = 1000;
const unsigned long PASO_LED_MS = 500;

int pasoParado = 0;
unsigned long inicioPaso = 0;

void mostrarPasoParado() {
  apagarLeds();

  if (pasoParado >= 1) {
    digitalWrite(LEDS[pasoParado - 1], HIGH);
  }
}

void reiniciarSecuenciaParado() {
  pasoParado = 0;
  inicioPaso = millis();
  mostrarPasoParado();
}

void secuenciaParado() {
  unsigned long duracion =
    (pasoParado == 0) ? PASO_APAGADO_MS : PASO_LED_MS;

  if (millis() - inicioPaso >= duracion) {
    pasoParado = (pasoParado + 1) % (VUELTAS + 1);
    inicioPaso = millis();
    mostrarPasoParado();
  }
}

// ====================== CRONÓMETRO ======================

void contarSalida() {
  apagarLeds();

  for (int i = 0; i < VUELTAS; i++) {
    digitalWrite(LEDS[i], HIGH);

    Serial.printf("%d..\n", i + 1);

    sonido(1200 + (i * 300), 250);
    delay(750);

    digitalWrite(LEDS[i], LOW);
  }

  Serial.println("YA!");
  sonido(2000, 350);
}

void iniciarPrueba() {
  noInterrupts();

  sensorActivo = false;
  hayDeteccion = false;
  tiempoDeteccion = 0;

  interrupts();

  vueltaActual = 0;

  for (int i = 0; i < VUELTAS; i++) {
    tiemposVuelta[i] = 0;
  }

  contarSalida();

  noInterrupts();

  hayDeteccion = false;
  ultimaAceptada = millis() - BLOQUEO_MS;
  sensorActivo = true;

  interrupts();

  funcionActual = ARMADO;

  Serial.println("Esperando salida del robot.... . . .");
}

void detenerTodo() {
  detachInterrupt(digitalPinToInterrupt(SENSOR));

  noInterrupts();

  sensorActivo = false;
  hayDeteccion = false;
  tiempoDeteccion = 0;
  ultimaAceptada = 0;

  interrupts();

  noTone(BUZZER);

  vueltaActual = 0;
  tiempoReferencia = 0;

  for (int i = 0; i < VUELTAS; i++) {
    tiemposVuelta[i] = 0;
    digitalWrite(LEDS[i], LOW);
  }

  funcionActual = PARADO;

  digitalWrite(LED, LED_OFF);

  reiniciarSecuenciaParado();

  attachInterrupt(digitalPinToInterrupt(SENSOR), alDetectar, FALLING);
}

void imprimirResumen() {
  unsigned long total = 0;

  Serial.println("\n >>> RESULTADOS <<<");

  for (int i = 0; i < VUELTAS; i++) {
    Serial.printf("Vuelta N°%d: %.3f s\n",
                  i + 1, tiemposVuelta[i] / 1000.0);

    total += tiemposVuelta[i];
  }

  Serial.printf("Total: %.3f s\n", total / 1000.0);
}

// ====================== COMANDOS SERIE ======================

void ejecutarComando(char* cmd) {
  while (*cmd == ' ') cmd++;

  for (char* p = cmd; *p; p++) {
    *p = toupper(*p);
  }

  if (strcmp(cmd, "START") == 0) {
    if (funcionActual == PARADO || funcionActual == TERMINADO) {
      iniciarPrueba();
    } else {
      Serial.println("Ya hay una prueba en curso (usa RESET)");
    }

  } else if (strcmp(cmd, "RESET") == 0) {
    detenerTodo();
    Serial.println("OK RESET");

  } else if (strcmp(cmd, "ESTADO") == 0) {
    const char* nombres[] = {
      "PARADO", "ARMADO", "CORRIENDO", "TERMINADO"
    };

    Serial.printf("ESTADO %s | vueltas completadas: %d/%d\n",
                  nombres[funcionActual], vueltaActual, VUELTAS);

  } else {
    Serial.printf("Comando desconocido: %s\n", cmd);
  }
}

void leerSerial() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\r') continue;

    if (c == '\n') {
      linea[largo] = '\0';

      if (largo > 0) {
        ejecutarComando(linea);
      }

      largo = 0;

    } else if (largo < MAX_LINEA - 1) {
      linea[largo++] = c;

    } else {
      largo = 0;
    }
  }
}

const char* obtenerEstado() {
  const char* nombres[] = {
    "PARADO", "ARMADO", "CORRIENDO", "TERMINADO"
  };

  return nombres[funcionActual];
}

// ====================== RESPUESTAS HTTP ======================

void responder(WiFiClient& client, int codigo, const char* mensaje) {
  client.printf("HTTP/1.1 %d %s\r\n", codigo, mensaje);
  client.println("Content-Type: text/plain; charset=utf-8");
  client.println("Connection: close");
  client.println();
  client.println(mensaje);
}

// ====================== DATOS DEL CRONÓMETRO ======================

void enviarDatos(WiFiClient& client) {
  unsigned long total = 0;

  for (int i = 0; i < VUELTAS; i++) {
    total += tiemposVuelta[i];
  }

  unsigned long cronometro = total;

  if (funcionActual == CORRIENDO) {
    cronometro += millis() - tiempoReferencia;
  }

  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json; charset=utf-8");
  client.println("Cache-Control: no-store");
  client.println("Connection: close");
  client.println();

  client.print("{\"estado\":\"");
  client.print(obtenerEstado());

  client.print("\",\"vueltas\":");
  client.print(vueltaActual);

  client.print(",\"cronometro_ms\":");
  client.print(cronometro);

  client.print(",\"total_ms\":");
  client.print(total);

  client.print(",\"tiempos_ms\":[");

  for (int i = 0; i < VUELTAS; i++) {
    client.print(tiemposVuelta[i]);

    if (i < VUELTAS - 1) {
      client.print(",");
    }
  }

  client.println("]}");
}

// ====================== DATOS DE CALIBRACIÓN ======================

void enviarEstadisticas(WiFiClient& client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json; charset=utf-8");
  client.println("Cache-Control: no-store");
  client.println("Connection: close");
  client.println();

  client.print("{\"disponible\":");
  client.print(estadisticasRecibidas ? "true" : "false");

  client.print(",\"minimo_mas_bajo\":");
  client.print(estadisticas.minimoMasBajo);

  client.print(",\"maximo_mas_alto\":");
  client.print(estadisticas.maximoMasAlto);

  client.print(",\"rango_mas_pequeno\":");
  client.print(estadisticas.rangoMasPequeno);

  client.println("}");
}

// ====================== RECEPCIÓN DE ESTADÍSTICAS ======================

bool leerValorJSON(const char* cuerpo, const char* nombre,
                   uint16_t& valor) {
  char clave[40];

  snprintf(clave, sizeof(clave), "\"%s\"", nombre);

  const char* p = strstr(cuerpo, clave);

  if (!p) return false;

  p = strchr(p, ':');

  if (!p) return false;

  p++;

  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
    p++;
  }

  if (*p < '0' || *p > '9') return false;

  char* fin;
  long numero = strtol(p, &fin, 10);

  if (fin == p || numero < 0 || numero > 4095) {
    return false;
  }

  valor = (uint16_t)numero;

  return true;
}

bool guardarEstadisticas(const char* cuerpo) {
  EstadisticasCalibracion nueva;

  if (!leerValorJSON(cuerpo, "minimo_mas_bajo",
                     nueva.minimoMasBajo)) {
    return false;
  }

  if (!leerValorJSON(cuerpo, "maximo_mas_alto",
                     nueva.maximoMasAlto)) {
    return false;
  }

  if (!leerValorJSON(cuerpo, "rango_mas_pequeno",
                     nueva.rangoMasPequeno)) {
    return false;
  }

  if (nueva.maximoMasAlto < nueva.minimoMasBajo) {
    return false;
  }

  nueva.valida = true;

  size_t guardado = preferencias.putBytes(
    "estadisticas", &nueva, sizeof(nueva));

  if (guardado != sizeof(nueva)) {
    return false;
  }

  estadisticas = nueva;
  estadisticasRecibidas = true;

  Serial.println("Estadisticas QTR-8A recibidas y guardadas.");

  Serial.printf("Minimo mas bajo: %u\n",
                estadisticas.minimoMasBajo);

  Serial.printf("Maximo mas alto: %u\n",
                estadisticas.maximoMasAlto);

  Serial.printf("Rango mas pequeno: %u\n",
                estadisticas.rangoMasPequeno);

  sonidoCalibracion();

  return true;
}

bool cargarEstadisticas() {
  if (!preferencias.isKey("estadisticas")) {
    return false;
  }

  if (preferencias.getBytesLength("estadisticas") != sizeof(EstadisticasCalibracion)) {
    return false;
  }

  EstadisticasCalibracion guardadas;

  if (preferencias.getBytes("estadisticas", &guardadas,
                            sizeof(guardadas))
      != sizeof(guardadas)) {
    return false;
  }

  if (!guardadas.valida) {
    return false;
  }

  if (guardadas.maximoMasAlto < guardadas.minimoMasBajo) {
    return false;
  }

  estadisticas = guardadas;
  estadisticasRecibidas = true;

  return true;
}

// ====================== PÁGINA WEB ======================

void enviarPagina(WiFiClient& client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=utf-8");
  client.println("Cache-Control: no-store");
  client.println("Connection: close");
  client.println();

  client.print(F(R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Seguidor de Lineas</title>
<style>
* { box-sizing: border-box; }
body {
  margin: 0;
  background: #000;
  color: white;
  font-family: Consolas;
  padding: 20px;
}
.contenedor {
  max-width: 700px;
  margin: auto;
}
h1 {
  text-align: center;
  color: #8968CD;
}
.tarjeta {
  background: #301934;
  padding: 22px;
  border-radius: 15px;
  margin-top: 18px;
}
.etiqueta {
  color: #ddd;
  font-size: 14px;
}
.tiempo {
  font-size: clamp(48px, 12vw, 76px);
  font-weight: bold;
  text-align: center;
  margin: 22px 0;
  font-family: monospace;
  letter-spacing: 2px;
  color: #fff;
}
.estado {
  text-align: center;
  color: #8968CD;
  font-weight: bold;
}
table {
  width: 100%;
  border-collapse: collapse;
  margin-top: 15px;
}
td, th {
  padding: 12px;
  border-bottom: 1px solid #334155;
  text-align: center;
}
button {
  width: 48%;
  padding: 16px;
  border: none;
  border-radius: 10px;
  font-size: 16px;
  font-weight: bold;
  cursor: pointer;
  color: white;
}
.botones {
  display: flex;
  justify-content: space-between;
  margin-top: 20px;
  font-family: Consolas;
  gap: 10px;
}
.start { background: #16a34a; }
.reset { background: #dc2626; }
button:active { opacity: 0.7; }
.conexion {
  text-align: center;
  font-size: 13px;
  color: #94a3b8;
  margin-top: 20px;
}
</style>
</head>
<body>
<div class="contenedor">

<div class="tarjeta">
  <div class="etiqueta">CRONÓMETRO</div>
  <div class="tiempo" id="cronometro">00:00.000</div>
  <div class="estado" id="estado">PARADO</div>
</div>

<div class="tarjeta">
  <h2>Registro de vueltas</h2>
  <table>
    <tr><th>Vuelta</th><th>Tiempo</th></tr>
    <tr><td>Vuelta 1</td><td id="v1">--</td></tr>
    <tr><td>Vuelta 2</td><td id="v2">--</td></tr>
    <tr><td>Vuelta 3</td><td id="v3">--</td></tr>
  </table>

  <p id="contador">Vueltas completadas: 0/3</p>
  <p class="etiqueta">TIEMPO TOTAL ACUMULADO</p>

  <div style="font-size:28px;font-weight:bold;text-align:center;font-family:monospace" id="total">
    00:00.000
  </div>
</div>

<div class="botones">
  <button class="start" onclick="comando('start')">INICIAR</button>
  <button class="reset" onclick="comando('reset')">REINICIAR</button>
</div>

<div class="tarjeta">
  <h2>Calibracion QTR-8A</h2>

  <p id="estadoCalibracion">Consultando calibracion...</p>

  <h3>Datos para la tabla de resultados</h3>

  <table>
    <tr>
      <th>Minimo mas bajo</th>
      <th>Maximo mas alto</th>
      <th>Rango mas pequeño</th>
    </tr>
    <tr>
      <td id="minimoMasBajo">--</td>
      <td id="maximoMasAlto">--</td>
      <td id="rangoMasPequeno">--</td>
    </tr>
  </table>
</div>

<div class="conexion" id="conexion">
  Conectando con ESP32...
</div>

</div>

<script>
function formato(ms) {
  ms = Math.max(0, Number(ms) || 0);

  const horas = Math.floor(ms / 3600000);
  const minutos = Math.floor((ms % 3600000) / 60000);
  const segundos = Math.floor((ms % 60000) / 1000);
  const milisegundos = Math.floor(ms % 1000);

  return String(minutos + horas * 60).padStart(2, '0')
    + ':'
    + String(segundos).padStart(2, '0')
    + '.'
    + String(milisegundos).padStart(3, '0');
}

async function actualizar() {
  try {
    const respuesta = await fetch('/data');
    const datos = await respuesta.json();

    document.getElementById('estado').textContent = datos.estado;
    document.getElementById('cronometro').textContent =
      formato(datos.cronometro_ms);

    document.getElementById('total').textContent =
      formato(datos.total_ms);

    document.getElementById('contador').textContent =
      "Vueltas completadas: " + datos.vueltas + "/3";

    for (let i = 0; i < 3; i++) {
      const elemento = document.getElementById('v' + (i + 1));

      elemento.textContent = datos.tiempos_ms[i] > 0
        ? formato(datos.tiempos_ms[i])
        : "--";
    }

    document.getElementById('conexion').textContent =
      "ESP32 conectado correctamente";

  } catch (error) {
    document.getElementById('conexion').textContent =
      "Sin conexion con el ESP32";
  }
}

async function actualizarCalibracion() {
  try {
    const respuesta = await fetch('/estadisticas-data');
    const datos = await respuesta.json();

    const estado = document.getElementById('estadoCalibracion');

    if (!datos.disponible) {
      estado.textContent =
        "Todavia no se han recibido estadisticas de calibracion.";

      document.getElementById('minimoMasBajo').textContent = "--";
      document.getElementById('maximoMasAlto').textContent = "--";
      document.getElementById('rangoMasPequeno').textContent = "--";

      return;
    }

    estado.textContent =
      "Ultimas estadisticas recibidas y guardadas en memoria.";

    document.getElementById('minimoMasBajo').textContent =
      datos.minimo_mas_bajo;

    document.getElementById('maximoMasAlto').textContent =
      datos.maximo_mas_alto;

    document.getElementById('rangoMasPequeno').textContent =
      datos.rango_mas_pequeno;

  } catch (error) {
    document.getElementById('estadoCalibracion').textContent =
      "No se pudieron consultar las estadisticas.";
  }
}

async function comando(nombre) {
  try {
    await fetch('/' + nombre);
    actualizar();
  } catch (error) {
    document.getElementById('conexion').textContent =
      "Error al enviar comando";
  }
}

actualizar();
actualizarCalibracion();

setInterval(actualizar, 100);
setInterval(actualizarCalibracion, 3000);
</script>

</body>
</html>
)rawliteral"));
}

// ====================== SERVIDOR WEB ======================

void serverClient() {
  WiFiClient client = server.available();

  if (!client) return;

  client.setTimeout(100);

  unsigned long inicio = millis();

  while (!client.available() && millis() - inicio < 200) {
    delay(1);
  }

  if (!client.available()) {
    client.stop();
    return;
  }

  String request = client.readStringUntil('\n');
  request.trim();

  if (request.length() == 0) {
    client.stop();
    return;
  }

  int contentLength = 0;
  bool finHeaders = false;

  while (client.connected() && millis() - inicio < 1000) {
    String header = client.readStringUntil('\n');
    header.trim();

    if (header.length() == 0) {
      finHeaders = true;
      break;
    }

    String headerLower = header;
    headerLower.toLowerCase();

    if (headerLower.startsWith("content-length:")) {
      contentLength =
        header.substring(header.indexOf(':') + 1).toInt();
    }
  }

  if (request.startsWith("GET /data")) {
    enviarDatos(client);

  } else if (request.startsWith("GET /estadisticas-data")) {
    enviarEstadisticas(client);

  } else if (request.startsWith("POST /estadisticas")) {
    if (!finHeaders || contentLength <= 0 || contentLength >= MAX_BODY) {

      responder(client, 400, "Solicitud invalida");

    } else {
      char cuerpo[MAX_BODY];

      int recibidos = 0;
      unsigned long inicioBody = millis();

      while (recibidos < contentLength && millis() - inicioBody < 1000) {

        if (client.available()) {
          int cantidad = client.read(
            (uint8_t*)cuerpo + recibidos,
            contentLength - recibidos);

          if (cantidad > 0) {
            recibidos += cantidad;
          }

        } else {
          delay(1);
        }
      }

      cuerpo[recibidos] = '\0';

      if (recibidos != contentLength) {
        responder(client, 400, "Cuerpo incompleto");

      } else if (guardarEstadisticas(cuerpo)) {
        responder(client, 200, "Estadisticas guardadas");

      } else {
        responder(client, 400, "Estadisticas invalidas");
      }
    }

  } else if (request.startsWith("GET /start")) {
    char cmd[] = "START";
    ejecutarComando(cmd);
    responder(client, 200, "START OK");

  } else if (request.startsWith("GET /reset")) {
    char cmd[] = "RESET";
    ejecutarComando(cmd);
    responder(client, 200, "RESET OK");

  } else if (request.startsWith("GET / ")) {
    enviarPagina(client);

  } else {
    responder(client, 404, "No encontrado");
  }

  client.stop();
}

// ====================== SETUP ======================

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(LED, OUTPUT);
  digitalWrite(LED, LED_OFF);

  pinMode(BUZZER, OUTPUT);
  noTone(BUZZER);

  sonido(2000, 180);

  preferencias.begin("seguidor", false);

  estadisticasRecibidas = cargarEstadisticas();

  if (estadisticasRecibidas) {
    Serial.println("Estadisticas anteriores recuperadas.");

    Serial.printf("Minimo mas bajo: %u\n",
                  estadisticas.minimoMasBajo);

    Serial.printf("Maximo mas alto: %u\n",
                  estadisticas.maximoMasAlto);

    Serial.printf("Rango mas pequeno: %u\n",
                  estadisticas.rangoMasPequeno);
  } else {
    Serial.println("No hay estadisticas guardadas.");
  }

  WiFi.disconnect(true);
  delay(500);

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.begin(ssid, password);

  unsigned long ultimoParpadeo = millis();
  bool estadoLed = false;
  int intentosTotales = 0;

  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - ultimoParpadeo >= 250) {
      estadoLed = !estadoLed;

      digitalWrite(LED, estadoLed ? LED_ON : LED_OFF);

      ultimoParpadeo = millis();

      Serial.print(".");
      intentosTotales++;
    }

    if (intentosTotales > 80) {
      Serial.println("\nReintentando conexion WiFi...");

      WiFi.disconnect();
      WiFi.begin(ssid, password);

      intentosTotales = 0;
    }

    delay(10);
  }

  digitalWrite(LED, LED_ON);

  Serial.println("\nConectado al WiFi.");
  Serial.print("Abre esta direccion: http://");
  Serial.println(WiFi.localIP());

  server.begin();

  pinMode(SENSOR, INPUT);

  for (int i = 0; i < VUELTAS; i++) {
    pinMode(LEDS[i], OUTPUT);
  }

  apagarLeds();
  reiniciarSecuenciaParado();

  attachInterrupt(
    digitalPinToInterrupt(SENSOR),
    alDetectar,
    FALLING);

  Serial.println("Comandos: START, RESET, ESTADO");
}

// ====================== LOOP ======================

void loop() {
  serverClient();
  leerSerial();

  unsigned long t;

  switch (funcionActual) {
    case PARADO:
      secuenciaParado();
      break;

    case ARMADO:
      if (leerDeteccion(t)) {
        tiempoReferencia = t;
        funcionActual = CORRIENDO;

        Serial.println("Salida detectada. Corrida activa.");
      }
      break;

    case CORRIENDO:
      if (leerDeteccion(t)) {
        tiemposVuelta[vueltaActual] = t - tiempoReferencia;

        digitalWrite(LEDS[vueltaActual], HIGH);

        Serial.printf("%.3f s\n",
                      tiemposVuelta[vueltaActual] / 1000.0);

        sonidoVuelta();

        tiempoReferencia = t;
        vueltaActual++;

        if (vueltaActual >= VUELTAS) {
          sensorActivo = false;
          funcionActual = TERMINADO;

          imprimirResumen();
          sonidoFinal();
        }

      } else if (millis() - tiempoReferencia > TIEMPO_MAX_VUELTA_MS) {

        Serial.println("TIEMPO AGOTADO: prueba abortada");

        detenerTodo();
      }

      break;

    case TERMINADO:
      break;
  }
  delay(10);
}
