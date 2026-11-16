const int VUELTAS = 3;
const int SENSOR = 34;
const int LEDS[VUELTAS] = { 25, 26, 27 };

const unsigned long BLOQUEO_MS = 3000;
const unsigned long TIEMPO_MAX_VUELTA_MS = 20000;

enum Funciones { PARADO,
                 ARMADO,
                 CORRIENDO,
                 TERMINADO };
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

void apagarLeds() {
  for (int i = 0; i < VUELTAS; i++) digitalWrite(LEDS[i], LOW);
}

const unsigned long PASO_APAGADO_MS = 1000;
const unsigned long PASO_LED_MS = 500;
int pasoParado = 0;
unsigned long inicioPaso = 0;

void mostrarPasoParado() {
  apagarLeds();
  if (pasoParado >= 1) digitalWrite(LEDS[pasoParado - 1], HIGH);
}

void reiniciarSecuenciaParado() {
  pasoParado = 0;
  inicioPaso = millis();
  mostrarPasoParado();
}

void secuenciaParado() {
  unsigned long duracion = (pasoParado == 0) ? PASO_APAGADO_MS : PASO_LED_MS;
  if (millis() - inicioPaso >= duracion) {
    pasoParado = (pasoParado + 1) % (VUELTAS + 1);
    inicioPaso = millis();
    mostrarPasoParado();
  }
}

void contarSalida() {
  apagarLeds();
  for (int i = 0; i < VUELTAS; i++) {
    digitalWrite(LEDS[i], HIGH);
    Serial.printf("%d..\n", i + 1);
    delay(1000);
    digitalWrite(LEDS[i], LOW);
  }
  Serial.println("YA!");
}

void iniciarPrueba() {
  vueltaActual = 0;
  for (int i = 0; i < VUELTAS; i++) tiemposVuelta[i] = 0;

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
  sensorActivo = false;
  hayDeteccion = false;
  funcionActual = PARADO;
  reiniciarSecuenciaParado();
}

void imprimirResumen() {
  unsigned long total = 0;
  Serial.println("\n >>> RESULTADOS <<<");
  for (int i = 0; i < VUELTAS; i++) {
    Serial.printf("Vuelta N°%d: %.3f s\n", i + 1, tiemposVuelta[i] / 1000.0);
    total += tiemposVuelta[i];
  }
  Serial.printf("Total: %.3f s\n", total / 1000.0);
}

void ejecutarComando(char* cmd) {
  while (*cmd == ' ') cmd++;
  for (char* p = cmd; *p; p++) *p = toupper(*p);

  if (strcmp(cmd, "START") == 0) {
    if (funcionActual == PARADO || funcionActual == TERMINADO) {
      iniciarPrueba();
    } else {
      Serial.println("ya hay una prueba en curso (usa RESET)");
    }
  } else if (strcmp(cmd, "RESET") == 0) {
    detenerTodo();
    Serial.println("OK RESET");
  } else if (strcmp(cmd, "ESTADO") == 0) {
    const char* nombres[] = { "PARADO", "ARMADO", "CORRIENDO", "TERMINADO" };
    Serial.printf("ESTADO %s | vueltas completadas: %d/%d\n",
                  nombres[funcionActual], vueltaActual, VUELTAS);
  } else {
    Serial.printf("comando desconocido: %s\n", cmd);
  }
}

void leerSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      linea[largo] = '\0';
      if (largo > 0) ejecutarComando(linea);
      largo = 0;
    } else if (largo < MAX_LINEA - 1) {
      linea[largo++] = c;
    } else {
      largo = 0;
    }
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(SENSOR, INPUT);
  for (int i = 0; i < VUELTAS; i++) pinMode(LEDS[i], OUTPUT);
  apagarLeds();
  reiniciarSecuenciaParado();

  attachInterrupt(digitalPinToInterrupt(SENSOR), alDetectar, FALLING);

  Serial.println("Comandos. START, RESET, ESTADO");
}

void loop() {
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
        Serial.println("Salida detectada. Corrida activa jejej");
      }
      break;

    case CORRIENDO:
      if (leerDeteccion(t)) {
        tiemposVuelta[vueltaActual] = t - tiempoReferencia;
        digitalWrite(LEDS[vueltaActual], HIGH);
        Serial.printf("%.3f s\n",
                      tiemposVuelta[vueltaActual] / 1000.0);
        tiempoReferencia = t;
        vueltaActual++;

        if (vueltaActual >= VUELTAS) {
          sensorActivo = false;
          funcionActual = TERMINADO;
          imprimirResumen();
        }
      } else if (millis() - tiempoReferencia > TIEMPO_MAX_VUELTA_MS) {
        Serial.println("TIEMPO AGOTADO: prueba abortada");
        detenerTodo();
      }
      break;

    case TERMINADO:
      break;
  }
}