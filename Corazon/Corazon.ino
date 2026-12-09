/*
 * ============================================================================
 * PROYECTO ROBÓTICA: CORAZÓN ARTIFICIAL 
 * ============================================================================
 * Hardware:
 *  - Servo Superior (Aurícula / Sup. Derecha)  -> Pin 5 (giro normal)
 *  - Servo Inferior (Ventrículo / Inf. Derecha)-> Pin 6 (giro invertido / espejado)
 *  - Potenciómetro (Control de BPM base)       -> Pin A0
 *  - Botón 1 (Modo Sensor MAX30102)            -> Pin 9 ( a GND, INPUT_PULLUP )
 *  - Botón 2 (Modo Arritmia)                   -> Pin 10 ( a GND, INPUT_PULLUP )
 *  - Botón 3 (Fibrilación / Desfibrilación)    -> Pin 11 ( a GND, INPUT_PULLUP )
 *  - Sensor MAX30102 (I2C)                     -> SDA: A4 | SCL: A5
 *
 * ============================================================================
 */

#include <Servo.h>
#include <Wire.h>
#include "MAX30105.h"

// ============================================================================
// 1. CONFIGURACIÓN DE PINES
// ============================================================================
#define PIN_SERVO_SUP       5   // Servo parte frontal superior derecha (giro normal)
#define PIN_SERVO_INF       6   // Servo parte frontal inferior derecha (giro invertido / espejado)
#define PIN_POT             A0   // Potenciómetro de control de BPM

#define PIN_BTN_SENSOR      9    // Botón 1: Alterna Modo Sensor MAX30102
#define PIN_BTN_ARRITMIA    10   // Botón 2: Alterna Modo Arritmia
#define PIN_BTN_FIBRILACION 11   // Botón 3: Fibrilación -> Desfibrilación

#define PIN_LED_LATIDO      LED_BUILTIN // LED interno (Pin 13) acompaña el pulso

// ============================================================================
// 2. CONFIGURACIÓN DE ÁNGULOS DE SERVOS (0° a 180°)
//    Nota: Los ángulos de ambos servos se definen en el mismo sentido lógico
//    (REPOSO -> SISTOLE -> SHOCK). Como el servo inferior está montado
//    espejado, moverServos() invierte automáticamente su giro (180 - ángulo)
//    cuando SERVO_INF_INVERTIDO vale 1.
// ============================================================================
#define SERVO_INF_INVERTIDO 1    // 1 = giro invertido (espejado: 180 - ángulo), 0 = normal

#define ANG_SUP_REPOSO      70   // Ángulo relajado (diástole) servo superior
#define ANG_SUP_SISTOLE     130  // Ángulo de tracción (sístole) servo superior

#define ANG_INF_REPOSO      70   // Ángulo lógico relajado (físico: 110° si está invertido)
#define ANG_INF_SISTOLE     145  // Ángulo lógico de tracción (físico: 35° si está invertido)

#define ANG_SUP_SHOCK       175  // Contracción profunda al desfibrilar (superior, máx 180)
#define ANG_INF_SHOCK       180  // Contracción profunda lógica (físico: 0° si está invertido)

// ============================================================================
// 3. PARÁMETROS FISIOLÓGICOS Y DE FUNCIONAMIENTO
// ============================================================================
#define BPM_MIN             60   // BPM mínimos con potenciómetro
#define BPM_MAX             200  // BPM máximos con potenciómetro

#define BPM_SENSOR_MIN           45     // Límite inferior válido para lecturas MAX30102
#define BPM_SENSOR_MAX           180    // Límite superior válido para lecturas MAX30102
#define LED_BRILLO_IR_SENSOR     0x3C   // Potencia LED IR (0x00..0xFF)
#define LED_BRILLO_RED_SENSOR    0x0A   // Potencia LED Rojo (0x00..0xFF)
#define UMBRAL_DEDO_IR           40000L // Valor IR mínimo para considerar que hay dedo
#define TIEMPO_ESTABILIZACION_MS 500    // Espera inicial al apoyar el dedo (ms)
#define UMBRAL_AC_MIN            15.0f  // Amplitud AC mínima para evitar ruido sin pulso
#define PERIODO_REFRACTARIO_MS   300    // Ignora falsos rebotes muy juntos (< 300 ms)
#define TIMEOUT_PULSO_SENSOR_MS  3500   // Si pasan >2 s sin pulso, vuelve a espera
#define REINTENTO_SENSOR_MS      2000   // Reintento I2C si el sensor no respondió al inicio
#define VENTANA_BPM_PANTALLA     10     // Ventana de latidos (~8-10 s) suavizada para pantalla
#define SALTO_MAX_BPM_VALIDO     28.0f  // Descarta pico aislado por movimiento del dedo

// Proporciones dentro de un ciclo cardíaco (0.0 a 1.0):
// Sístole rápida (~32% del ciclo) y Diástole más lenta + pausa (~68% del ciclo)
#define FASE_SUBIDA_SISTOLE 0.22f // Tramo de contracción rápida
#define FASE_FIN_SISTOLE    0.32f // Fin del pico sistólico / inicio de diástole
#define FASE_FIN_DIASTOLE   0.78f // Fin de relajación (de 0.78 a 1.00 queda en reposo)
#define DESFASE_AV          0.12f // Retraso del servo inferior respecto al superior (12%)

// Tiempos de Fibrilación / Desfibrilación y Botones
#define FIB_INTERVALO_MS            85    // Tiempo por sacudida (ms): da tiempo al SG90 a mover el TPU
#define FIB_BAJO_MIN_FACTOR         0.00f // Mínimo en fase baja del temblor
#define FIB_BAJO_MAX_FACTOR         0.25f // Máximo en fase baja del temblor
#define FIB_ALTO_MIN_FACTOR         0.75f // Mínimo en fase alta del temblor
#define FIB_ALTO_MAX_FACTOR         1.00f // Máximo en fase alta del temblor
#define TIEMPO_CARGA_SHOCK_MS       2265  // Carga del desfibrilador (sigue fibrilando hasta el golpe)
#define TIEMPO_SHOCK_MS             450   // Duración del tirón profundo de desfibrilación (ms)
#define TIEMPO_PAUSA_POST_SHOCK_MS  1200  // Silencio post-descarga antes de latir (ms)

#define DEBOUNCE_MS                 50   // Antirrebote de botones (ms)
#define INTERVALO_SERVOS_MS         15   // Refresco de servos (~66 Hz, suave para SG90)
#define MOSTRAR_MONITOR_SERIE       1    // 1 = Imprime estado por Serial (115200), 0 = Off
#define ENVIAR_EVENTOS_AUDIO        1    // 1 = Emite eventos cortos (@S1, @S2, @FIB, @SHOCK...) para la PC

// ============================================================================
// 4. ESTADOS Y ESTRUCTURAS INTERNAS
// ============================================================================
enum ModoCorazon {
  MODO_POTENCIOMETRO,
  MODO_SENSOR,
  MODO_ARRITMIA,
  MODO_FIBRILACION,
  MODO_DESFIBRILANDO
};

struct Boton {
  uint8_t pin;
  bool estadoEstable;
  bool ultimaLectura;
  unsigned long ultimoCambioMs;
};

struct PasoArritmia {
  uint16_t duracionLatidoMs; // Duración del movimiento sístole+diástole (ms)
  uint16_t pausaExtraMs;     // Pausa adicional quieto en reposo al terminar (ms)
  float escalaAmplitud;      // Fuerza relativa del latido (1.0 = normal)
};

// Secuencia cíclica de arritmia:
// 2 latidos normales -> extrasístole anticipada -> pausa compensatoria en silencio ->
// latido fuerte de recuperación -> ráfaga corta acelerada (taquicardia)
const PasoArritmia PATRON_ARRITMIA[] = {
  { 800,  0,   1.00f }, // Latido normal (~75 BPM)
  { 600,  0,   1.00f }, // Latido normal que se corta antes por la extrasístole
  { 340,  900, 0.75f }, // Extrasístole rápida + pausa compensatoria de 900 ms
  { 750,  100, 1.15f }, // Latido fuerte de recuperación post-pausa
  { 370,  0,   0.85f }, // Ráfaga rápida 1
  { 370,  0,   0.85f }, // Ráfaga rápida 2
  { 400,  250, 0.90f }  // Ráfaga rápida 3 + breve respiro
};
const uint8_t TOTAL_PASOS_ARRITMIA = sizeof(PATRON_ARRITMIA) / sizeof(PATRON_ARRITMIA[0]);

// Objetos globales
Servo servoSup;
Servo servoInf;
MAX30105 sensorPulso;

ModoCorazon modoActual = MODO_POTENCIOMETRO;
ModoCorazon modoBase = MODO_POTENCIOMETRO; // Último modo base activo (Potenciómetro o Sensor)

Boton btnSensor      = { PIN_BTN_SENSOR,      HIGH, HIGH, 0 };
Boton btnArritmia    = { PIN_BTN_ARRITMIA,    HIGH, HIGH, 0 };
Boton btnFibrilacion = { PIN_BTN_FIBRILACION, HIGH, HIGH, 0 };

// Variables de control de ciclo cardíaco
float faseCiclo = 0.0f;               // Avance del latido actual [0.0, 1.0)
unsigned long ultimoUpdateCicloMs = 0;
unsigned long ultimoUpdateServoMs = 0;

int angActualSup = -1;
int angActualInf = -1;

// Variables Potenciómetro
float potFiltrado = 512.0f;
int bpmPotenciometro = 75;

// Variables Sensor MAX30102 (detector adaptativo a 100 Hz + disparo 1 a 1)
bool sensorDisponible = false;
bool dedoDetectado = false;
bool pulsoListo = false;
bool latidoSensorActivo = false;
unsigned long inicioDedoMs = 0;
unsigned long ultimoReintentoSensorMs = 0;
unsigned long ultimoDisparoSensorMs = 0;
float dcFiltSensor = 0.0f;
float senalFiltradaSensor = 0.0f;
float picoAdaptativoSensor = 0.0f;
bool enPicoSensor = false;
bool latidoEmitidoEnPicoSensor = false;
float maxEnPicoSensor = 0.0f;
unsigned long contadorMuestrasSensor = 0;
unsigned long muestraMaxPicoSensor = 0;
unsigned long ultimaMuestraLatidoSensor = 0;
byte historialBpm[VENTANA_BPM_PANTALLA];
byte indiceHistorial = 0;
byte muestrasValidas = 0;
byte rechazosBpmConsecutivos = 0;
unsigned long ultimoLatidoSensorMs = 0;
float bpmPantallaFilt = 75.0f;
int bpmSensor = 75;

// Variables Arritmia, Fibrilación y Desfibrilación
uint8_t indiceArritmia = 0;
bool enPausaArritmia = false;
unsigned long inicioPausaArritmiaMs = 0;
bool fibFaseAlta = false;
unsigned long ultimoTemblorMs = 0;
unsigned long inicioDesfibrilacionMs = 0;

// Variables Monitor Serie y eventos de audio para PC
unsigned long ultimoReporteSerialMs = 0;
bool s1EmitidoEnCiclo = false;
bool s2EmitidoEnCiclo = false;
bool shockEmitido = false;
bool pausaShockEmitida = false;
bool estadoIdleEmitido = false;

// ============================================================================
// FUNCIONES AUXILIARES
// ============================================================================

// Escribe al servo solo si cambió el ángulo para evitar vibraciones innecesarias
void moverServos(int angSup, int angInf) {
  angSup = constrain(angSup, 0, 180);
  angInf = constrain(angInf, 0, 180);

#if SERVO_INF_INVERTIDO
  angInf = 180 - angInf;
#endif

  if (angSup != angActualSup) {
    servoSup.write(angSup);
    angActualSup = angSup;
  }
  if (angInf != angActualInf) {
    servoInf.write(angInf);
    angActualInf = angInf;
  }
}

void llevarAReposo() {
  moverServos(ANG_SUP_REPOSO, ANG_INF_REPOSO);
  digitalWrite(PIN_LED_LATIDO, LOW);
}

// Interpolación lineal segura (funciona tanto para tirar como para empujar)
int interpolar(int inicio, int fin, float factor) {
  factor = constrain(factor, 0.0f, 1.0f);
  return inicio + (int)((fin - inicio) * factor);
}

// Calcula el ángulo de una cavidad según su fase local [0.0, 1.0)
// Respeta: Sístole rápida -> Pico breve -> Diástole progresiva más lenta -> Reposo
int calcularAnguloCavidad(float faseLocal, int angReposo, int angSistoleBase, float escalaAmplitud) {
  int angPico = angReposo + (int)((angSistoleBase - angReposo) * escalaAmplitud);
  angPico = constrain(angPico, 0, 180);

  if (faseLocal < FASE_SUBIDA_SISTOLE) {
    // 1. Contracción sistólica rápida
    float t = faseLocal / FASE_SUBIDA_SISTOLE;
    return interpolar(angReposo, angPico, t);
  } 
  else if (faseLocal < FASE_FIN_SISTOLE) {
    // 2. Eyección máxima (mantiene brevemente la contracción)
    return angPico;
  } 
  else if (faseLocal < FASE_FIN_DIASTOLE) {
    // 3. Relajación diastólica (más lenta y suave que la sístole)
    float t = (faseLocal - FASE_FIN_SISTOLE) / (FASE_FIN_DIASTOLE - FASE_FIN_SISTOLE);
    return interpolar(angPico, angReposo, t);
  } 
  else {
    // 4. Diástasis (pausa final en reposo antes del próximo latido)
    return angReposo;
  }
}

// Detecta flanco de bajada (botón presionado a GND) con antirrebote no bloqueante
bool botonPresionado(Boton &b, unsigned long ahora) {
  bool lectura = digitalRead(b.pin);

  if (lectura != b.ultimaLectura) {
    b.ultimoCambioMs = ahora;
    b.ultimaLectura = lectura;
  }

  if ((ahora - b.ultimoCambioMs) >= DEBOUNCE_MS) {
    if (lectura != b.estadoEstable) {
      b.estadoEstable = lectura;
      if (b.estadoEstable == LOW) {
        return true; // Se acaba de presionar
      }
    }
  }
  return false;
}

void imprimirEvento(const char *mensaje) {
#if MOSTRAR_MONITOR_SERIE
  Serial.println(mensaje);
#endif
}

void emitirEventoAudio(const char *evento) {
#if ENVIAR_EVENTOS_AUDIO
  Serial.println(evento);
#endif
}

void emitirLatidoAudio(const char *tipo, float escalaAmplitud) {
#if ENVIAR_EVENTOS_AUDIO
  int fuerza = constrain((int)(escalaAmplitud * 100.0f + 0.5f), 20, 150);
  Serial.print(tipo);
  Serial.print(',');
  Serial.println(fuerza);
#endif
}

void reiniciarCicloAudio() {
  s1EmitidoEnCiclo = false;
  s2EmitidoEnCiclo = false;
}

// Reinicia el filtro adaptativo y el acumulador de muestras del MAX30102
void reiniciarFiltroSensor() {
  dedoDetectado = false;
  pulsoListo = false;
  latidoSensorActivo = false;
  inicioDedoMs = 0;
  ultimoDisparoSensorMs = 0;
  dcFiltSensor = 0.0f;
  senalFiltradaSensor = 0.0f;
  picoAdaptativoSensor = 0.0f;
  enPicoSensor = false;
  latidoEmitidoEnPicoSensor = false;
  maxEnPicoSensor = 0.0f;
  contadorMuestrasSensor = 0;
  muestraMaxPicoSensor = 0;
  ultimaMuestraLatidoSensor = 0;
  indiceHistorial = 0;
  muestrasValidas = 0;
  rechazosBpmConsecutivos = 0;
  ultimoLatidoSensorMs = 0;
  bpmPantallaFilt = 75.0f;
  bpmSensor = 75;
  if (sensorDisponible) {
    sensorPulso.clearFIFO();
  }
}

bool iniciarSensorMax30102() {
  if (!sensorPulso.begin(Wire, I2C_SPEED_STANDARD)) {
    sensorDisponible = false;
    return false;
  }

  // 400 Hz / 4 muestras promediadas = 100 Hz efectivos, solo Red + IR (ledMode = 2)
  sensorPulso.setup(LED_BRILLO_IR_SENSOR, 4, 2, 400, 411, 4096);
  sensorPulso.setPulseAmplitudeIR(LED_BRILLO_IR_SENSOR);
  sensorPulso.setPulseAmplitudeRed(LED_BRILLO_RED_SENSOR);
  sensorPulso.clearFIFO();

  sensorDisponible = true;
  reiniciarFiltroSensor();
  return true;
}

// ============================================================================
// LECTURA DE ENTRADAS (POTENCIÓMETRO, MAX30102 Y BOTONES)
// ============================================================================

void actualizarPotenciometro() {
  int lectura = analogRead(PIN_POT);
  potFiltrado = (0.85f * potFiltrado) + (0.15f * lectura);
  bpmPotenciometro = map((long)(potFiltrado + 0.5f), 0, 1023, BPM_MIN, BPM_MAX);
  bpmPotenciometro = constrain(bpmPotenciometro, BPM_MIN, BPM_MAX);
}

void dispararLatidoSensor(unsigned long ahora) {
  latidoSensorActivo = true;
  faseCiclo = 0.0f;
  reiniciarCicloAudio();
  estadoIdleEmitido = false;
  ultimoDisparoSensorMs = ahora;
  ultimoUpdateServoMs = ahora - INTERVALO_SERVOS_MS; // Respuesta inmediata de servos
}

void registrarLatidoSensor(unsigned long muestraPico, unsigned long ahora) {
  if (ultimaMuestraLatidoSensor == 0) {
    ultimaMuestraLatidoSensor = muestraPico;
    ultimoLatidoSensorMs = ahora;
    return;
  }

  // Cada muestra del FIFO del MAX30102 equivale exactamente a 10 ms (100 Hz efectivos)
  unsigned long deltaMs = (muestraPico - ultimaMuestraLatidoSensor) * 10UL;
  if (deltaMs < PERIODO_REFRACTARIO_MS) {
    return;
  }

  float bpmInstantaneo = 60000.0f / (float)deltaMs;
  ultimaMuestraLatidoSensor = muestraPico;
  ultimoLatidoSensorMs = ahora;

  if (bpmInstantaneo < BPM_SENSOR_MIN || bpmInstantaneo > BPM_SENSOR_MAX) {
    return;
  }

  // Rechaza un pico aislado por movimiento del dedo; si se repite 2 veces seguidas, acepta el cambio real
  if (muestrasValidas >= 4 && fabs(bpmInstantaneo - bpmPantallaFilt) > SALTO_MAX_BPM_VALIDO) {
    rechazosBpmConsecutivos++;
    if (rechazosBpmConsecutivos < 2) {
      return;
    }
  }
  rechazosBpmConsecutivos = 0;

  historialBpm[indiceHistorial] = (byte)(bpmInstantaneo + 0.5f);
  indiceHistorial = (indiceHistorial + 1) % VENTANA_BPM_PANTALLA;
  if (muestrasValidas < VENTANA_BPM_PANTALLA) {
    muestrasValidas++;
  }

  // Promedio recortado (descarta mínimo y máximo si hay >= 5 latidos) estilo monitor hospitalario
  int suma = 0;
  byte minVal = 255;
  byte maxVal = 0;
  for (byte i = 0; i < muestrasValidas; i++) {
    byte v = historialBpm[i];
    suma += v;
    if (v < minVal) minVal = v;
    if (v > maxVal) maxVal = v;
  }

  float promedioVentana;
  if (muestrasValidas >= 5) {
    promedioVentana = (float)(suma - minVal - maxVal) / (float)(muestrasValidas - 2);
  } else {
    promedioVentana = (float)suma / (float)muestrasValidas;
  }

  if (!pulsoListo) {
    bpmPantallaFilt = promedioVentana;
  } else {
    bpmPantallaFilt += 0.25f * (promedioVentana - bpmPantallaFilt);
  }

  bpmSensor = (int)(bpmPantallaFilt + 0.5f);
  pulsoListo = true;
}

void procesarMuestraSensor(uint32_t valorIR, unsigned long ahora) {
  contadorMuestrasSensor++;

  // Verificar si hay un dedo apoyado en el sensor
  if (valorIR < (uint32_t)UMBRAL_DEDO_IR) {
    if (dedoDetectado) {
      reiniciarFiltroSensor();
      if (modoActual == MODO_SENSOR) {
        imprimirEvento("[SENSOR] Dedo retirado -> Corazon en espera.");
        estadoIdleEmitido = true;
        emitirEventoAudio("@IDLE");
      }
    }
    return;
  }

  // Inicialización instantánea del filtro DC al apoyar el dedo
  if (!dedoDetectado) {
    dedoDetectado = true;
    inicioDedoMs = ahora;
    dcFiltSensor = (float)valorIR;
    senalFiltradaSensor = 0.0f;
    picoAdaptativoSensor = 0.0f;
    enPicoSensor = false;
    latidoEmitidoEnPicoSensor = false;
    ultimaMuestraLatidoSensor = 0;
    ultimoLatidoSensorMs = 0;
    ultimoDisparoSensorMs = 0;
    indiceHistorial = 0;
    muestrasValidas = 0;
    rechazosBpmConsecutivos = 0;
    if (modoActual == MODO_SENSOR) {
      imprimirEvento("[SENSOR] Dedo detectado -> Midiendo pulso...");
      emitirEventoAudio("@DEDO");
    }
    return;
  }

  // Breve estabilización mientras se acomoda el dedo sobre el sensor
  if ((ahora - inicioDedoMs) < TIEMPO_ESTABILIZACION_MS) {
    dcFiltSensor += 0.15f * ((float)valorIR - dcFiltSensor);
    return;
  }

  // 1. Paso-alto rápido: elimina DC y sigue la deriva si cambia un poco la presión
  dcFiltSensor += 0.03f * ((float)valorIR - dcFiltSensor);
  // En sístole entra sangre -> absorbe más IR -> valorIR baja -> invertimos para tener pico positivo
  float senalRaw = dcFiltSensor - (float)valorIR;

  // 2. Paso-bajo (~3.2 Hz a 100 Hz): limpia ruido y muesca dicrótica
  senalFiltradaSensor += 0.20f * (senalRaw - senalFiltradaSensor);

  // 3. Envolvente adaptativa: se ajusta automáticamente a pulsos suaves o fuertes
  if (senalFiltradaSensor > picoAdaptativoSensor) {
    picoAdaptativoSensor += 0.25f * (senalFiltradaSensor - picoAdaptativoSensor);
  } else {
    picoAdaptativoSensor *= 0.995f;
  }

  float umbralAlto = picoAdaptativoSensor * 0.45f;
  if (umbralAlto < UMBRAL_AC_MIN) {
    umbralAlto = UMBRAL_AC_MIN;
  }
  float umbralBajo = umbralAlto * 0.35f;

  // 4. Detección 1 a 1 con histéresis:
  //    - Dispara el latido en el flanco de subida para mínima latencia (solo si estamos en MODO_SENSOR)
  //    - Calcula el BPM suavizado para pantalla con el tiempo exacto del pico sistólico
  if (!enPicoSensor) {
    bool refDisparo = (ultimoDisparoSensorMs == 0) || ((ahora - ultimoDisparoSensorMs) >= PERIODO_REFRACTARIO_MS);
    bool refPico = (ultimoLatidoSensorMs == 0) || ((ahora - ultimoLatidoSensorMs) >= PERIODO_REFRACTARIO_MS);
    if (senalFiltradaSensor > umbralAlto && refDisparo && refPico) {
      enPicoSensor = true;
      latidoEmitidoEnPicoSensor = false;
      maxEnPicoSensor = senalFiltradaSensor;
      muestraMaxPicoSensor = contadorMuestrasSensor;
      if (modoActual == MODO_SENSOR) {
        dispararLatidoSensor(ahora);
      } else {
        ultimoDisparoSensorMs = ahora;
      }
    }
  } else {
    if (senalFiltradaSensor > maxEnPicoSensor) {
      maxEnPicoSensor = senalFiltradaSensor;
      muestraMaxPicoSensor = contadorMuestrasSensor;
    } else if (!latidoEmitidoEnPicoSensor && senalFiltradaSensor < (maxEnPicoSensor * 0.90f)) {
      latidoEmitidoEnPicoSensor = true;
      registrarLatidoSensor(muestraMaxPicoSensor, ahora);
    }

    if (senalFiltradaSensor < umbralBajo) {
      if (!latidoEmitidoEnPicoSensor) {
        latidoEmitidoEnPicoSensor = true;
        registrarLatidoSensor(muestraMaxPicoSensor, ahora);
      }
      enPicoSensor = false;
    }
  }
}

void actualizarSensorMax30102(unsigned long ahora) {
  // Si no se detectó al encender, reintentar periódicamente en Modo Sensor
  if (!sensorDisponible) {
    if ((ahora - ultimoReintentoSensorMs) >= REINTENTO_SENSOR_MS) {
      ultimoReintentoSensorMs = ahora;
      if (iniciarSensorMax30102()) {
        imprimirEvento("[SENSOR] MAX30102 detectado e iniciado (Apoye el dedo).");
      }
    }
    return;
  }

  // Vaciar todas las muestras nuevas del FIFO sin bloquear el loop
  sensorPulso.check();
  unsigned long ahoraLectura = millis();
  while (sensorPulso.available()) {
    uint32_t valorIR = sensorPulso.getFIFOIR();
    procesarMuestraSensor(valorIR, ahoraLectura);
    sensorPulso.nextSample();
  }

  // Si pasa demasiado tiempo sin detectar un latido con el dedo apoyado, volver a espera
  if (dedoDetectado && ultimoDisparoSensorMs > 0 && (ahoraLectura - ultimoDisparoSensorMs) > TIMEOUT_PULSO_SENSOR_MS) {
    pulsoListo = false;
    ultimaMuestraLatidoSensor = 0;
    ultimoLatidoSensorMs = 0;
    ultimoDisparoSensorMs = 0;
    indiceHistorial = 0;
    muestrasValidas = 0;
    rechazosBpmConsecutivos = 0;
    if (modoActual == MODO_SENSOR && !estadoIdleEmitido) {
      estadoIdleEmitido = true;
      emitirEventoAudio("@IDLE");
    }
  }
}

void gestionarBotones(unsigned long ahora) {
  // Bloquear cambio manual durante el ~1.3s que dura la descarga de desfibrilación
  if (modoActual == MODO_DESFIBRILANDO) return;

  // --- BOTÓN 1: MODO SENSOR MAX30102 ---
  if (botonPresionado(btnSensor, ahora)) {
    if (modoActual == MODO_SENSOR) {
      modoBase = MODO_POTENCIOMETRO;
      modoActual = MODO_POTENCIOMETRO;
      faseCiclo = 0.0f;
      reiniciarCicloAudio();
      estadoIdleEmitido = false;
      imprimirEvento("[MODO] Potenciometro (Base)");
      emitirEventoAudio("@MODO,POT");
    } else {
      modoBase = MODO_SENSOR;
      modoActual = MODO_SENSOR;
      reiniciarFiltroSensor();
      faseCiclo = 0.0f;
      reiniciarCicloAudio();
      estadoIdleEmitido = true;
      llevarAReposo();
      if (!sensorDisponible) {
        imprimirEvento("[AVISO] Modo Sensor activo, pero no se detecto el MAX30102 por I2C.");
      } else {
        imprimirEvento("[MODO] Sensor MAX30102 (Apoye el dedo)");
      }
      emitirEventoAudio("@MODO,SEN");
      emitirEventoAudio("@IDLE");
    }
  }

  // --- BOTÓN 2: MODO ARRITMIA ---
  if (botonPresionado(btnArritmia, ahora)) {
    if (modoActual == MODO_ARRITMIA) {
      modoActual = modoBase;
      faseCiclo = 0.0f;
      reiniciarCicloAudio();
      estadoIdleEmitido = false;
      if (modoActual == MODO_SENSOR) {
        latidoSensorActivo = false;
        imprimirEvento("[MODO] Saliendo de Arritmia -> Volviendo a Sensor MAX30102");
        emitirEventoAudio("@MODO,SEN");
      } else {
        imprimirEvento("[MODO] Saliendo de Arritmia -> Volviendo a Potenciometro");
        emitirEventoAudio("@MODO,POT");
      }
    } else {
      modoActual = MODO_ARRITMIA;
      indiceArritmia = 0;
      enPausaArritmia = false;
      faseCiclo = 0.0f;
      reiniciarCicloAudio();
      estadoIdleEmitido = false;
      imprimirEvento("[MODO] Arritmia activada");
      emitirEventoAudio("@MODO,ARR");
    }
  }

  // --- BOTÓN 3: FIBRILACIÓN / DESFIBRILACIÓN ---
  if (botonPresionado(btnFibrilacion, ahora)) {
    if (modoActual != MODO_FIBRILACION) {
      modoActual = MODO_FIBRILACION;
      ultimoTemblorMs = 0;
      reiniciarCicloAudio();
      estadoIdleEmitido = false;
      digitalWrite(PIN_LED_LATIDO, LOW);
      imprimirEvento("[MODO] ¡FIBRILACION! Presione de nuevo para desfibrilar.");
      emitirEventoAudio("@FIB");
    } else {
      modoActual = MODO_DESFIBRILANDO;
      inicioDesfibrilacionMs = ahora;
      reiniciarCicloAudio();
      shockEmitido = false;
      pausaShockEmitida = false;
      estadoIdleEmitido = false;
      imprimirEvento("[SHOCK] Cargando desfibrilador...");
      emitirEventoAudio("@CARGA");
    }
  }
}

// ============================================================================
// EJECUCIÓN DE MOVIMIENTO SEGÚN EL MODO ACTUAL
// ============================================================================

void ejecutarLatidoCoordinado(unsigned long duracionCicloMs, uint16_t pausaExtraMs, float escalaAmplitud, unsigned long dtMs, unsigned long ahora) {
  if (duracionCicloMs == 0) return;

  // Si estamos en la pausa compensatoria de una arritmia, mantener reposo hasta cumplirla
  if (enPausaArritmia) {
    llevarAReposo();
    if ((ahora - inicioPausaArritmiaMs) >= pausaExtraMs) {
      enPausaArritmia = false;
      faseCiclo = 0.0f;
      reiniciarCicloAudio();
      indiceArritmia = (indiceArritmia + 1) % TOTAL_PASOS_ARRITMIA;
    }
    return;
  }

  // Avanzar la fase suavemente según el tiempo transcurrido (evita saltos al mover el potenciómetro)
  faseCiclo += (float)dtMs / (float)duracionCicloMs;
  bool cicloReiniciado = false;

  if (faseCiclo >= 1.0f) {
    reiniciarCicloAudio();
    cicloReiniciado = true;

    if (modoActual == MODO_ARRITMIA) {
      if (pausaExtraMs > 0) {
        enPausaArritmia = true;
        inicioPausaArritmiaMs = ahora;
        faseCiclo = 0.0f;
        llevarAReposo();
        return;
      }
      faseCiclo = 0.0f;
      indiceArritmia = (indiceArritmia + 1) % TOTAL_PASOS_ARRITMIA;
    } else if (modoActual == MODO_SENSOR) {
      // Disparo 1 a 1: completa este latido y espera en reposo el próximo pulso real
      latidoSensorActivo = false;
      faseCiclo = 0.0f;
      llevarAReposo();
      return;
    } else {
      faseCiclo -= (int)faseCiclo; // Mantener continuidad en [0.0, 1.0)
    }
  }

  // Emitir eventos instantáneos S1 ("LUB") y S2 ("DUB") sincronizados con la fase real
  if (!cicloReiniciado) {
    if (!s1EmitidoEnCiclo) {
      s1EmitidoEnCiclo = true;
      estadoIdleEmitido = false;
      emitirLatidoAudio("@S1", escalaAmplitud);
    } else if (!s2EmitidoEnCiclo && faseCiclo >= FASE_FIN_SISTOLE) {
      s2EmitidoEnCiclo = true;
      emitirLatidoAudio("@S2", escalaAmplitud);
    }
  }

  // Actualizar ángulos a frecuencia controlada para cuidar los SG90
  if ((ahora - ultimoUpdateServoMs) >= INTERVALO_SERVOS_MS) {
    ultimoUpdateServoMs = ahora;

    // Fase auricular (superior) y fase ventricular desfasada (inferior)
    float faseSup = faseCiclo;
    float faseInf = faseCiclo - DESFASE_AV;
    if (faseInf < 0.0f) {
      faseInf += 1.0f;
    }

    int angSup = calcularAnguloCavidad(faseSup, ANG_SUP_REPOSO, ANG_SUP_SISTOLE, escalaAmplitud);
    int angInf = calcularAnguloCavidad(faseInf, ANG_INF_REPOSO, ANG_INF_SISTOLE, escalaAmplitud);

    moverServos(angSup, angInf);
    digitalWrite(PIN_LED_LATIDO, (faseSup < FASE_FIN_SISTOLE) ? HIGH : LOW);
  }
}

void ejecutarFibrilacion(unsigned long ahora) {
  if ((ahora - ultimoTemblorMs) >= FIB_INTERVALO_MS) {
    ultimoTemblorMs = ahora;
    fibFaseAlta = !fibFaseAlta;

    // Alterna tiro fuerte y relajación en contrafase (arriba vs abajo)
    // para que el SG90 alcance a recorrer el ángulo y flexione visiblemente el TPU
    float factorSup = fibFaseAlta
      ? random((long)(FIB_ALTO_MIN_FACTOR * 100), (long)(FIB_ALTO_MAX_FACTOR * 100) + 1) / 100.0f
      : random((long)(FIB_BAJO_MIN_FACTOR * 100), (long)(FIB_BAJO_MAX_FACTOR * 100) + 1) / 100.0f;

    float factorInf = !fibFaseAlta
      ? random((long)(FIB_ALTO_MIN_FACTOR * 100), (long)(FIB_ALTO_MAX_FACTOR * 100) + 1) / 100.0f
      : random((long)(FIB_BAJO_MIN_FACTOR * 100), (long)(FIB_BAJO_MAX_FACTOR * 100) + 1) / 100.0f;

    int angSup = interpolar(ANG_SUP_REPOSO, ANG_SUP_SISTOLE, factorSup);
    int angInf = interpolar(ANG_INF_REPOSO, ANG_INF_SISTOLE, factorInf);

    moverServos(angSup, angInf);
    digitalWrite(PIN_LED_LATIDO, fibFaseAlta ? HIGH : LOW);
  }
}

void ejecutarDesfibrilacion(unsigned long ahora) {
  unsigned long transcurrido = ahora - inicioDesfibrilacionMs;

  if (transcurrido < TIEMPO_CARGA_SHOCK_MS) {
    // Fase 0: Cargando desfibrilador (el corazón sigue fibrilando hasta la descarga)
    ejecutarFibrilacion(ahora);
  }
  else if (transcurrido < (TIEMPO_CARGA_SHOCK_MS + TIEMPO_SHOCK_MS)) {
    // Fase 1: Contracción máxima simultánea ("¡Shock!")
    if (!shockEmitido) {
      shockEmitido = true;
      imprimirEvento("[SHOCK] ¡DESFIBRILANDO!");
      emitirEventoAudio("@SHOCK");
    }
    moverServos(ANG_SUP_SHOCK, ANG_INF_SHOCK);
    digitalWrite(PIN_LED_LATIDO, HIGH);
  } 
  else if (transcurrido < (TIEMPO_CARGA_SHOCK_MS + TIEMPO_SHOCK_MS + TIEMPO_PAUSA_POST_SHOCK_MS)) {
    // Fase 2: Pausa post-descarga en reposo total
    llevarAReposo();
    if (!pausaShockEmitida) {
      pausaShockEmitida = true;
      emitirEventoAudio("@PAUSA");
    }
  } 
  else {
    // Fase 3: Recupera el ritmo sinusal normal en el modo base anterior (Potenciómetro o Sensor)
    modoActual = modoBase;
    faseCiclo = 0.0f;
    reiniciarCicloAudio();
    estadoIdleEmitido = false;
    if (modoActual == MODO_SENSOR) {
      latidoSensorActivo = false;
      imprimirEvento("[OK] Ritmo normal restaurado (Sensor MAX30102).");
      emitirEventoAudio("@OK");
      emitirEventoAudio("@MODO,SEN");
    } else {
      imprimirEvento("[OK] Ritmo normal restaurado (Potenciometro).");
      emitirEventoAudio("@OK");
      emitirEventoAudio("@MODO,POT");
    }
  }
}

void reportarEstadoSerial(unsigned long ahora) {
#if MOSTRAR_MONITOR_SERIE
  if ((ahora - ultimoReporteSerialMs) < 1000) return;
  ultimoReporteSerialMs = ahora;

  Serial.print(F("Modo: "));
  switch (modoActual) {
    case MODO_POTENCIOMETRO:
      Serial.print(F("POTENCIOMETRO | BPM: "));
      Serial.println(bpmPotenciometro);
      break;
    case MODO_SENSOR:
      Serial.print(F("SENSOR MAX30102 | "));
      if (!sensorDisponible) {
        Serial.println(F("Sensor no conectado"));
      } else if (!dedoDetectado) {
        Serial.println(F("Esperando dedo (Reposo)"));
      } else if (!pulsoListo) {
        Serial.println(F("Detectando pulso..."));
      } else {
        Serial.print(F("BPM Persona (1:1): "));
        Serial.println(bpmSensor);
      }
      break;
    case MODO_ARRITMIA:
      Serial.print(F("ARRITMIA | Paso "));
      Serial.print(indiceArritmia + 1);
      Serial.print(F("/"));
      Serial.println(TOTAL_PASOS_ARRITMIA);
      break;
    case MODO_FIBRILACION:
      Serial.println(F("FIBRILACION"));
      break;
    case MODO_DESFIBRILANDO:
      Serial.println(F("DESFIBRILANDO..."));
      break;
  }
#endif
}

// ============================================================================
// SETUP Y LOOP PRINCIPAL
// ============================================================================

void setup() {
#if MOSTRAR_MONITOR_SERIE || ENVIAR_EVENTOS_AUDIO
  Serial.begin(115200);
#endif

  pinMode(PIN_BTN_SENSOR, INPUT_PULLUP);
  pinMode(PIN_BTN_ARRITMIA, INPUT_PULLUP);
  pinMode(PIN_BTN_FIBRILACION, INPUT_PULLUP);
  pinMode(PIN_LED_LATIDO, OUTPUT);

  servoSup.attach(PIN_SERVO_SUP);
  servoInf.attach(PIN_SERVO_INF);
  llevarAReposo();

  potFiltrado = analogRead(PIN_POT);
  randomSeed(analogRead(A1));

  // Inicializar I2C con timeout de protección y MAX30102 (A4 = SDA, A5 = SCL)
  // Si aún no está conectado, el resto del proyecto funciona igual sin bloquearse.
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);
#endif

  if (iniciarSensorMax30102()) {
    imprimirEvento("[INIT] Sensor MAX30102 iniciado correctamente.");
  } else {
    imprimirEvento("[AVISO] No se encontro el MAX30102. El resto de modos funciona normal.");
  }

  ultimoUpdateCicloMs = millis();
  imprimirEvento("[INIT] Corazon listo en Modo Potenciometro.");
  emitirEventoAudio("@INIT");
}

void loop() {
  unsigned long ahora = millis();

  // 1. Leer entradas continuamente sin bloquear el procesador
  gestionarBotones(ahora);
  actualizarPotenciometro();
  if (modoActual == MODO_SENSOR || modoBase == MODO_SENSOR) {
    actualizarSensorMax30102(ahora);
    ahora = millis(); // Sincroniza reloj post-I2C para servos y fase
  }

  unsigned long dtMs = ahora - ultimoUpdateCicloMs;
  ultimoUpdateCicloMs = ahora;

  // 2. Ejecutar comportamiento según el modo activo
  switch (modoActual) {
    case MODO_POTENCIOMETRO: {
      unsigned long duracionMs = 60000UL / (unsigned long)bpmPotenciometro;
      ejecutarLatidoCoordinado(duracionMs, 0, 1.0f, dtMs, ahora);
      break;
    }

    case MODO_SENSOR: {
      if (sensorDisponible && dedoDetectado && latidoSensorActivo) {
        // Duración de la animación ajustada al BPM medido (tope 950 ms para que
        // la contracción siga siendo ágil en pulsos lentos y espere en reposo el próximo pico)
        unsigned long duracionMs = constrain(60000UL / (unsigned long)bpmSensor, 330UL, 950UL);
        ejecutarLatidoCoordinado(duracionMs, 0, 1.0f, dtMs, ahora);
      } else {
        // Sin dedo o esperando el próximo pulso real: corazón quieto en reposo
        faseCiclo = 0.0f;
        reiniciarCicloAudio();
        llevarAReposo();
        if (!dedoDetectado && !estadoIdleEmitido) {
          estadoIdleEmitido = true;
          emitirEventoAudio("@IDLE");
        }
      }
      break;
    }

    case MODO_ARRITMIA: {
      unsigned long duracionMs = PATRON_ARRITMIA[indiceArritmia].duracionLatidoMs;
      uint16_t pausaMs = PATRON_ARRITMIA[indiceArritmia].pausaExtraMs;
      float escala = PATRON_ARRITMIA[indiceArritmia].escalaAmplitud;
      ejecutarLatidoCoordinado(duracionMs, pausaMs, escala, dtMs, ahora);
      break;
    }

    case MODO_FIBRILACION: {
      ejecutarFibrilacion(ahora);
      break;
    }

    case MODO_DESFIBRILANDO: {
      ejecutarDesfibrilacion(ahora);
      break;
    }
  }

  // 3. Reporte periódico opcional por Monitor Serie
  reportarEstadoSerial(ahora);
}
