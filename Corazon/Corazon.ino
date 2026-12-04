/*
 * ============================================================================
 * PROYECTO ROBÓTICA: CORAZÓN ARTIFICIAL 
 * ============================================================================
 * Hardware:
 *  - Servo Superior (Aurícula / Sup. Derecha)  -> Pin 10
 *  - Servo Inferior (Ventrículo / Inf. Derecha)-> Pin 11
 *  - Potenciómetro (Control de BPM base)       -> Pin A0
 *  - Botón 1 (Modo Sensor MAX30102)            -> Pin 2 ( a GND, INPUT_PULLUP )
 *  - Botón 2 (Modo Arritmia)                   -> Pin 3 ( a GND, INPUT_PULLUP )
 *  - Botón 3 (Fibrilación / Desfibrilación)    -> Pin 4 ( a GND, INPUT_PULLUP )
 *  - Sensor MAX30102 (I2C)                     -> SDA: A4 | SCL: A5
 *
 * ============================================================================
 */

#include <Servo.h>
#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"

// ============================================================================
// 1. CONFIGURACIÓN DE PINES
// ============================================================================
#define PIN_SERVO_SUP       10   // Servo parte frontal superior derecha
#define PIN_SERVO_INF       11   // Servo parte frontal inferior derecha
#define PIN_POT             A0   // Potenciómetro de control de BPM

#define PIN_BTN_SENSOR      2    // Botón 1: Alterna Modo Sensor MAX30102
#define PIN_BTN_ARRITMIA    3    // Botón 2: Alterna Modo Arritmia
#define PIN_BTN_FIBRILACION 4    // Botón 3: Fibrilación -> Desfibrilación

#define PIN_LED_LATIDO      LED_BUILTIN // LED interno (Pin 13) acompaña el pulso

// ============================================================================
// 2. CONFIGURACIÓN DE ÁNGULOS DE SERVOS (0° a 180°)
//    Nota: Si en un futuro cambian de "tirar" a "empujar", basta con invertir
//    los valores de REPOSO y SISTOLE (ej. REPOSO 80 y SISTOLE 30).
// ============================================================================
#define ANG_SUP_REPOSO      70   // Ángulo relajado (diástole) servo superior
#define ANG_SUP_SISTOLE     115   // Ángulo de tracción (sístole) servo superior

#define ANG_INF_REPOSO      70   // Ángulo relajado (diástole) servo inferior
#define ANG_INF_SISTOLE     125   // Ángulo de tracción (sístole) servo inferior

#define ANG_SUP_SHOCK       155  // Contracción profunda al desfibrilar (superior, máx 180)
#define ANG_INF_SHOCK       160  // Contracción profunda al desfibrilar (inferior, máx 180)

// ============================================================================
// 3. PARÁMETROS FISIOLÓGICOS Y DE FUNCIONAMIENTO
// ============================================================================
#define BPM_MIN             60   // BPM mínimos con potenciómetro
#define BPM_MAX             200  // BPM máximos con potenciómetro

#define BPM_SENSOR_MIN      45   // Límite inferior válido para lecturas MAX30102
#define BPM_SENSOR_MAX      180  // Límite superior válido para lecturas MAX30102
#define UMBRAL_DEDO_IR      50000L // Valor IR mínimo para considerar que hay dedo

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
ModoCorazon modoPrevioArritmia = MODO_POTENCIOMETRO;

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

// Variables Sensor MAX30102
bool sensorDisponible = false;
bool dedoDetectado = false;
bool pulsoListo = false;
byte historialBpm[4];
byte indiceHistorial = 0;
byte muestrasValidas = 0;
unsigned long ultimoLatidoSensorMs = 0;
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

// Reinicia el acumulador de muestras del MAX30102
void reiniciarFiltroSensor() {
  dedoDetectado = false;
  pulsoListo = false;
  indiceHistorial = 0;
  muestrasValidas = 0;
  ultimoLatidoSensorMs = 0;
  if (sensorDisponible) {
    sensorPulso.clearFIFO();
  }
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

void actualizarSensorMax30102(unsigned long ahora) {
  if (!sensorDisponible) return;

  long valorIR = sensorPulso.getIR();

  // Verificar si hay un dedo apoyado en el sensor
  if (valorIR < UMBRAL_DEDO_IR) {
    if (dedoDetectado) {
      reiniciarFiltroSensor();
      imprimirEvento("[SENSOR] Dedo retirado -> Corazon en espera.");
      estadoIdleEmitido = true;
      emitirEventoAudio("@IDLE");
    }
    return;
  }

  if (!dedoDetectado) {
    dedoDetectado = true;
    ultimoLatidoSensorMs = 0;
    imprimirEvento("[SENSOR] Dedo detectado -> Midiendo pulso...");
    emitirEventoAudio("@DEDO");
  }

  // Detección de latido por onda infrarroja
  if (checkForBeat(valorIR)) {
    if (ultimoLatidoSensorMs > 0) {
      unsigned long delta = ahora - ultimoLatidoSensorMs;
      float bpmInstantaneo = 60000.0f / (float)delta;

      if (bpmInstantaneo >= BPM_SENSOR_MIN && bpmInstantaneo <= BPM_SENSOR_MAX) {
        historialBpm[indiceHistorial] = (byte)(bpmInstantaneo + 0.5f);
        indiceHistorial = (indiceHistorial + 1) % 4;
        if (muestrasValidas < 4) muestrasValidas++;

        int suma = 0;
        for (byte i = 0; i < muestrasValidas; i++) {
          suma += historialBpm[i];
        }
        bpmSensor = suma / muestrasValidas;
        pulsoListo = true;
      }
    }
    ultimoLatidoSensorMs = ahora;
  }
}

void gestionarBotones(unsigned long ahora) {
  // Bloquear cambio manual durante el ~1.3s que dura la descarga de desfibrilación
  if (modoActual == MODO_DESFIBRILANDO) return;

  // --- BOTÓN 1: MODO SENSOR MAX30102 ---
  if (botonPresionado(btnSensor, ahora)) {
    if (modoActual == MODO_SENSOR) {
      modoActual = MODO_POTENCIOMETRO;
      faseCiclo = 0.0f;
      reiniciarCicloAudio();
      estadoIdleEmitido = false;
      imprimirEvento("[MODO] Potenciometro (Base)");
      emitirEventoAudio("@MODO,POT");
    } else {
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
      modoActual = modoPrevioArritmia;
      faseCiclo = 0.0f;
      reiniciarCicloAudio();
      imprimirEvento("[MODO] Saliendo de Arritmia -> Volviendo al modo anterior");
      emitirEventoAudio(modoActual == MODO_SENSOR ? "@MODO,SEN" : "@MODO,POT");
    } else {
      // Guardar a qué modo volver (Potenciómetro o Sensor)
      if (modoActual == MODO_SENSOR) {
        modoPrevioArritmia = MODO_SENSOR;
      } else {
        modoPrevioArritmia = MODO_POTENCIOMETRO;
      }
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
    // Fase 3: Recupera el ritmo sinusal normal controlado por el potenciómetro
    modoActual = MODO_POTENCIOMETRO;
    faseCiclo = 0.0f;
    reiniciarCicloAudio();
    estadoIdleEmitido = false;
    imprimirEvento("[OK] Ritmo normal restaurado (Potenciometro).");
    emitirEventoAudio("@OK");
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
        Serial.println(F("Detectando primeros latidos..."));
      } else {
        Serial.print(F("BPM Persona: "));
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

  // Inicializar MAX30102 por I2C (A4 = SDA, A5 = SCL)
  // Si aún no está conectado, el resto del proyecto funciona igual sin bloquearse.
  if (sensorPulso.begin(Wire, I2C_SPEED_FAST)) {
    sensorPulso.setup();                    // Configuración óptima para checkForBeat()
    sensorPulso.setPulseAmplitudeRed(0x0A); // LED rojo tenue indica encendido
    sensorPulso.setPulseAmplitudeGreen(0);  // Apagar LED verde
    sensorDisponible = true;
    imprimirEvento("[INIT] Sensor MAX30102 iniciado correctamente.");
  } else {
    sensorDisponible = false;
    imprimirEvento("[AVISO] No se encontro el MAX30102. El resto de modos funciona normal.");
  }

  ultimoUpdateCicloMs = millis();
  imprimirEvento("[INIT] Corazon listo en Modo Potenciometro.");
  emitirEventoAudio("@INIT");
}

void loop() {
  unsigned long ahora = millis();
  unsigned long dtMs = ahora - ultimoUpdateCicloMs;
  ultimoUpdateCicloMs = ahora;

  // 1. Leer entradas continuamente sin bloquear el procesador
  gestionarBotones(ahora);
  actualizarPotenciometro();
  if (modoActual == MODO_SENSOR || modoPrevioArritmia == MODO_SENSOR) {
    actualizarSensorMax30102(ahora);
  }

  // 2. Ejecutar comportamiento según el modo activo
  switch (modoActual) {
    case MODO_POTENCIOMETRO: {
      unsigned long duracionMs = 60000UL / (unsigned long)bpmPotenciometro;
      ejecutarLatidoCoordinado(duracionMs, 0, 1.0f, dtMs, ahora);
      break;
    }

    case MODO_SENSOR: {
      if (sensorDisponible && dedoDetectado && pulsoListo) {
        unsigned long duracionMs = 60000UL / (unsigned long)bpmSensor;
        ejecutarLatidoCoordinado(duracionMs, 0, 1.0f, dtMs, ahora);
      } else {
        // Sin dedo o calibrando el primer pulso: corazón quieto en reposo
        faseCiclo = 0.0f;
        reiniciarCicloAudio();
        llevarAReposo();
        if (!estadoIdleEmitido) {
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
