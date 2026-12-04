#!/usr/bin/env python3
"""
Reproductor de audio de baja latencia sincronizado por puerto serie (USB)
para el proyecto Corazón Artificial (Corazon.ino).

Uso rápido:
  ./iniciar.sh                # Auto-detecta el Arduino y arranca
  ./iniciar.sh --monitor      # Igual, con pitidos de monitor médico ECG activados
  ./iniciar.sh --test         # Prueba interactiva por teclado sin Arduino

Controles en vivo por teclado:
  [m] Alternar modo monitor ECG (bip en cada latido + alarma en fibrilación)
  [+] / [-] Subir o bajar volumen
  [q] Salir
"""

from __future__ import annotations

import argparse
import glob
import os
import select
import sys
import termios
import threading
import time
import tty
from pathlib import Path

# Silenciar mensaje de bienvenida de pygame en consola
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import pygame
import serial
from serial.tools import list_ports

BASE_DIR = Path(__file__).resolve().parent
AUDIOS_DIR = BASE_DIR / "audios"

ARCHIVOS_REQUERIDOS = [
    "lub.wav",
    "dub.wav",
    "lub_fuerte.wav",
    "fibrilacion.wav",
    "shock.wav",
    "pausa_shock.wav",
    "dedo.wav",
    "ecg_bip.wav",
    "alarma_fib.wav",
]


class MotorAudio:
    """Mixer de baja latencia con todos los sonidos precargados en RAM."""

    def __init__(self, volumen: float = 0.90, modo_monitor: bool = False, buffer_size: int = 256):
        self.volumen = max(0.0, min(1.0, volumen))
        self.modo_monitor = modo_monitor
        self.en_fibrilacion = False
        self._fib_fading_out = False
        self._alarma_fading_out = False
        self.cargando_shock = False
        self.protocolo_nativo = False
        self.primer_latido_post_shock = False
        self.buffer_usado = buffer_size

        self._asegurar_audios()
        self._iniciar_mixer(buffer_size)

        self.sonidos: dict[str, pygame.mixer.Sound] = {
            nombre.removesuffix(".wav"): pygame.mixer.Sound(str(AUDIOS_DIR / nombre))
            for nombre in ARCHIVOS_REQUERIDOS
        }

        # Canales reservados para loops y shock; el resto (3..15) queda libre para latidos
        pygame.mixer.set_num_channels(16)
        pygame.mixer.set_reserved(3)
        self.ch_fib = pygame.mixer.Channel(0)
        self.ch_alarma = pygame.mixer.Channel(1)
        self.ch_shock = pygame.mixer.Channel(2)

    def _asegurar_audios(self) -> None:
        faltantes = [f for f in ARCHIVOS_REQUERIDOS if not (AUDIOS_DIR / f).exists()]
        if faltantes:
            print(f"[AUDIO] Faltan archivos WAV ({', '.join(faltantes)}). Generándolos automáticamente...")
            import generar_sonidos
            generar_sonidos.main()

    def _iniciar_mixer(self, buffer_size: int) -> None:
        for buf in (buffer_size, 512, 1024):
            try:
                pygame.mixer.pre_init(frequency=44100, size=-16, channels=2, buffer=buf)
                pygame.mixer.init()
                self.buffer_usado = buf
                return
            except pygame.error:
                continue
        raise RuntimeError("No se pudo inicializar el dispositivo de audio (pygame.mixer).")

    def _reproducir_libre(self, clave: str, ganancia: float = 1.0) -> None:
        snd = self.sonidos[clave]
        ch = pygame.mixer.find_channel(True)
        if ch is not None:
            vol = max(0.0, min(1.0, self.volumen * ganancia))
            ch.set_volume(vol)
            ch.play(snd)

    def tocar_s1(self, fuerza_pct: int = 100) -> None:
        if self.en_fibrilacion:
            self.detener_fibrilacion(fade_ms=40)

        escala = max(0.45, min(1.25, fuerza_pct / 100.0))
        usar_fuerte = (fuerza_pct >= 108) or self.primer_latido_post_shock
        self.primer_latido_post_shock = False

        clave = "lub_fuerte" if usar_fuerte else "lub"
        self._reproducir_libre(clave, ganancia=min(1.0, escala))

        if self.modo_monitor:
            self._reproducir_libre("ecg_bip", ganancia=0.55)

    def tocar_s2(self, fuerza_pct: int = 100) -> None:
        if self.en_fibrilacion:
            return
        escala = max(0.45, min(1.15, fuerza_pct / 100.0))
        self._reproducir_libre("dub", ganancia=min(1.0, escala * 0.92))

    def iniciar_fibrilacion(self) -> None:
        self.en_fibrilacion = True
        self.cargando_shock = False
        if self._fib_fading_out or not self.ch_fib.get_busy():
            # Detener primero evita que un fadeout() previo cancele la reproducción nueva
            self.ch_fib.stop()
            self._fib_fading_out = False
            self.ch_fib.set_volume(self.volumen * 0.95)
            self.ch_fib.play(self.sonidos["fibrilacion"], loops=-1, fade_ms=40)
        else:
            self.ch_fib.set_volume(self.volumen * 0.95)
        self._actualizar_alarma_fib()

    def detener_fibrilacion(self, fade_ms: int = 60) -> None:
        self.en_fibrilacion = False
        if fade_ms <= 0:
            self._fib_fading_out = False
            self._alarma_fading_out = False
            self.ch_fib.stop()
            self.ch_alarma.stop()
        else:
            if self.ch_fib.get_busy():
                self._fib_fading_out = True
                self.ch_fib.fadeout(fade_ms)
            else:
                self._fib_fading_out = False
            if self.ch_alarma.get_busy():
                self._alarma_fading_out = True
                self.ch_alarma.fadeout(fade_ms)
            else:
                self._alarma_fading_out = False

    def _actualizar_alarma_fib(self) -> None:
        if self.en_fibrilacion and self.modo_monitor:
            if self._alarma_fading_out or not self.ch_alarma.get_busy():
                self.ch_alarma.stop()
                self._alarma_fading_out = False
                self.ch_alarma.set_volume(self.volumen * 0.65)
                self.ch_alarma.play(self.sonidos["alarma_fib"], loops=-1, fade_ms=40)
            else:
                self.ch_alarma.set_volume(self.volumen * 0.65)
        else:
            if self.ch_alarma.get_busy():
                self._alarma_fading_out = True
                self.ch_alarma.fadeout(40)
            else:
                self._alarma_fading_out = False

    def tocar_carga_shock(self) -> None:
        # Baja suavemente el volumen de la fibrilación para destacar la carga ascendente del desfibrilador
        if self.en_fibrilacion:
            self.ch_fib.set_volume(self.volumen * 0.42)
            self.ch_alarma.set_volume(self.volumen * 0.30)
        self.cargando_shock = True
        self.primer_latido_post_shock = True
        self.ch_shock.set_volume(self.volumen)
        self.ch_shock.play(self.sonidos["shock"])

    def tocar_shock(self) -> None:
        # Corte en seco de la fibrilación justo en el impacto
        self.detener_fibrilacion(fade_ms=0)
        self.primer_latido_post_shock = True
        if not self.cargando_shock:
            # Respaldo si llegó @SHOCK sin @CARGA previo
            self.ch_shock.set_volume(self.volumen)
            self.ch_shock.play(self.sonidos["shock"])
        self.cargando_shock = False

    def tocar_pausa_shock(self) -> None:
        self.cargando_shock = False
        self.detener_fibrilacion(fade_ms=0)
        # Deja terminar limpiamente la cola de shock.wav hacia el silencio dramático post-descarga

    def tocar_dedo(self) -> None:
        self._reproducir_libre("dedo", ganancia=0.55)

    def silenciar_estado(self) -> None:
        self.cargando_shock = False
        self.detener_fibrilacion(fade_ms=80)

    def alternar_monitor(self) -> bool:
        self.modo_monitor = not self.modo_monitor
        self._actualizar_alarma_fib()
        return self.modo_monitor

    def ajustar_volumen(self, delta: float) -> float:
        self.volumen = round(max(0.0, min(1.0, self.volumen + delta)), 2)
        if self.en_fibrilacion:
            self.ch_fib.set_volume(self.volumen * 0.95)
            self.ch_alarma.set_volume(self.volumen * 0.65)
        return self.volumen

    def cerrar(self) -> None:
        self.detener_fibrilacion(fade_ms=0)
        pygame.mixer.quit()


def detectar_puerto_arduino() -> str | None:
    """Busca automáticamente el puerto serie del Arduino."""
    candidatos = list(list_ports.comports())
    palabras_clave = ("arduino", "ch340", "cp210", "ftdi", "usb serial", "acm", "uno", "nano", "mega")

    for p in candidatos:
        desc = f"{p.description} {p.manufacturer or ''} {p.device}".lower()
        if any(k in desc for k in palabras_clave):
            return p.device

    for patron in ("/dev/ttyACM*", "/dev/ttyUSB*"):
        encontrados = sorted(glob.glob(patron))
        if encontrados:
            return encontrados[0]

    return None


def procesar_linea(linea: str, audio: MotorAudio, verbose: bool = False) -> None:
    """Interpreta una línea recibida desde Corazon.ino y dispara el sonido al instante."""
    texto = linea.replace("\x00", "").strip()
    if not texto:
        return

    # Si hubo un byte suelto de ruido eléctrico antes de un evento '@', rescatar desde '@'
    if not texto.startswith("@") and "@" in texto and not texto.startswith(("Modo:", "[")):
        texto = texto[texto.index("@") :]

    # 1. Eventos rápidos de sincronización (@S1, @S2, @FIB, @CARGA, @SHOCK, etc.)
    if texto.startswith("@"):
        audio.protocolo_nativo = True
        partes = texto.split(",", 1)
        tag = partes[0]
        arg = partes[1] if len(partes) > 1 else ""

        if tag == "@S1":
            fuerza = int(arg) if arg.isdigit() else 100
            audio.tocar_s1(fuerza)
            if verbose:
                print(f"  ♥ LUB ({fuerza}%)")
        elif tag == "@S2":
            fuerza = int(arg) if arg.isdigit() else 100
            audio.tocar_s2(fuerza)
            if verbose:
                print(f"    dub ({fuerza}%)")
        elif tag == "@FIB":
            estaba_sonando = audio.en_fibrilacion and audio.ch_fib.get_busy() and not audio._fib_fading_out
            audio.iniciar_fibrilacion()
            if not estaba_sonando:
                print("[AUDIO] ⚡ FIBRILACIÓN -> loop activo")
        elif tag == "@CARGA":
            audio.tocar_carga_shock()
            print("[AUDIO] 🔋 Cargando desfibrilador (2,26 s)...")
        elif tag == "@SHOCK":
            audio.tocar_shock()
            print("[AUDIO] 💥 ¡DESFIBRILACIÓN / SHOCK!")
        elif tag == "@PAUSA":
            audio.tocar_pausa_shock()
            print("[AUDIO] ... pausa post-shock ...")
        elif tag == "@OK":
            audio.detener_fibrilacion(fade_ms=40)
            print("[AUDIO] ✓ Ritmo sinusal recuperado")
        elif tag == "@IDLE":
            audio.silenciar_estado()
            print("[AUDIO] ⏸ Corazón en espera (silencio)")
        elif tag == "@DEDO":
            audio.tocar_dedo()
            print("[AUDIO] 👆 Dedo detectado en MAX30102")
        elif tag == "@MODO":
            audio.detener_fibrilacion(fade_ms=60)
            nombres = {"POT": "Potenciómetro", "SEN": "Sensor MAX30102", "ARR": "Arritmia"}
            print(f"[AUDIO] Modo -> {nombres.get(arg, arg)}")
        elif tag == "@INIT":
            audio.silenciar_estado()
            print("[AUDIO] Arduino inicializado y sincronizado.")
        return

    # 2. Respaldo redundante para fibrilación (si se perdió @FIB por ruido USB o se abrió el script ya fibrilando)
    if (
        "[MODO] ¡FIBRILACION!" in texto
        or "[MODO] FIBRILACION" in texto
        or "Modo: FIBRILACION" in texto
    ):
        if not audio.cargando_shock:
            estaba_sonando = audio.en_fibrilacion and audio.ch_fib.get_busy() and not audio._fib_fading_out
            audio.iniciar_fibrilacion()
            if not estaba_sonando:
                print("[AUDIO] ⚡ FIBRILACIÓN -> loop activo")

    # 3. Respaldo compatible solo si el Arduino aún no envía tags @
    if not audio.protocolo_nativo:
        if "Cargando desfibrilador" in texto:
            audio.tocar_carga_shock()
        elif "DESFIBRILANDO" in texto:
            audio.tocar_shock()
        elif "[OK] Ritmo normal" in texto:
            audio.detener_fibrilacion(fade_ms=40)

    if texto.startswith(("Modo:", "[INIT]", "[MODO]", "[SENSOR]", "[AVISO]", "[SHOCK]", "[OK]")):
        print(f"[ARDUINO] {texto}")


class LectorTeclado:
    """Lee teclas sueltas sin presionar Enter (no bloqueante, seguro en Linux)."""

    def __init__(self) -> None:
        self.activo = sys.stdin.isatty()
        self._attrs_orig = None

    def __enter__(self) -> "LectorTeclado":
        if self.activo:
            self._attrs_orig = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, *args) -> None:
        if self.activo and self._attrs_orig is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._attrs_orig)

    def leer_tecla(self, timeout: float = 0.0) -> str | None:
        if not self.activo:
            return None
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        if r:
            return sys.stdin.read(1)
        return None


def ejecutar_modo_test(audio: MotorAudio) -> None:
    print("\n=== MODO PRUEBA INTERACTIVO (sin Arduino) ===")
    print("  [1] Latido normal (LUB-DUB)")
    print("  [2] Latido fuerte de recuperación")
    print("  [3] Secuencia de arritmia (extrasístole + pausa 900 ms + golpe fuerte)")
    print("  [4] Alternar fibrilación (loop continuo)")
    print("  [5] Desfibrilación completa (SHOCK + pausa + recuperación)")
    print("  [m] Alternar modo monitor ECG (bip + alarma)")
    print("  [+] / [-] Volumen    |    [q] Salir\n")

    with LectorTeclado() as kb:
        while True:
            tecla = kb.leer_tecla(timeout=0.05)
            if not tecla:
                continue
            k = tecla.lower()
            if k == "q":
                break
            elif k == "m":
                estado = "ACTIVADO" if audio.alternar_monitor() else "DESACTIVADO"
                print(f"[CONTROL] Modo monitor ECG: {estado}")
            elif k in ("+", "="):
                print(f"[CONTROL] Volumen: {int(audio.ajustar_volumen(0.10) * 100)}%")
            elif k in ("-", "_"):
                print(f"[CONTROL] Volumen: {int(audio.ajustar_volumen(-0.10) * 100)}%")
            elif k == "1":
                print("  ♥ Latido normal (75 BPM)")
                audio.tocar_s1(100)
                time.sleep(0.256)
                audio.tocar_s2(100)
            elif k == "2":
                print("  ♥ Latido fuerte (115%)")
                audio.tocar_s1(115)
                time.sleep(0.240)
                audio.tocar_s2(115)
            elif k == "3":
                print("  ♥ Secuencia de arritmia...")
                # Normal -> extrasístole rápida -> pausa 900 ms -> golpe fuerte
                for dur, pausa, fuerza in [(0.65, 0.0, 100), (0.34, 0.90, 75), (0.75, 0.10, 115), (0.37, 0.0, 85), (0.37, 0.0, 85)]:
                    audio.tocar_s1(fuerza)
                    time.sleep(dur * 0.32)
                    audio.tocar_s2(fuerza)
                    time.sleep(dur * 0.68 + pausa)
                print("  ✓ Fin de secuencia de arritmia")
            elif k == "4":
                if audio.en_fibrilacion:
                    audio.detener_fibrilacion()
                    print("  ⏸ Fibrilación detenida")
                else:
                    audio.iniciar_fibrilacion()
                    print("  ⚡ Fibrilación iniciada (presioná 4 para parar o 5 para desfibrilar)")
            elif k == "5":
                print("  🔋 Cargando desfibrilador (2,26 s)...")
                audio.tocar_carga_shock()
                time.sleep(2.265)
                print("  💥 ¡DESFIBRILANDO!")
                audio.tocar_shock()
                time.sleep(0.45)
                audio.tocar_pausa_shock()
                print("  ... pausa post-shock (1.2 s) ...")
                time.sleep(1.20)
                print("  ✓ Ritmo normal recuperado")
                for _ in range(2):
                    audio.tocar_s1(100)
                    time.sleep(0.256)
                    audio.tocar_s2(100)
                    time.sleep(0.544)


def ejecutar_modo_serial(audio: MotorAudio, puerto_fijo: str | None, baudios: int, verbose: bool) -> None:
    detener = threading.Event()

    def hilo_teclado() -> None:
        with LectorTeclado() as kb:
            while not detener.is_set():
                tecla = kb.leer_tecla(timeout=0.1)
                if not tecla:
                    continue
                k = tecla.lower()
                if k == "q":
                    detener.set()
                    break
                elif k == "m":
                    estado = "ACTIVADO" if audio.alternar_monitor() else "DESACTIVADO"
                    print(f"[CONTROL] Modo monitor ECG: {estado}")
                elif k in ("+", "="):
                    print(f"[CONTROL] Volumen: {int(audio.ajustar_volumen(0.10) * 100)}%")
                elif k in ("-", "_"):
                    print(f"[CONTROL] Volumen: {int(audio.ajustar_volumen(-0.10) * 100)}%")

    t_kb = threading.Thread(target=hilo_teclado, daemon=True)
    t_kb.start()

    print("\nControles en vivo: [m] Monitor ECG on/off | [+/-] Volumen | [q] o Ctrl+C Salir\n")

    aviso_espera_mostrado = False

    while not detener.is_set():
        puerto = puerto_fijo or detectar_puerto_arduino()
        if not puerto:
            if not aviso_espera_mostrado:
                print("[USB] Esperando conexión del Arduino (ttyACM* / ttyUSB*)...")
                aviso_espera_mostrado = True
            time.sleep(0.8)
            continue

        aviso_espera_mostrado = False
        try:
            with serial.Serial(puerto, baudios, timeout=0.05) as ser:
                print(f"[USB] Conectado a {puerto} @ {baudios} baudios.")
                # Pequeña espera al abrir puerto y limpieza de bytes viejos
                time.sleep(0.15)
                ser.reset_input_buffer()

                while not detener.is_set():
                    raw = ser.readline()
                    if not raw:
                        continue
                    linea = raw.decode("utf-8", errors="ignore")
                    procesar_linea(linea, audio, verbose=verbose)

        except serial.SerialException as e:
            audio.silenciar_estado()
            msg = str(e)
            if "Permission denied" in msg or "Permiso denegado" in msg:
                print(f"[ERROR] Sin permisos para abrir {puerto}.")
                print("        Ejecutá una vez: sudo usermod -aG dialout $USER  (y reiniciá sesión)")
                break
            print(f"[USB] Desconectado o puerto ocupado ({e}). Reintentando en 1 s...")
            time.sleep(1.0)


def main() -> None:
    parser = argparse.ArgumentParser(description="Reproductor de audio de baja latencia para Corazon.ino")
    parser.add_argument("-p", "--puerto", default=None, help="Puerto serie manual (ej: /dev/ttyACM0)")
    parser.add_argument("-b", "--baudios", type=int, default=115200, help="Baudrate (default: 115200)")
    parser.add_argument("-v", "--volumen", type=float, default=0.90, help="Volumen inicial 0.0 a 1.0 (default: 0.90)")
    parser.add_argument("--buffer", type=int, default=256, help="Buffer de audio en muestras (default: 256 ≈ 5.8 ms)")
    parser.add_argument("--monitor", action="store_true", help="Iniciar con pitido de monitor ECG y alarma activados")
    parser.add_argument("--verbose", action="store_true", help="Imprimir cada evento @S1/@S2 en consola")
    parser.add_argument("--test", action="store_true", help="Modo prueba interactivo por teclado sin Arduino")
    args = parser.parse_args()

    audio = MotorAudio(volumen=args.volumen, modo_monitor=args.monitor, buffer_size=args.buffer)
    latencia_ms = (audio.buffer_usado / 44100.0) * 1000.0
    print(f"[AUDIO] Listo (44.1 kHz, buffer {audio.buffer_usado} muestras ≈ {latencia_ms:.1f} ms, volumen {int(audio.volumen * 100)}%)")
    print(f"[AUDIO] Modo monitor ECG: {'ACTIVADO' if audio.modo_monitor else 'DESACTIVADO (solo orgánico)'}")

    try:
        if args.test:
            ejecutar_modo_test(audio)
        else:
            ejecutar_modo_serial(audio, args.puerto, args.baudios, args.verbose)
    except KeyboardInterrupt:
        print("\n[AUDIO] Saliendo...")
    finally:
        audio.cerrar()


if __name__ == "__main__":
    main()
