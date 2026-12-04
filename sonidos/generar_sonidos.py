#!/usr/bin/env python3
"""
Generador de sonidos realistas (.wav) para el proyecto Corazón Artificial.

Sintetiza archivos WAV a 44.1 kHz / 16-bit estéreo en la carpeta ./audios/:
  - lub.wav         : S1 (contracción sistólica grave y profunda)
  - dub.wav         : S2 (cierre valvular más seco y breve)
  - lub_fuerte.wav  : S1 contundente (recuperación post-pausa / post-shock)
  - fibrilacion.wav : Loop continuo sin cortes de temblor cardíaco caótico
  - shock.wav       : Descarga eléctrica de desfibrilador + golpe subgrave
  - pausa_shock.wav : Cola sutil de silencio tenso tras la descarga
  - dedo.wav        : Confirmación sutil al detectar dedo en el MAX30102
  - ecg_bip.wav     : Pitido clínico de monitor ECG (opcional, tecla 'm')
  - alarma_fib.wav  : Alarma clínica en loop para fibrilación (opcional, tecla 'm')

Todos los archivos resultantes son WAV estándar: si querés reemplazar cualquiera
por una grabación real, simplemente sobreescribí el archivo en ./audios/.
"""

from pathlib import Path
import wave
import numpy as np

SR = 44100
AUDIOS_DIR = Path(__file__).resolve().parent / "audios"


def filtro_fft(x: np.ndarray, f_low: float | None = None, f_high: float | None = None, orden: float = 4.0) -> np.ndarray:
    """Filtro suave tipo Butterworth en dominio de frecuencia (sin dependencia de SciPy)."""
    n = len(x)
    freqs = np.fft.rfftfreq(n, d=1.0 / SR)
    spec = np.fft.rfft(x)

    gain = np.ones_like(freqs)
    if f_low is not None and f_low > 0:
        # Evitar división por cero en DC
        f_safe = np.maximum(freqs, 1e-6)
        gain *= 1.0 / np.sqrt(1.0 + (f_low / f_safe) ** (2.0 * orden))
        gain[0] = 0.0
    if f_high is not None and f_high > 0:
        gain *= 1.0 / np.sqrt(1.0 + (freqs / f_high) ** (2.0 * orden))

    return np.fft.irfft(spec * gain, n=n)


def aplicar_fades(x: np.ndarray, fade_in_ms: float = 3.0, fade_out_ms: float = 12.0) -> np.ndarray:
    """Aplica fade-in y fade-out suaves para evitar clics o pops."""
    y = x.copy()
    n_in = min(len(y), max(1, int(SR * fade_in_ms / 1000.0)))
    n_out = min(len(y), max(1, int(SR * fade_out_ms / 1000.0)))
    y[:n_in] *= 0.5 * (1.0 - np.cos(np.pi * np.arange(n_in) / n_in))
    y[-n_out:] *= 0.5 * (1.0 + np.cos(np.pi * np.arange(n_out) / n_out))
    return y


def saturar_calido(x: np.ndarray, drive: float = 1.6) -> np.ndarray:
    """Saturación suave (tanh) que añade armónicos graves audibles incluso en parlantes chicos."""
    return np.tanh(x * drive) / np.tanh(drive)


def normalizar(x: np.ndarray, pico: float = 0.90) -> np.ndarray:
    x = x - np.mean(x)
    m = float(np.max(np.abs(x)))
    if m < 1e-9:
        return x
    return x * (pico / m)


def guardar_wav(nombre: str, mono_o_stereo: np.ndarray) -> Path:
    AUDIOS_DIR.mkdir(parents=True, exist_ok=True)
    ruta = AUDIOS_DIR / nombre

    if mono_o_stereo.ndim == 1:
        stereo = np.column_stack((mono_o_stereo, mono_o_stereo))
    else:
        stereo = mono_o_stereo

    clipped = np.clip(stereo, -1.0, 1.0)
    pcm = (clipped * 32767.0).astype(np.int16)

    with wave.open(str(ruta), "wb") as wf:
        wf.setnchannels(2)
        wf.setsampwidth(2)
        wf.setframerate(SR)
        wf.writeframes(pcm.tobytes())

    return ruta


def sintetizar_latido(
    duracion_s: float,
    f_sub_ini: float,
    f_sub_fin: float,
    f_body_ini: float,
    f_body_fin: float,
    decay_sub: float,
    decay_body: float,
    ruido_low: float,
    ruido_high: float,
    peso_ruido: float,
    drive: float,
    pico: float,
    seed: int,
) -> np.ndarray:
    rng = np.random.default_rng(seed)
    n = int(SR * duracion_s)
    t = np.arange(n) / SR

    # Barrido exponencial de frecuencia (sensación de golpe orgánico en el pecho)
    f_sub = f_sub_fin + (f_sub_ini - f_sub_fin) * np.exp(-t / (decay_sub * 0.45))
    fase_sub = 2.0 * np.pi * np.cumsum(f_sub) / SR
    env_sub = (1.0 - np.exp(-t / 0.008)) * np.exp(-t / decay_sub)
    sub = np.sin(fase_sub) * env_sub

    # Segundo armónico / cuerpo medio-grave (hace que se sienta contundente en cualquier parlante)
    f_body = f_body_fin + (f_body_ini - f_body_fin) * np.exp(-t / (decay_body * 0.40))
    fase_body = 2.0 * np.pi * np.cumsum(f_body) / SR
    env_body = (1.0 - np.exp(-t / 0.005)) * np.exp(-t / decay_body)
    body = 0.58 * np.sin(fase_body) * env_body

    # Transitorio orgánico de válvula y flujo sanguíneo
    ruido = rng.standard_normal(n)
    ruido_filt = filtro_fft(ruido, f_low=ruido_low, f_high=ruido_high, orden=3.0)
    ruido_filt = normalizar(ruido_filt, 1.0)
    env_ruido = (1.0 - np.exp(-t / 0.004)) * np.exp(-t / (decay_body * 0.72))
    textura = peso_ruido * ruido_filt * env_ruido

    # Mezcla, saturación cálida y limpieza subsónica (<25 Hz)
    mezcla = sub + body + textura
    mezcla = saturar_calido(mezcla, drive=drive)
    mezcla = filtro_fft(mezcla, f_low=24.0, f_high=550.0, orden=3.0)
    mezcla = aplicar_fades(mezcla, fade_in_ms=2.5, fade_out_ms=25.0)
    return normalizar(mezcla, pico=pico)


def sintetizar_fibrilacion(duracion_s: float = 3.0) -> np.ndarray:
    """Loop continuo de temblor ventricular caótico, denso y tenso (sin salto al repetir)."""
    rng = np.random.default_rng(42)
    n = int(SR * duracion_s)
    # Generamos con margen extra para hacer crossfade perfecto al final -> inicio
    overlap = int(SR * 0.35)
    n_tot = n + overlap
    t = np.arange(n_tot) / SR

    # Base de ruido grave vibrante
    ruido_base = filtro_fft(rng.standard_normal(n_tot), f_low=32.0, f_high=190.0, orden=3.0)
    ruido_base = normalizar(ruido_base, 1.0)

    # Modulación caótica tipo temblor muscular (varias frecuencias no armónicas entre 6 y 15 Hz)
    lfo = (
        0.55
        + 0.22 * np.sin(2.0 * np.pi * 7.3 * t + 0.4)
        + 0.16 * np.sin(2.0 * np.pi * 11.7 * t + 1.9)
        + 0.12 * np.sin(2.0 * np.pi * 14.9 * t + 3.1)
    )
    lfo = np.clip(lfo, 0.18, 1.0)
    rumble = ruido_base * lfo

    # Mini-sacudidas arrítmicas de baja frecuencia (simulan fibrilación de aurícula/ventrículo)
    sacudidas = np.zeros(n_tot)
    pos = int(SR * 0.02)
    while pos < n_tot - int(SR * 0.08):
        dur_m = int(SR * rng.uniform(0.055, 0.095))
        tm = np.arange(dur_m) / SR
        f0 = rng.uniform(55.0, 105.0)
        amp = rng.uniform(0.35, 0.85)
        pulso = amp * np.sin(2.0 * np.pi * f0 * tm) * np.exp(-tm / 0.022) * (1.0 - np.exp(-tm / 0.003))
        fin = min(n_tot, pos + dur_m)
        sacudidas[pos:fin] += pulso[: fin - pos]
        pos += int(SR * rng.uniform(0.055, 0.115))

    # Zumbido tenso muy grave debajo
    drone = 0.25 * np.sin(2.0 * np.pi * 48.0 * t) * (0.75 + 0.25 * np.sin(2.0 * np.pi * 3.0 * t))

    mezcla = 0.65 * rumble + 0.75 * sacudidas + drone
    mezcla = saturar_calido(mezcla, drive=1.8)
    mezcla = filtro_fft(mezcla, f_low=28.0, f_high=420.0, orden=3.0)

    # Crossfade igual-potencia del bloque final sobre el inicio para loop 100% invisible
    w = np.linspace(0.0, 1.0, overlap)
    fade_in = np.sin(0.5 * np.pi * w)
    fade_out = np.cos(0.5 * np.pi * w)
    loop = mezcla[:n].copy()
    loop[:overlap] = loop[:overlap] * fade_in + mezcla[n : n + overlap] * fade_out

    return normalizar(loop, pico=0.78)


def sintetizar_shock(duracion_s: float = 0.62) -> np.ndarray:
    """Descarga realista de desfibrilador: golpe seco de relé + impacto grave de pecho + pulso eléctrico crudo que corta en seco."""
    rng = np.random.default_rng(77)
    n = int(SR * duracion_s)
    t = np.arange(n) / SR

    # 1. Chasquido seco del relé/paletas al disparar (0 a 18 ms)
    rele_raw = filtro_fft(rng.standard_normal(n), f_low=1100.0, f_high=5200.0, orden=3.0)
    rele_raw = normalizar(rele_raw, 1.0)
    chispazo = 0.95 * rele_raw * np.exp(-t / 0.008)

    # 2. Impacto físico contundente en el pecho (contracción brusca simultánea de los servos)
    f_imp = 32.0 + 95.0 * np.exp(-t / 0.032)
    fase_imp = 2.0 * np.pi * np.cumsum(f_imp) / SR
    env_imp = (1.0 - np.exp(-t / 0.002)) * np.exp(-t / 0.13)
    impacto_sub = 1.35 * np.sin(fase_imp) * env_imp

    # Cuerpo sordo del golpe muscular (ruido muy grave tipo golpe en el tórax)
    golpe_pecho = filtro_fft(rng.standard_normal(n), f_low=45.0, f_high=240.0, orden=3.0)
    golpe_pecho = normalizar(golpe_pecho, 1.0)
    golpe_pecho *= (1.0 - np.exp(-t / 0.003)) * np.exp(-t / 0.085)

    # 3. Pulso eléctrico seco y crudo durante ~380 ms (corte limpio, sin barridos tipo videojuego)
    env_pulso = (1.0 - np.exp(-t / 0.003)) * np.where(t < 0.36, np.exp(-t / 0.35), np.exp(-(t - 0.36) / 0.030))
    # Zumbido grave de alta corriente (50 Hz + armónicos sucios)
    corriente = (
        0.55 * np.sin(2.0 * np.pi * 50.0 * t)
        + 0.38 * np.sin(2.0 * np.pi * 100.0 * t)
        + 0.25 * np.sin(2.0 * np.pi * 150.0 * t)
        + 0.16 * np.sin(2.0 * np.pi * 250.0 * t)
    )
    corriente = saturar_calido(corriente, drive=2.6)

    # Crujido eléctrico seco (banda media-alta sin tonos)
    crujido = filtro_fft(rng.standard_normal(n), f_low=450.0, f_high=3600.0, orden=2.5)
    crujido = normalizar(crujido, 1.0)
    # Pequeñas ráfagas irregulares de chispa sobre ruido filtrado
    env_chispa = np.clip(0.35 + 0.65 * np.abs(filtro_fft(rng.standard_normal(n), f_low=12.0, f_high=48.0, orden=2.0)) * 3.0, 0.2, 1.0)
    arco = (0.62 * corriente + 0.42 * crujido * env_chispa) * env_pulso

    mezcla = impacto_sub + 0.65 * golpe_pecho + chispazo + arco
    mezcla = saturar_calido(mezcla, drive=1.9)
    mezcla = filtro_fft(mezcla, f_low=26.0, f_high=5500.0, orden=3.0)
    mezcla = aplicar_fades(mezcla, fade_in_ms=1.5, fade_out_ms=45.0)
    return normalizar(mezcla, pico=0.95)


MP3_DESFIBRILADOR = AUDIOS_DIR / "Sonido de electrodos de desfibrilador.mp3"


def extraer_shock_desde_mp3(ruta_mp3: Path, inicio_s: float = 0.075, fin_s: float = 3.050) -> np.ndarray | None:
    """Extrae el ciclo completo real (carga 2,265 s + descarga 0,71 s) desde el MP3 del usuario."""
    if not ruta_mp3.exists():
        return None
    import os
    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
    os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
    import pygame

    pygame.mixer.pre_init(SR, -16, 2, 512)
    pygame.mixer.init()
    try:
        snd = pygame.mixer.Sound(str(ruta_mp3))
        arr = pygame.sndarray.array(snd).astype(np.float32) / 32768.0
    finally:
        pygame.mixer.quit()

    i0 = max(0, int(SR * inicio_s))
    i1 = min(len(arr), int(SR * fin_s))
    tramo = arr[i0:i1].copy()
    if tramo.ndim == 1:
        tramo = np.column_stack((tramo, tramo))

    # Realzar suavemente la fase de carga (0 -> 2.24s) para que se oiga nítida sobre la fibrilación,
    # dejando el golpe de descarga (desde 2.265s) a plena pegada natural
    t = np.arange(len(tramo)) / SR
    ganancia_carga = 2.4
    transicion = np.clip((t - 2.23) / 0.035, 0.0, 1.0)
    curva_gain = ganancia_carga * (1.0 - transicion) + 1.0 * transicion
    tramo *= curva_gain[:, None]

    # Fades cortos en los bordes para cero clics
    n_in = min(len(tramo), int(SR * 0.008))
    n_out = min(len(tramo), int(SR * 0.045))
    tramo[:n_in] *= (0.5 * (1.0 - np.cos(np.pi * np.arange(n_in) / n_in)))[:, None]
    tramo[-n_out:] *= (0.5 * (1.0 + np.cos(np.pi * np.arange(n_out) / n_out)))[:, None]

    pico = float(np.max(np.abs(tramo)))
    if pico > 1e-6:
        tramo *= 0.96 / pico
    return tramo


def sintetizar_dedo(duracion_s: float = 0.15) -> np.ndarray:
    """Pequeño toque limpio cuando el sensor MAX30102 detecta el dedo."""
    n = int(SR * duracion_s)
    t = np.arange(n) / SR
    tono = np.sin(2.0 * np.pi * 660.0 * t) * np.exp(-t / 0.045)
    tono += 0.45 * np.sin(2.0 * np.pi * 990.0 * t) * np.exp(-t / 0.030)
    tono = aplicar_fades(tono, fade_in_ms=3.0, fade_out_ms=25.0)
    return normalizar(tono, pico=0.32)


def sintetizar_ecg_bip(duracion_s: float = 0.095) -> np.ndarray:
    """Pitido clínico limpio tipo monitor cardíaco multiparamétrico."""
    n = int(SR * duracion_s)
    t = np.arange(n) / SR
    bip = np.sin(2.0 * np.pi * 980.0 * t) + 0.08 * np.sin(2.0 * np.pi * 1960.0 * t)
    bip = aplicar_fades(bip, fade_in_ms=5.0, fade_out_ms=12.0)
    return normalizar(bip, pico=0.35)


def sintetizar_alarma_fib(duracion_s: float = 1.2) -> np.ndarray:
    """Alarma urgente de monitor médico en loop para fibrilación (3 bips rápidos + pausa)."""
    n = int(SR * duracion_s)
    t = np.arange(n) / SR
    senal = np.zeros(n)

    for inicio in (0.04, 0.22, 0.40):
        dur = 0.11
        mask = (t >= inicio) & (t < inicio + dur)
        tl = t[mask] - inicio
        pulso = np.sin(2.0 * np.pi * 1180.0 * tl) + 0.18 * np.sin(2.0 * np.pi * 2360.0 * tl)
        pulso = aplicar_fades(pulso, fade_in_ms=4.0, fade_out_ms=8.0)
        senal[mask] = pulso

    return normalizar(senal, pico=0.34)


def main() -> None:
    print(f"Generando sonidos en {AUDIOS_DIR} ...")

    lub = sintetizar_latido(
        duracion_s=0.26,
        f_sub_ini=80.0,
        f_sub_fin=35.0,
        f_body_ini=142.0,
        f_body_fin=62.0,
        decay_sub=0.072,
        decay_body=0.046,
        ruido_low=75.0,
        ruido_high=260.0,
        peso_ruido=0.26,
        drive=1.75,
        pico=0.92,
        seed=1,
    )
    guardar_wav("lub.wav", lub)

    dub = sintetizar_latido(
        duracion_s=0.19,
        f_sub_ini=112.0,
        f_sub_fin=50.0,
        f_body_ini=205.0,
        f_body_fin=90.0,
        decay_sub=0.048,
        decay_body=0.032,
        ruido_low=130.0,
        ruido_high=390.0,
        peso_ruido=0.30,
        drive=1.55,
        pico=0.78,
        seed=2,
    )
    guardar_wav("dub.wav", dub)

    lub_fuerte = sintetizar_latido(
        duracion_s=0.31,
        f_sub_ini=88.0,
        f_sub_fin=31.0,
        f_body_ini=155.0,
        f_body_fin=56.0,
        decay_sub=0.090,
        decay_body=0.056,
        ruido_low=65.0,
        ruido_high=280.0,
        peso_ruido=0.30,
        drive=2.15,
        pico=0.96,
        seed=3,
    )
    guardar_wav("lub_fuerte.wav", lub_fuerte)

    guardar_wav("fibrilacion.wav", sintetizar_fibrilacion())

    shock_real = extraer_shock_desde_mp3(MP3_DESFIBRILADOR)
    if shock_real is not None:
        guardar_wav("shock.wav", shock_real)
        print(f"Usando descarga real recortada desde '{MP3_DESFIBRILADOR.name}' -> shock.wav")
    else:
        guardar_wav("shock.wav", sintetizar_shock())

    # Silencio limpio en pausa_shock.wav para que la descarga real termine en silencio dramático
    guardar_wav("pausa_shock.wav", np.zeros(int(SR * 0.05), dtype=np.float32))
    guardar_wav("dedo.wav", sintetizar_dedo())
    guardar_wav("ecg_bip.wav", sintetizar_ecg_bip())
    guardar_wav("alarma_fib.wav", sintetizar_alarma_fib())

    print("Listo: se generaron 9 archivos WAV en audios/.")


if __name__ == "__main__":
    main()
