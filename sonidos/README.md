# Sonidos en Tiempo Real — Corazón Artificial

Sistema de audio de baja latencia (~6–15 ms) que lee por USB los eventos instantáneos de `Corazon.ino` y dispara sonidos graves y realistas sincronizados con cada latido, arritmia, fibrilación y desfibrilación.

## Cómo usarlo

1. **Subí la versión actualizada de `Corazon.ino`** al Arduino (tiene agregados los eventos instantáneos `@S1`, `@S2`, `@FIB`, `@SHOCK`, `@PAUSA`, `@OK`, `@IDLE` sin alterar nada de la lógica de servos).
2. **Cerrá el Monitor Serie de Arduino IDE** (para que el puerto USB quede libre).
3. Ejecutá desde la terminal:

```bash
cd /home/facunote/Documentos/Robotica/Corazon_animatronico/sonidos
./iniciar.sh
```

## Opciones útiles

- `./iniciar.sh --monitor` → Activa también el pitido de monitor médico (ECG) y la alarma en fibrilación.
- `./iniciar.sh --test` → Modo prueba por teclado para escuchar cada sonido sin tener el Arduino enchufado.
- `./iniciar.sh --puerto /dev/ttyACM0` → Fija manualmente el puerto USB si hay varios dispositivos conectados.
- `./iniciar.sh --volumen 1.0` → Arranca al 100% de volumen.

## Controles en vivo (mientras corre)

- **`m`**: Activa o desactiva el modo monitor médico ECG en caliente.
- **`+` / `-`**: Sube o baja el volumen en pasos del 10%.
- **`q`** (o `Ctrl+C`): Sale limpiamente.

## Personalizar sonidos

Todos los audios se cargan desde `audios/*.wav`:

| Archivo | Cuándo suena |
| --- | --- |
| `lub.wav` | S1 — Inicio de sístole (latido grave) |
| `dub.wav` | S2 — Cierre valvular (segundo golpe del latido) |
| `lub_fuerte.wav` | Latido fuerte (recuperación en arritmia o primer latido post-desfibrilación) |
| `fibrilacion.wav` | Loop continuo de temblor caótico mientras dura la fibrilación |
| `shock.wav` | Descarga eléctrica + impacto grave al desfibrilar |
| `pausa_shock.wav` | Cola sutil hacia el silencio tras la descarga |
| `dedo.wav` | Confirmación breve al apoyar el dedo en el sensor MAX30102 |
| `ecg_bip.wav` | Pitido de monitor ECG (solo si está activo con `m` o `--monitor`) |
| `alarma_fib.wav` | Alarma clínica en fibrilación (solo si está activo con `m` o `--monitor`) |

Podés reemplazar cualquier archivo por un `.wav` propio manteniendo el mismo nombre, o regenerar todos los originales ejecutando:

```bash
./.venv/bin/python generar_sonidos.py
```
