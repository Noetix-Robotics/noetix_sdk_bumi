"""Prueba de WAV en PC o mediante el ejemplo MediaController del SDK BUMI.

Sin --robot solo inspecciona el archivo: no importa el SDK ni abre DDS.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys
import wave


HERE = Path(__file__).resolve().parent
DEFAULT_WAV = HERE / "audio" / "saludo_es_robot.wav"
DEFAULT_SDK = (
    HERE.parent.parent
    if (HERE.parent.parent / "examples/py/test_media.py").is_file()
    else Path("/home/pmirr/projects/noetix_sdk_bumi")
)


def sdk_files(sdk: Path) -> tuple[Path, Path, Path]:
    return sdk / ".venv/bin/python", sdk / "examples/py/test_media.py", sdk / "config/dds.xml"


def check_sdk(sdk: Path) -> int:
    """Importa el binding en un proceso separado, sin crear controladores DDS."""
    if sys.platform != "linux":
        print("La comprobacion del SDK se ejecuta desde Ubuntu/WSL.", file=sys.stderr)
        return 2
    python, example, config = sdk_files(sdk)
    if not all(path.is_file() for path in (python, example, config)):
        print(f"SDK incompleto o ruta incorrecta: {sdk}", file=sys.stderr)
        return 2
    code = (
        "import sys; from pathlib import Path; "
        "sys.path.insert(0, str(Path('build').resolve())); "
        "import numpy; import mediacontrol_py as m; "
        "assert callable(m.MediaController.publish_external_audio_playback_stream); "
        "assert callable(m.AudioStream); "
        "print('SDK de audio disponible. No se ha inicializado DDS ni conectado al robot.')"
    )
    try:
        return subprocess.run([str(python), "-c", code], cwd=sdk, timeout=15, check=False).returncode
    except (OSError, subprocess.TimeoutExpired) as error:
        print(f"No se pudo comprobar el SDK: {error}", file=sys.stderr)
        return 2


def inspect_wav(path: Path) -> float:
    with wave.open(str(path), "rb") as wav:
        if wav.getcomptype() != "NONE":
            raise ValueError("Se requiere WAV PCM sin compresion.")
        if (wav.getnchannels(), wav.getsampwidth(), wav.getframerate()) != (2, 2, 16000):
            raise ValueError("Se requiere WAV estereo, PCM de 16 bits, 16000 Hz.")
        frames = wav.getnframes()
        duration = frames / 16000
        if not 0 < duration <= 30:
            raise ValueError("La prueba admite entre 0 y 30 segundos de audio.")
        if len(wav.readframes(frames)) != frames * 4:
            raise ValueError("El archivo WAV esta truncado.")
    return duration


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wav", nargs="?", type=Path, default=DEFAULT_WAV)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--pc", action="store_true", help="Escuchar en Windows.")
    mode.add_argument("--robot", action="store_true", help="Transmitir al robot desde WSL.")
    mode.add_argument("--sdk-check", action="store_true", help="Comprobar el modulo de audio sin robot ni WAV.")
    parser.add_argument("--sdk-root", type=Path, default=DEFAULT_SDK)
    args = parser.parse_args(argv)
    if args.sdk_check:
        return check_sdk(args.sdk_root.expanduser().resolve())
    wav_path = args.wav.expanduser().resolve()
    try:
        duration = inspect_wav(wav_path)
    except (OSError, ValueError, wave.Error, EOFError) as error:
        print(f"ERROR: {error}\nArchivo: {wav_path}", file=sys.stderr)
        if not wav_path.exists():
            print("Coloca un WAV PCM16 estereo de 16000 Hz en esa ruta o pasa su ruta como argumento.", file=sys.stderr)
        return 2
    print(f"WAV valido: {wav_path}\n{duration:.2f} s; 16000 Hz; 2 canales; PCM16.", flush=True)

    if args.pc:
        if sys.platform != "win32":
            print("--pc utiliza el reproductor integrado de Windows.", file=sys.stderr)
            return 2
        import winsound

        winsound.PlaySound(str(wav_path), winsound.SND_FILENAME | winsound.SND_NODEFAULT)
        return 0

    if not args.robot:
        print("Comprobacion local completada. No se ha conectado al robot.")
        return 0

    if sys.platform != "linux":
        print("Ejecuta --robot desde Ubuntu/WSL con el Python del SDK.", file=sys.stderr)
        return 2
    sdk = args.sdk_root.expanduser().resolve()
    python, example, config = sdk_files(sdk)
    if not all(path.is_file() for path in (python, example, config)):
        print(f"SDK incompleto o ruta incorrecta: {sdk}", file=sys.stderr)
        return 2
    print(
        "Se ejecutara el ejemplo oficial external_audio_playback. "
        "Requiere MediaController habilitado en el robot.\n"
        "La publicacion DDS no confirma por si sola que el robot reproduzca el audio.",
        flush=True,
    )
    try:
        result = subprocess.run(
            [str(python), "-u", str(example), "external_audio_playback", str(wav_path)],
            cwd=sdk,
            timeout=duration + 20,
            check=False,
        )
    except subprocess.TimeoutExpired:
        print("Tiempo de espera agotado. No se pudo confirmar la reproduccion.", file=sys.stderr)
        return 3
    except KeyboardInterrupt:
        print("Prueba cancelada.", file=sys.stderr)
        return 130
    except OSError as error:
        print(f"No se pudo iniciar el ejemplo: {error}", file=sys.stderr)
        return 2
    if result.returncode:
        return result.returncode
    print("El ejemplo termino. Confirma escuchando el altavoz si hubo reproduccion.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
