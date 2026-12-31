# Saludo en español para BUMI

Prueba preparada para el SDK local, commit `95b264598ed671a76f7959a69c21b1b99f40c0b2`.

Carpeta de trabajo en el proyecto abierto en VS Code:
`/home/pmirr/projects/noetix_sdk_bumi/tools/audio_es/`.
La carpeta `OneDrive/BUMI/Development/audio_es` conserva la copia de instalación.

## Ejecutar desde VS Code en WSL

En **Terminal → Run Task**, están disponibles:

- `BUMI: audio - comprobar entorno`: comprueba el módulo compilado y NumPy sin
  inicializar DDS, conectarse al robot ni necesitar un WAV.
- `BUMI: audio - comprobar WAV`: valida el archivo de audio, sin abrir conexiones.
- `BUMI: audio - ROBOT - reproducir WAV`: ejecuta el ejemplo de reproducción del SDK.

Las mismas tres opciones aparecen en **Run and Debug** como configuraciones Python.
La voz sintética de BUMI ya fue creada y guardada con autorización del usuario.
Su referencia está en `voz_bumi.json`. El saludo hablado fue recuperado:
`audio/saludo_es.wav` y `audio/saludo_es.mp3` contienen un recorte de seis segundos
para escucharlo. `audio/saludo_es_robot.wav` es la copia PCM16 estéreo de 16000 Hz
que espera el programa. La grabación original de treinta segundos y su archivo
de continuación se conservan en `audio/originales/` del proyecto WSL.

Frase: «Hola, soy BUMI. ¡Feliz Año Nuevo!».

## Archivo de audio

El programa espera `audio/saludo_es_robot.wav`: WAV PCM16, estéreo, 16000 Hz,
con una duración máxima de 30 segundos. Se puede utilizar voz hablada o un saludo
cantado original. La preparación del programa no genera el archivo por sí sola.

Para convertir un WAV propio desde PowerShell, sin sobrescribir un archivo existente:

```powershell
New-Item -ItemType Directory -Force -Path .\audio | Out-Null
ffmpeg -n -i .\mi_saludo.wav -ac 2 -ar 16000 -c:a pcm_s16le .\audio\saludo_es_robot.wav
```

## Comprobar y escuchar sin robot

Desde esta carpeta en PowerShell:

```powershell
python .\reproducir_saludo.py
python .\reproducir_saludo.py --pc
```

También se puede abrir `Escuchar en PC.cmd`. Conserva el volumen configurado en Windows.

## Prueba con el robot

El fabricante documenta MediaController para BUMI EDU. La compatibilidad del modelo
básico sigue pendiente: disponer de la biblioteca compilada en el PC no la confirma.
Verificar primero el modelo, firmware, conexión Ethernet y configuración de red/DDS.

Desde el proyecto abierto en Ubuntu-22.04/WSL:

```bash
cd /home/pmirr/projects/noetix_sdk_bumi
.venv/bin/python tools/audio_es/reproducir_saludo.py --sdk-check
.venv/bin/python tools/audio_es/reproducir_saludo.py --robot
```

El lanzador valida el WAV y ejecuta el ejemplo **ya instalado**
`examples/py/test_media.py external_audio_playback <wav>` desde la raíz del SDK.
Utiliza `config/dds.xml` existente y limita el tiempo de ejecución.

Esta operación transmite audio al altavoz; no instala un programa ni guarda el WAV
dentro del robot. El lanzador no cambia el SDK ni la configuración DDS. El ejemplo
local inspeccionado inicializa MediaController y publica audio; no envía movimientos
ni cambia el volumen o los interruptores de enrutamiento de audio.

Un resultado sin errores solo indica que el ejemplo terminó. No demuestra que el
robot haya recibido el audio. Si no suena, puede faltar soporte de MediaController,
conectividad o habilitación del audio externo. No se prueban cambios de configuración
automáticos. El script del fabricante debe mantenerse revisado si se actualiza el SDK.

## Fuentes

- [Manual oficial: Audio and video Development](https://web.noetixrobotics.com/docs/en/)
- [SDK oficial](https://github.com/Noetix-Robotics/noetix_sdk_bumi)

La prueba con hardware y la persistencia del audio dentro del robot están pendientes.

## Instalación

`install_audio.py` se ejecuta desde WSL y copia el programa y esta guía al SDK.
Agrega tres tareas y tres configuraciones de depuración, conservando las existentes.
Guarda respaldo de `tasks.json` y `launch.json` en `.local-backups/audio-es-<fecha>/`.
Si las tareas ya existen, el instalador se detiene para evitar sobrescribirlas.

## Diagnóstico de audio y prueba del micrófono

Ver [PRUEBAS_MANANA.md](PRUEBAS_MANANA.md) para el orden de pruebas, resultados y
comandos. Se añadieron tareas y configuraciones de depuración para diagnóstico
pasivo, captura de diez segundos, demostración sin robot y pruebas locales.
