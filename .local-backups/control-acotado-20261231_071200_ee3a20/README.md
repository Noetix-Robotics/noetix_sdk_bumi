# Lanzador de control acotado — BUMI básico

Preparado para P32–P36 del plan de exploración. Funciona con HighController; no utiliza LowController ni MediaController. El modo predeterminado es DEMO: datos sintéticos, sin importar el binding, sin DDS y sin audio real. Todavía no se ha probado con el robot.

## Desde VS Code

En el proyecto WSL `/home/pmirr/projects/noetix_sdk_bumi`, abrir **Terminal → Run Task…** y buscar `BUMI: control`.

1. Ejecutar `BUMI: control - pruebas locales` y cualquier tarea `BUMI: control Pxx - DEMO`.
2. Ejecutar `BUMI: control - comprobar binding sin DDS`. Solo importa y revisa el binding en un proceso aislado; no instancia HighController.
3. Antes de las tareas ROBOT, completar `tools/control_acotado/perfil_robot.json` con los resultados de app/telemetría de esta unidad. La plantilla contiene campos vacíos y declaraciones falsas deliberadamente.
4. Preparar el robot con la app en modo de marcha/reposo `workmode=2`, con soporte de suspensión apropiado según el fabricante, parada manual disponible y sin otros emisores de órdenes. El lanzador no cambia de modo ni habilita motores.
5. Ejecutar **una tarea ROBOT cada vez**. P32–P35 esperan telemetría fresca, reposo y la entrada exacta `ARMAR P32` (o el número correspondiente). Luego requieren `FIN 1`, y P34 también `FIN 2`, cuando el programa lo solicite. Confirmar visualmente la finalización y postura estable antes de escribir FIN.

`CANCELAR` o Ctrl+C abortan la sesión. El proceso intenta enviar consignas neutras y cierra el audio. **Esto no es una parada de emergencia:** una publicación no confirma recepción ni parada física. Ante pérdida de comunicación, bloqueo o comportamiento inesperado, usar el procedimiento manual de parada y el soporte del robot. No repetir automáticamente la prueba.

Las configuraciones nuevas de depuración son solo DEMO. Para control real utilizar las tareas, sin breakpoints: pausar un depurador detiene la vigilancia. Las configuraciones anteriores del proyecto se conservan.

## Las cinco pruebas

| Prueba | Qué hace | Condición específica |
|---|---|---|
| P32 | Dispara una sola vez SWING (opcional SHAKE o CHEER mediante CLI). Después publica DEFAULT con cero. | Gesto observado previamente en app, con duración y evidencia en el perfil. |
| P33 | Dispara una sola reproducción PLAYTEACH del índice introducido. | Índice real identificado en la unidad. No guarda, borra ni adivina acciones. El 1 solo es un ejemplo para DEMO. |
| P34 | SWING, confirmación visual de fin, luego SHAKE y segunda confirmación. Inicia el saludo original en el **PC Windows** junto al primer gesto. | Ambas acciones observadas y reproductor Windows comprobado. Espera el fin del audio antes de permitir pasar al segundo gesto. No promete sincronización precisa ni salida por el altavoz del robot. |
| P35 | Pulso de una sola consigna x o yaw, seguido de DEFAULT cero y confirmación de fin. | Parada observada previamente, límites particulares en el perfil. La tarea propone x=0.02 durante 0.25 s; si excede el perfil, se rechaza. |
| P36 | Inicializa la suscripción y observa durante 10 s, **sin publicar órdenes**. | Registrar firmware y commit del SDK. Para comprobar cesión, terminar primero otra prueba, confirmar reposo y comprobar app; P36 puede iniciarse después para observar una conexión nueva. No reconecta automáticamente ni corta la red durante marcha. |

P32–P35 admiten solo modo inicial 2. Una alarma de batería/motor, actividad del mando, modo inesperado o telemetría obsoleta aborta; no hay maniobra de recuperación automática. Una acción exige haber observado su modo SDK (8/9/10/23 según corresponda), tiempo mínimo registrado, reposo sostenido y FIN del operador. Esas condiciones reducen errores de secuenciación; no son una señal oficial de «acción terminada».

## Perfil de la unidad

**Captura y cálculo automatizados:** usar la tarea `BUMI: reposo - ROBOT capturar y completar perfil`. Recoge 3 s de asentamiento más 45 s de datos, calcula propuestas y permite guardar los dos umbrales y la evidencia con respaldo del perfil. Necesita observación del operador; no completa declaraciones de soporte/parada ni acciones observadas. Ver la [guía paso a paso](GUIA_REPOSO.md). La tarea `BUMI: reposo - DEMO sin modificar perfil` permite ensayar el flujo sin conexión.

Completar el archivo instalado en **WSL**, no la copia de respaldo de OneDrive. No inventar valores para eliminar el bloqueo.

- `firmware`: versión mostrada por tu app/unidad. `sdk_commit`: commit revisado; instalado inicialmente `ae52d67105b02b6203fafb6ae798305c6523bd15`. Si cambia el SDK, revisar la integración antes de actualizar este campo.
- `support_ready`, `manual_stop_ready`, `other_writers_stopped`, `zero_command_reviewed`: declarar true solamente después de preparar esas condiciones para la sesión. Revisarlas cada vez; el archivo no puede comprobar el soporte ni identificar otras computadoras.
- `joint_velocity_quiet_raw`, `angular_velocity_quiet_raw`: umbrales de reposo obtenidos con P30/P31. Guardar en `baseline_evidence` el archivo/fecha y la observación que los justifica. Se comparan valores originales, sin asignar unidades físicas ni interpretar el orden del cuaternión. Si la línea base no es compatible con el rango admitido por el lanzador, revisar el código/esquema antes de usarlo.
- `observed_actions`: diccionario con claves `SWING`, `SHAKE`, `CHEER` o `PLAYTEACH:<índice>`. Cada entrada requiere `seconds` (duración mínima observada, entre 0.1 y 15 s) y `evidence` (registro de la acción y del reposo posterior). Añadir solamente las acciones que se probarán.
- P35 requiere además `walk_stop_observed=true`, `walk_command_cap` y `walk_seconds_cap`, basados en la parada/consignas ya conocidas. Los máximos globales del programa son **0.05 de consigna normalizada y 0.5 s**, un eje por vez, y=0. Son límites de software; no equivalen a m/s, rad/s ni certifican una velocidad física segura. Se aplican también los límites más pequeños del perfil.
- `audio`: intérprete Windows, helper y WAV hablado ya existente. `python.exe` se ejecuta mediante interop WSL. No instala paquetes, cambia volumen ni usa la API de audio del robot. El helper detiene la reproducción si pierde su latido/tubería; esto solo controla el audio del PC.

Para revisar el WAV y el reproductor **sin reproducirlo**, desde PowerShell:

```powershell
python Development/control_acotado/win_audio.py --wav Development/audio_es/audio/saludo_es.wav --check
```

## Uso por terminal WSL

Desde la raíz del SDK, con el entorno de bibliotecas del proyecto:

```bash
.venv/bin/python tools/control_acotado/lanzador_control.py --case P32
.venv/bin/python tools/control_acotado/lanzador_control.py --case P33 --demo --index 1
.venv/bin/python tools/control_acotado/lanzador_control.py --case P34 --demo
.venv/bin/python tools/control_acotado/lanzador_control.py --case P35 --demo --x 0.02 --seconds 0.25
.venv/bin/python tools/control_acotado/lanzador_control.py --case P36 --demo
```

Solo después de completar las condiciones del perfil, se puede sustituir `--demo` por `--robot` en una terminal interactiva. P33 requiere su índice real. Para giro en P35 utilizar `--yaw` en lugar de `--x`, nunca ambos. `--observe-seconds` permite 1–30 s en P36. No se acepta armado por una tubería de entrada.

## Límites y registros

El controlador corre en un proceso separado: una llamada nativa bloqueada no inmoviliza el supervisor. La publicación tiene frecuencia máxima de 50 Hz; la telemetría caduca a los 0.5 s; reposo mínimo 0.6 s; retraso del bucle tras publicar superior a 0.2 s aborta. Una etapa sin final confirmado expira a los 25 s y la sesión a los 90 s. Son límites del proceso, no garantías del tiempo de parada mecánica.

Al terminar o abortar después de publicar, se intenta una cola de DEFAULT cero durante 0.4 s. No se usa START (alterna habilitación), SWITCH, comandos de guardar enseñanza, danzas, caída/levantada ni control de articulaciones. El supervisor puede terminar un trabajador bloqueado; si este no puede publicar, la cola neutra puede no llegar. El bloqueo local impide otras instancias de este lanzador del mismo usuario mientras se inicializa/publica/cierra; no bloquea la app, ejemplos del SDK, otros usuarios o emisores de otra máquina. La telemetría no autentica por sí sola qué robot la originó: comprobar la configuración DDS y la red aislada de la unidad.

Cada ejecución crea una carpeta única en `tools/control_acotado/resultados/`:

- `eventos.jsonl`: estados, muestras, intentos de publicación, retornos y confirmaciones del operador.
- `informe.json`: SIMULADO, CONFIRMADO_POR_OPERADOR, OBSERVACION_COMPLETADA o motivo de error/aborto. Nunca afirma parada física confirmada; esta se registra aparte en el cuaderno de pruebas.
- `sdk_native.log`: salida nativa, solo al inicializar el trabajador real.

Código de salida 0 significa simulación completada, confirmación del operador u observación completada según el informe; 2 indica validación/error de preparación; 3, aborto del supervisor/control. No registrar estas simulaciones como pruebas físicas aprobadas en el CSV del plan. No hay instalación ni ejecución autónoma dentro del robot: este lanzador corre en el computador del SDK.

## Archivos y validación

La copia editable de ejecución está en `tools/control_acotado/` del proyecto WSL. `C:\Users\pmirr\OneDrive\BUMI\Development\control_acotado` conserva los fuentes iniciales y este manual; el helper Windows se usa desde esta última ruta. Los cambios posteriores del perfil WSL no se sobrescriben al reinstalar. El instalador agrega tareas y guarda respaldo previo de la configuración en `.local-backups/`.

`test_control_acotado.py` verifica las transiciones, límites, ausencia de órdenes antes del armado, errores de telemetría, secuencia manual, observación pasiva y terminación de un proceso bloqueado con sustitutos locales. No inicializa DDS ni reproduce sonido. Las tareas existentes de audio del proyecto son anteriores; para esta fase del BUMI básico, usar P34 para audio en PC.

Referencia del fabricante: [documentación oficial Noetix](https://web.noetixrobotics.com/docs/en/). El código y las declaraciones observadas del SDK local son la base de esta integración; falta verificar comportamiento físico en la unidad.
