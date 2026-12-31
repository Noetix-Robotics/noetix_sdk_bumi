# Captura automática y umbrales de reposo

La herramienta recoge telemetría por HighController en solo lectura, calcula propuestas y puede completar el perfil activo de WSL. No envía consignas, habilitación, cambios de modo ni latidos de control. No reproduce audio.

## Para usarla en VS Code

1. Sin robot, ejecutar **Terminal → Run Task → BUMI: reposo - DEMO sin modificar perfil**. Termina con reloj virtual, guarda datos SIMULADOS y nunca modifica el perfil.
2. Con la unidad preparada, conectar el SDK como para el lector de telemetría. Mantener el robot en reposo en el modo **2** que espera el lanzador. La herramienta no cambia de modo. No ejecutar acciones desde app ni otros programas durante la captura. El bloqueo local impide simultáneamente otro lanzador de este mismo usuario, pero no bloquea la app ni otras máquinas.
3. Ejecutar **BUMI: reposo - ROBOT capturar y completar perfil**. Si falta firmware, pedirá la versión que lees en la app. No puede obtenerla automáticamente de esta API. Si ya está en el perfil, la conserva; `--firmware` permite indicar una versión explícita.
4. Escribir **CAPTURAR REPOSO**. Observar el robot durante toda la captura: por defecto, **3 s de asentamiento + 45 s útiles**. Ctrl+C cancela y no aplica cambios al perfil.
5. Revisar los dos umbrales propuestos y el informe. Si la captura fue aceptada y observaste reposo durante todo el intervalo, escribir **GUARDAR REPOSO**. Cualquier otra respuesta conserva el perfil y deja la propuesta para revisión.

No confirmes el guardado si hubo movimiento aunque el análisis lo acepte. La telemetría y las estadísticas no prueban por sí solas inmovilidad física. Esta confirmación es parte de la medición, no una declaración automática del programa. Los umbrales describen el ruido observado en esta postura y sesión; no certifican seguridad física ni son universales para todas las posturas.

## Qué completa

| Campo | Tratamiento |
|---|---|
| `joint_velocity_quiet_raw` | Propuesta calculada con los máximos absolutos de velocidad entre los 21 motores. |
| `angular_velocity_quiet_raw` | Propuesta calculada con el máximo absoluto entre los tres componentes de velocidad angular. |
| `baseline_evidence` | Ruta al informe de la captura real, identificado como ROBOT. |
| `firmware` | Se conserva o se incorpora la versión indicada explícitamente por el operador. No se detecta mediante SDK. |

El resto se conserva, incluidos campos personales añadidos al JSON. No cambia `sdk_commit`, `support_ready`, `manual_stop_ready`, `other_writers_stopped`, `zero_command_reviewed`, `observed_actions` ni parámetros de marcha. Completar los umbrales **no habilita por sí solo P32**: siguen pendientes el gesto observado y las condiciones de preparación.

Antes de guardar crea un respaldo `perfil_robot.antes_reposo_<id>.json` junto al perfil y lo reemplaza de forma atómica. Si detecta que editaste el perfil durante la captura, no lo sobrescribe. Solo puede aplicar resultados de una captura ROBOT de la ejecución actual, con análisis aceptado y confirmación final; DEMO no admite `--apply-profile`.

## Cómo calcula y cuándo rechaza

Usa valores originales del SDK, sin asignar unidades físicas a velocidad/posición. Registra la última muestra nueva a una frecuencia máxima aproximada de 50 Hz; no es un volcado de todos los mensajes nativos. El informe incluye frecuencia efectiva, huecos y saltos de secuencia.

- Exige al menos 30 s útiles, 300 muestras y continuidad: ningún hueco mayor de 0.25 s en las muestras analizadas. Una pérdida de muestras nuevas de 0.5 s interrumpe la captura; espera como máximo 15 s al inicio. Inicialización y lectura se ejecutan en un proceso aislado para poder cerrar una llamada nativa bloqueada.
- Exige modo 2, 21 motores con IDs consistentes, IMU válida, datos finitos, ausencia de alarmas/errores y mando sin actividad. Un fallo durante asentamiento también cancela, aunque ese tramo se excluya del cálculo estadístico.
- Con los primeros dos tercios calcula cada umbral como **1.25 × el máximo absoluto observado**, con mínimo numérico `1e-6`. El mínimo evita un umbral exactamente cero; no representa una resolución física garantizada.
- Valida el último tercio por separado. Si supera la propuesta, rechaza la captura; no vuelve a entrenar ni amplía el umbral para absorber ese tramo.
- Rechaza picos aislados cuando el máximo excede `max(3 × percentil 95, 1e-5)`, y propuestas superiores al máximo raw `1.0` admitido por el perfil actual. Son criterios iniciales del software, no límites certificados por Noetix.
- Busca deriva de posiciones de cada motor y orientación relativa: compara el cambio de mediana entre primer y último cuarto con el ruido del primer cuarto. Rechaza cambios superiores a `max(2 × rango p05–p95 inicial, 1e-5)`. La orientación usa distancia entre cuaterniones normalizados, insensible al signo, sin asignar un orden wxyz/xyzw. La regla puede rechazar una sesión estable con cambios de postura; no debe relajarse para conseguir una aprobación.

Un movimiento sostenido u oscilatorio podría parecer estadísticamente estable; por eso se requiere observación humana. Si hay rechazo, conservar el informe, revisar qué pasó y repetir una captura nueva cuando corresponda. No usar los máximos de una captura rechazada como umbrales del perfil.

## Archivos y terminal

Cada ejecución crea `tools/control_acotado/resultados_reposo/<fecha_id>/` con:

- `sesion.json`: identificación inicial, firmware, commit y hash del XML DDS en modo ROBOT.
- `telemetria.jsonl`: muestras con tiempo relativo y secuencia, incluido el asentamiento. Si se cancela, queda el registro parcial.
- `informe_reposo.json`: resultado, estadísticas, razones de rechazo y estado de aplicación al perfil.
- `umbrales_propuestos.json`: solo si el análisis fue aceptado; DEMO lleva marca SIMULADO.
- `perfil_propuesto.json`: solo para propuestas aceptadas de ROBOT; el activo se conserva hasta guardar.
- `sdk_native.log`: salida nativa durante captura ROBOT.

Desde la raíz del SDK, con su entorno de bibliotecas:

```bash
# Simulación predeterminada, sin modificar perfil:
.venv/bin/python tools/control_acotado/calibrar_reposo.py

# Captura real y propuesta, sin ofrecer aplicar al perfil:
.venv/bin/python tools/control_acotado/calibrar_reposo.py --robot

# Captura real con opción de guardar tras revisión:
.venv/bin/python tools/control_acotado/calibrar_reposo.py --robot --apply-profile

# Ejecutar pruebas offline:
.venv/bin/python tools/control_acotado/test_reposo.py
```

`--seconds` admite 30–120 s útiles; `--settle-seconds`, 0–15 s. `--profile`, `--output-dir`, `--sdk-root` y `--dds-config` permiten indicar rutas. ROBOT requiere terminal interactiva y commit coincidente con el perfil. Código de salida 0: propuesta calculada (consultar el informe para saber si fue aplicada); 2: error o cancelación; 3: análisis rechazado. No se actualiza el CSV de pruebas físicas automáticamente.

La herramienta se probó con datos sintéticos y un binding sustituido, sin DDS real ni conexión al robot. La comprobación con tu BUMI sigue pendiente.
