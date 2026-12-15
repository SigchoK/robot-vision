# Robot-Vision — Proyecto Integrador (Parte 1: Hitos 1, 2 y 3)

Vehículo diferencial autónomo guiado exclusivamente por visión monocular (`/camera/image_raw`) en **Ubuntu 22.04**, **ROS 2 Humble**, **Gazebo Fortress** y **OpenCV**.

## Integrantes
- **Kevin Sigcho** — ksigcho@est.ups.edu.ec
- **Adonis Anastacio** — aanastacio@est.ups.edu.ec
- **Viviana Reyes** — vreyesc2@est.ups.edu.ec

Carrera de Computación — Universidad Politécnica Salesiana (Período 2026–2027).

## Arquitectura y evolución por hitos
- **Hito 1 (Diseño de cámara pinhole en `ros2_ws/src/rv_description/models/rv_vehiculo/model.sdf`):** altura `0.25 m` (mástil en `z = 0.150 m`, longitud `0.17 m`), inclinación *pitch* `35°` (`0.6109 rad`), `HFOV = 78°` (`1.3614 rad`), resolución `320 × 240 px` (`rgb8`) a `30 Hz`.
- **Hito 2 (Percepción — `rv_perception/nodo_percepcion`):** Gaussiano `5×5`, CLAHE, umbralización Otsu acotada, morfología matemática (apertura/cierre), estimación de eje en 3 franjas con respaldo monoborde y detección HSV del obstáculo rojo con distancia *pinhole*. Publica `/rv/error_lateral`, `/rv/lineas_visibles`, `/rv/obstaculo` y `/rv/debug_image`.
- **Hito 3 (Control, rebase visual y validación — `rv_control`):**
  - `nodo_control_fsm`: controlador PID discreto con velocidad adaptativa y FSM de 6 estados (`SEGUIMIENTO`, `EVASION`, `AVANCE_REBASE`, `REINCORPORACION`, `RECUPERACION`, `PARADA_SEGURA`) con retorno estrictamente visual (sin temporizadores fijos).
  - `nodo_metricas`: evaluación aislada mediante `/verdad/odometria` y exportación automática de CSV por vuelta y por muestra.
  - `nodo_perturbacion`: inyección de ruido gaussiano ($\sigma = 15$) y pruebas de oclusión de líneas (`RF-11`).
  - **Configuración YAML unificada (Hito 3):** `ros2_ws/src/rv_perception/config/percepcion.yaml` (`roi_carril_y: [85, 145]`, `pesos_franjas: [0.75, 0.20, 0.05]`, `V_min = 20`) y `ros2_ws/src/rv_control/config/control.yaml` (`kp: 1.50`, `ki: 0.02`, `kd: 0.18`, `d_disparo_obs: 0.55`, `offset_rebase: 0.56`, `n_libre_retorno: 4`, `d_holgura_chasis_m: 0.24`).

## Compilación y ejecución (WSL 2 — `RobotVision`)

### 1. Verificar el entorno
```bash
bash /rv/docker/verificar.sh
```
*(Si Gazebo reporta `0 Hz` en WSL 2 por `OGRE2/D3D12`, ejecutar con `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` y agregar ambos `export` a `~/.bashrc`.)*

### 2. Compilar el espacio de trabajo
```bash
cd /rv/ros2_ws
colcon build --symlink-install
source /rv/ros2_ws/install/setup.bash
```

### 3. Ejecución interactiva completa (seguimiento y rebase visual)
Abrir 4 terminales (en cada una ejecutar primero `source /rv/ros2_ws/install/setup.bash`):

**Terminal 1 — Simulación en Gazebo** *(cambiar `mundo:=` a `pista_ovalada_luz_baja.sdf` o `pista_ovalada_luz_alta.sdf` según escenario)*:
```bash
ros2 launch rv_gazebo simulacion.launch.py gui:=false mundo:=pista_ovalada.sdf
```

**Terminal 2 — Nodo de percepción:**
```bash
ros2 run rv_perception nodo_percepcion --ros-args --params-file /rv/ros2_ws/src/rv_perception/config/percepcion.yaml
```

**Terminal 3 — Visualización en vivo (cámara cenital + imagen anotada Unidad 2):**
```bash
ros2 run rqt_image_view rqt_image_view /rv/debug_image &
ros2 run rqt_image_view rqt_image_view --ros-args -r __node:=visor_cenital &
```
*(En la segunda ventana seleccionar `/camara_cenital/image_raw`.)*

**Terminal 4 — Control PID y FSM de rebase visual:**
```bash
ros2 run rv_control nodo_control_fsm --ros-args --params-file /rv/ros2_ws/src/rv_control/config/control.yaml
```

### 4. Reproducción de la batería oficial (40 vueltas + RF-11) y gráficas IEEE
```bash
# Pruebas de oclusión RF-11 (breve 0,6 s y total 3,0 s)
bash /home/rv/robot-vision/scripts/ejecutar_bateria_hito3.sh rf11

# Batería oficial de 10 vueltas por escenario (normal, luz_baja, luz_alta, ruido)
for esc in normal luz_baja luz_alta ruido; do
  bash /home/rv/robot-vision/scripts/ejecutar_bateria_hito3.sh "$esc" 10
done

# Regenerar figuras IEEE en docs/figuras_hito3/
python3 /home/rv/robot-vision/scripts/generar_graficas_hito3.py
```

## Resumen de resultados validados (Hito 3)
- **Error de seguimiento global ($N = 10 \times 4$ escenarios):** `1.89–1.91 cm` (`3.15–3.18 %` del carril, límite $\le 5\%$).
- **Rebases exitosos:** `40/40` (`100 %`), `0` colisiones y `0` salidas de pista.
- **Detección de obstáculo:** `TP = 100 %`, `FP = 0 %`.
- **Desempeño en CPU:** `~29.6 FPS`, latencia media `~16.0 ms`.
- **Oclusión visual (RF-11):** recuperación breve en `0.53 s`; oclusión total en `PARADA_SEGURA` a `2.03 s`.

## Evidencias y enlaces
- **Informe consolidado (PDF/DOCX):** `docs/RobotVision_Hito(1,2,3)_Sigcho_Anastacio_Reyes.pdf`
- **Video demostrativo Hito 1 (Simulacion inicial):** https://youtu.be/4HUqZbwLnZU
- **Video demostrativo Hito 2 (percepción multi-iluminación):** https://youtu.be/pCx8H76y0gY
- **Video demostrativo final Hito 3 (seguimiento y rebase en normal y luz baja):** https://youtu.be/JfV0gsn1tRw