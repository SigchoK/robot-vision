# Robot-Vision — Proyecto Integrador (Parte 1)

Vehículo diferencial autónomo guiado exclusivamente por visión monocular (`/camera/image_raw`) en **Ubuntu 22.04**, **ROS 2 Humble**, **Gazebo Fortress** y **OpenCV**.

## Integrantes
* **Kevin Sigcho** — ksigcho@est.ups.edu.ec
* **Adonis Anastacio** — aanastacio@est.ups.edu.ec
* **Viviana Reyes** — vreyesc2@est.ups.edu.ec

Carrera de Computación — Universidad Politécnica Salesiana (Período 2026–2027).

## Diseño de cámara aplicado (Hito 1)
En `ros2_ws/src/rv_description/models/rv_vehiculo/model.sdf`:
* Altura: `0.25 m` (mástil ajustado a `z = 0.150 m`, longitud `0.17 m`)
* Inclinación (*pitch*): `35°` (`0.6109 rad`)
* Campo de visión horizontal (*HFOV*): `78°` (`1.3614 rad`)
* Resolución y tasa: `320 × 240 px` (`rgb8`) a `30 Hz`

## Primer nodo de percepción implementado (Hito 2)
* **Nodo:** `rv_perception/nodo_percepcion` (Gaussiano 5×5, CLAHE, umbralización Otsu acotada, morfología matemática apertura/cierre, estimación de eje en 3 franjas con respaldo monoborde y detección HSV del obstáculo rojo con distancia *pinhole*).
* **Parámetros externos (sin constantes fijas):** `ros2_ws/src/rv_perception/config/percepcion.yaml` (`roi_carril_y: [55, 145]`, `roi_obs_y: [5, 215]`).
* **Tópicos publicados:** `/rv/error_lateral`, `/rv/lineas_visibles`, `/rv/obstaculo` y `/rv/debug_image`.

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

### 3. Ejecutar simulación y nodo de percepción (Hito 2)
**Terminal 1 — Simulación en Gazebo** (cambiar `mundo:=` a `pista_ovalada_luz_baja.sdf` o `pista_ovalada_luz_alta.sdf` para pruebas de iluminación):
```bash
ros2 launch rv_gazebo simulacion.launch.py gui:=true mundo:=pista_ovalada.sdf
```

**Terminal 2 — Nodo de percepción con archivo YAML:**
```bash
source /rv/ros2_ws/install/setup.bash
ros2 run rv_perception nodo_percepcion --ros-args --params-file /rv/ros2_ws/src/rv_perception/config/percepcion.yaml
```

**Terminal 3 — Visualización en vivo (imagen anotada + máscaras Unidad 2):**
```bash
ros2 run rqt_image_view rqt_image_view /rv/debug_image
```