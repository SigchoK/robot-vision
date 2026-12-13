# Robot-Vision — Proyecto Integrador (Parte 1)

Vehículo diferencial autónomo guiado exclusivamente por visión monocular en **Ubuntu 22.04**, **ROS 2 Humble**, **Gazebo Fortress** y **OpenCV**.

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

## Compilación y ejecución (WSL 2 — `RobotVision`)

### 1. Verificar el entorno
```bash
bash /rv/docker/verificar.sh
```
*(Si Gazebo falla con 0 Hz en WSL 2 por OGRE2/D3D12, ejecutar con `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` y agregar ambos `export` a `~/.bashrc`.)*

### 2. Compilar el espacio de trabajo
```bash
cd /rv/ros2_ws
colcon build --symlink-install
source /rv/ros2_ws/install/setup.bash
```

### 3. Lanzar simulación y visor de cámara
Terminal 1 (simulación con interfaz):
```bash
ros2 launch rv_gazebo simulacion.launch.py gui:=true
```

Terminal 2 (vista de la cámara frontal):
```bash
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```
