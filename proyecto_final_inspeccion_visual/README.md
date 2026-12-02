<div align="center">

# UNIVERSIDAD NACIONAL DE COLOMBIA
### SEDE MANIZALES
**Facultad de Ingeniería y Arquitectura**  
**Departamento de Ingeniería Eléctrica, Electrónica y Computación**

---

# 🤖 Proyecto Final: Robot Móvil Autónomo de Inspección Industrial con Visión Artificial

**Sistema Integrado de Patrullaje Autónomo y Diagnóstico Cromático en Simulación 100 % con TurtleBot3 Waffle, ROS 2 Jazzy, Gazebo Harmonic y OpenCV**

**Asignatura:** Robótica Móvil y ROS 2 (2026-2S)  
**Profesor:** Jaime Arango, PhD  

### 👥 Integrantes del Equipo
* **Joel Américo López Valdez** — [@joelopezva-bit](https://github.com/joelopezva-bit)
* **Cleyson Valerio Yauri Cupara** — [@cyauri-hub](https://github.com/cyauri-hub)

---

![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04_LTS-E95420?style=for-the-badge&logo=ubuntu&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic_(gz--sim8)-FF6F00?style=for-the-badge&logo=gazebo&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-4.x_HSV-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)
![Nav2](https://img.shields.io/badge/Navigation-Nav2_%2B_AMCL-009688?style=for-the-badge)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Estado](https://img.shields.io/badge/Estado-Completado_100%25-2EA44F?style=for-the-badge)

</div>

---

## 📌 1. Descripción General y Máquina de Estados (`FSM`)

Este proyecto implementa una arquitectura robótica autónoma orientada a la **inspección industrial preventiva** sin intervención humana. A diferencia de los esquemas tradicionales de patrullaje continuo (*patrullaje ciego*), el sistema desarrollado sobre el robot **TurtleBot3 Waffle** coordina navegación autónoma y percepción artificial mediante una **máquina de estados finitos (`FSM`)**:

1. **`INIT`:** Despliegue automático de placas de inspección sin colisión física en el escenario (`AZUL` en Estación **P1** y `ROJA` en Estación **P2**), inicialización de pose global en AMCL y verificación del flujo de video en `/camera/image_raw`.
2. **`NAVIGATING`:** Planificación global y evasión dinámica de obstáculos mediante **Nav2** (`NavFn` + `DWBLocalPlanner`) con control de orientación angular (`yaw`) para alinear la cámara frontal perpendicularmente frente a cada objetivo.
3. **`STABILIZING`:** Detención total de motores durante $2.0\text{ s}$ al alcanzar las tolerancias espaciales, eliminando el desenfoque por movimiento (*motion blur*).
4. **`CAPTURING`:** Adquisición sincronizada de una ráfaga de **5 fotogramas consecutivos** redimensionados a $640 \times 480\text{ px}$.
5. **`ANALYZING`:** Segmentación cromática en espacio **HSV** sobre una Región de Interés (`ROI`) central, filtrado morfológico (`cv2.morphologyEx`) y **votación mayoritaria temporal ($\ge 3/5$ votos)**:
   * **Marcador Azul (`H: 100–130`) $\rightarrow$ `ESTADO: NORMAL`**
   * **Marcador Rojo (`H: 0–10` $\cup$ `170–180`) $\rightarrow$ `ESTADO: ALERTA`**
6. **`SAVING`:** Almacenamiento automático de evidencias visuales anotadas (`_raw.png`, `_vista_original.png`, `_mascara_hsv.png`) y exportación estructurada en formato **CSV** (`reporte_M_*.csv`).

---

## 🔗 2. Arquitectura de Comunicaciones ROS 2 (Publicadores, Suscriptores y Tópicos)

### Diagrama de Flujo de Datos del Sistema

```text
┌──────────────────────────────────────────────────────────────────────────────────────────┐
│                                SIMULADOR GAZEBO HARMONIC                                 │
│  [Sensor Cámara RGB]         [Sensor LiDAR 360°]         [Odometría & Reloj Simulado]    │
└──────────┬────────────────────────────┬────────────────────────────────┬─────────────────┘
           │ (gz.msgs.Image)            │ (gz.msgs.LaserScan)            │ (gz.msgs.Clock/Odom)
           ▼                            ▼                                ▼
┌──────────────────────────────────────────────────────────────────────────────────────────┐
│                       PUENTE MIDDLEWARE (ros_gz_bridge / ros_gz_image)                   │
└──────────┬────────────────────────────┬────────────────────────────────┬─────────────────┘
           │                            │                                │
           ▼                            ▼                                ▼
   /camera/image_raw                  /scan                       /odom, /tf, /clock
  (sensor_msgs/Image)        (sensor_msgs/LaserScan)           (nav_msgs/Odometry, TF2)
           │                            │                                │
           │                            └──────────────┬─────────────────┘
           │                                           ▼
           │                          ┌──────────────────────────────────┐
           │                          │       STACK NAV2 + AMCL          │
           │                          │  • /initialpose (Pose inicial)   │
           │                          │  • /amcl_pose (Localización)     │
           │                          │  • /navigate_to_pose (Acción)    │
           │                          └────────────────┬─────────────────┘
           │                                           │
           ▼                                           ▼
┌────────────────────────────────────┐    ┌────────────────────────────────────────────────┐
│   NODO DE VISIÓN (vision_node)     │    │  NODO MAESTRO (mision_integrada / demo_en_vivo)│
│  • Suscriptor: /camera/image_raw   │    │  • Suscriptor: /camera/image_raw               │
│  • Salida: Ventanas OpenCV + Logs  │    │  • Cliente Acción: /navigate_to_pose           │
│    (ALERTA Roja / NORMAL Azul)     │    │  • Salida: OpenCV + Evidencias PNG + CSV       │
└────────────────────────────────────┘    └────────────────────────┬───────────────────────┘
                                                                   │ /cmd_vel (Twist)
                                                                   ▼
                                                      [Motores Diferenciales Waffle]
```

### Tabla Detallada de Publicadores, Suscriptores, Tópicos y Datos Transmitidos

| Tópico / Acción ROS 2 | Tipo de Mensaje | Nodo Publicador / Servidor | Nodo Suscriptor / Cliente | Información Transmitida y Qué Muestra |
| :--- | :--- | :--- | :--- | :--- |
| **`/camera/image_raw`** | `sensor_msgs/msg/Image` | `ros_gz_bridge` / `ros_gz_image` (desde Gazebo) | `vision_inspector`, `mision_integrada`, `demo_en_vivo`, `rqt_image_view` | Flujo de video RGB crudo ($640\times480$ / $1920\times1080$, codificación `rgb8`/`bgr8`). Muestra la vista frontal del robot en tiempo real para segmentar placas rojas y azules. |
| **`/scan`** | `sensor_msgs/msg/LaserScan` | `ros_gz_bridge` (LiDAR LDS-02 simulado) | `amcl`, `local_costmap`, `global_costmap`, `rviz2` | Nube de distancias láser en $360^\circ$ (`ranges[]`, ángulos min/max). Muestra el contorno de paredes y obstáculos en RViz2 para localización y evasión. |
| **`/odom`** | `nav_msgs/msg/Odometry` | `ros_gz_bridge` (controlador diferencial) | `amcl`, `controller_server`, `bt_navigator` | Estimación cinemática de posición $(x, y)$, orientación cuaternión $(z, w)$ y velocidades lineal/angular $(v_x, \omega_z)$ del chasis. |
| **`/tf` y `/tf_static`** | `tf2_msgs/msg/TFMessage` | `robot_state_publisher`, `amcl`, `ros_gz_bridge` | `nav2`, `rviz2`, `BasicNavigator` | Árbol dinámico de transformaciones espaciales (`map` $\rightarrow$ `odom` $\rightarrow$ `base_footprint` $\rightarrow$ `base_scan` / `camera_link`). |
| **`/initialpose`** | `geometry_msgs/msg/PoseWithCovarianceStamped` | `mision_integrada`, `demo_en_vivo`, `patrulla_nav2` (o RViz2) | `amcl` | Publica la pose inicial exacta del robot $(-2.0, -0.5, 0^\circ)$ con matriz de covarianza para inicializar el filtro de partículas AMCL sin intervención manual. |
| **`/amcl_pose`** | `geometry_msgs/msg/PoseWithCovarianceStamped` | `amcl` | `rviz2`, `bt_navigator` | Pose estimada corregida en el mapa global junto con la elipse de incertidumbre; se visualiza en RViz2 como la flecha de localización sobre el mapa. |
| **`/navigate_to_pose`** *(Acción)* | `nav2_msgs/action/NavigateToPose` | **Servidor:** `bt_navigator` (Nav2) | **Cliente:** `BasicNavigator` (`mision_integrada`, `demo_en_vivo`, `patrulla_nav2`) | **Goal:** envía coordenada destino $(x, y, \text{yaw})$.<br>**Feedback:** publica continuamente `distance_remaining` (metros restantes) mostrado en consola.<br>**Result:** devuelve `SUCCEEDED` o `FAILED`. |
| **`/cmd_vel`** | `geometry_msgs/msg/Twist` | `controller_server` (DWB Local Planner) | `ros_gz_bridge` (actuadores de ruedas en Gazebo) | Comandos de velocidad lineal `linear.x` (hasta $0.65\text{ m/s}$) y velocidad angular `angular.z` ($1.90\text{ rad/s}$) que mueven al TurtleBot3 Waffle. |
| **`/clock`** | `rosgraph_msgs/msg/Clock` | `ros_gz_bridge` (Gazebo Harmonic) | Todos los nodos (`use_sim_time:=True`) | Tiempo de simulación sincronizado en segundos y nanosegundos para mantener coherencia temporal entre el LiDAR, AMCL y Nav2. |

### Telemetría Mostrada por Consola y Salidas Gráficas en Ejecución

* **En Terminal 3 (`mision_integrada` / `demo_en_vivo`):** Imprime en tiempo real el ciclo de estados (`[INIT]`, `[NAVIGATING] Distancia restante`, `[STABILIZING]`, `[CAPTURING]`, votación `Frame 1/5` a `5/5`, `[DIAGNÓSTICO] ESTADO: NORMAL / ALERTA` y ruta del archivo CSV exportado).
* **En Ventanas OpenCV (`Vista Original` y `Mascara HSV`):** Muestra la imagen capturada con el recuadro amarillo de la Región de Interés (`ROI`), el contorno delimitador del marcador detectado, el banner superior con el diagnóstico y la máscara binaria filtrada en blanco y negro.
* **En RViz2:** Muestra el mapa estático `.yaml`, los mapas de costos local y global (*costmaps*), la trayectoria global verde planificada por Nav2 y los rayos rojos del LiDAR.

---

## 📂 3. Estructura Jerárquica del Proyecto

```text
proyecto_final_inspeccion_visual/
├── README.md                                          # Documentación principal, arquitectura ROS 2 y comandos
├── paquetes_ros2/                                     # Paquetes ROS 2 listos para copiar en src/ y compilar
│   ├── worlds/
│   │   └── inspection_world.sdf                       # Escenario Gazebo Harmonic con cámara monocular (Fase 1)
│   ├── inspection_vision/                             # Paquete ROS 2 de visión básica en tiempo real (Fase 2)
│   │   ├── package.xml
│   │   ├── setup.py
│   │   ├── setup.cfg
│   │   ├── resource/inspection_vision
│   │   └── inspection_vision/
│   │       ├── __init__.py
│   │       └── vision_inspector.py                    # Detector HSV dual: Rojo (ALERTA) y Azul (NORMAL)
│   └── inspection_mission/                        # Paquete ROS 2 de navegación Nav2 e inspección integrada (Fases 3 y 4)
│       ├── package.xml
│       ├── setup.py
│       ├── setup.cfg
│       ├── resource/inspection_mission
│       ├── config/
│       │   └── waffle_rapido.yaml                     # Perfil calibrado de velocidades, costmaps y tolerancias Nav2
│       └── inspection_mission/
│           ├── __init__.py
│           ├── patrulla_nav2.py                       # Navegación autónoma por waypoints (Fase 3)
│           ├── mision_integrada.py                    # Misión completa P1 (Azul) + P2 (Rojo) + CSV (Fase 4)
│           └── demo_en_vivo.py                        # Ejecutable optimizado para demostración en vivo (Estación P1)
├── fase_1_entorno_simulacion/
│   ├── documentacion/
│   │   └── Informe_Fase_1.pdf                         # Memoria técnica Fase 1
│   └── archivos/
│       └── inspection_world.sdf                       # Definición XML/SDF del mundo y sensor de cámara
├── fase_2_vision_artificial_opencv/
│   ├── documentacion/
│   │   └── Informe_Fase_2.pdf                         # Memoria técnica Fase 2
│   └── codigo/
│       └── vision_inspector.py                        # Nodo ROS 2 suscriptor y detector HSV (Rojo + Azul)
├── fase_3_navegacion_autonoma_nav2/
│   ├── documentacion/
│   │   └── Informe_Fase_3.pdf                         # Memoria técnica Fase 3
│   └── codigo/
│       ├── patrulla_nav2.py                           # Controlador de navegación autónoma con BasicNavigator
│       └── waffle_rapido.yaml                         # Configuración YAML de Nav2 y AMCL
├── fase_4_integracion_validacion/
│   ├── documentacion/
│   │   └── Informe_Fase_4.pdf                         # Memoria técnica Fase 4 y análisis de escalabilidad
│   ├── codigo/
│   │   ├── mision_integrada.py                        # Nodo maestro de misión completa (2 estaciones)
│   │   └── demo_en_vivo.py                            # Nodo de demostración rápida en vivo (1 estación)
│   └── evidencias/
│       ├── imagenes/                                  # Capturas originales, anotadas, máscaras HSV y benchmark RTF
│       └── reportes_csv/                              # Registros de auditoría generados automáticamente (.csv)
└── sustentacion_final/
    └── Presentacion_Final_Sustentacion.pdf            # Diapositivas de exposición final (PDF)
```

---

## 📑 4. Documentación Técnica, Código y Videos por Fase

| Fase / Etapa | Alcance Técnico | Informe Técnico / PPT (PDF) | Archivos / Código Fuente | Demostración Audiovisual |
| :--- | :--- | :---: | :---: | :---: |
| **Fase 1: Entorno y Simulación** | Construcción de escenario en Gazebo Harmonic (`gz-sim8`), sensor de cámara $640\times480$ y puente `ros_gz_image`. | [📄 Ver Informe Fase 1](fase_1_entorno_simulacion/documentacion/Informe_Fase_1.pdf) | [`inspection_world.sdf`](fase_1_entorno_simulacion/archivos/inspection_world.sdf) | [▶️ Ver Video Fase 1](https://youtu.be/r0pVfyS8YG0) |
| **Fase 2: Visión Artificial OpenCV** | Conversión `cv_bridge` a BGR8, segmentación cromática dual en espacio HSV para detección de **Rojo (`ALERTA`)** y **Azul (`NORMAL`)**. | [📄 Ver Informe Fase 2](fase_2_vision_artificial_opencv/documentacion/Informe_Fase_2.pdf) | [`vision_inspector.py`](fase_2_vision_artificial_opencv/codigo/vision_inspector.py) | [▶️ Ver Video Fase 2](https://youtu.be/O9CuSHWlCKg) |
| **Fase 3: Navegación Autónoma Nav2** | Localización probabilística AMCL, ajuste de *costmaps* y patrullaje multi-waypoint con `BasicNavigator`. | [📄 Ver Informe Fase 3](fase_3_navegacion_autonoma_nav2/documentacion/Informe_Fase_3.pdf) | [`patrulla_nav2.py`](fase_3_navegacion_autonoma_nav2/codigo/patrulla_nav2.py)<br>[`waffle_rapido.yaml`](fase_3_navegacion_autonoma_nav2/codigo/waffle_rapido.yaml) | [▶️ Ver Video Fase 3](https://www.youtube.com/watch?v=wRlFjcFXRvI) |
| **Fase 4: Integración y Validación** | Máquina de estados completa (`P1` Azul $\rightarrow$ `NORMAL`, `P2` Rojo $\rightarrow$ `ALERTA`), votación 5 frames, CSV y prueba de escalabilidad. | [📄 Ver Informe Fase 4](fase_4_integracion_validacion/documentacion/Informe_Fase_4.pdf) | [`mision_integrada.py`](fase_4_integracion_validacion/codigo/mision_integrada.py)<br>[`demo_en_vivo.py`](fase_4_integracion_validacion/codigo/demo_en_vivo.py) | [▶️ Ver Video Fase 4](https://youtu.be/Xzwhzt9_sic) |
| **Sustentación Final** | Presentación ejecutiva consolidada y demostración en vivo de la Estación **P1**. | [📊 Ver Presentación Final (PDF)](sustentacion_final/Presentacion_Final_Sustentacion.pdf) | [📁 Evidencias CSV/PNG](fase_4_integracion_validacion/evidencias/) | 🎤 *Sustentación en vivo (Estación P1)* |

---

## 🛠️ 5. Requisitos del Sistema e Instalación de Librerías

### Entorno de Ejecución
* **Sistema Anfitrión:** Windows 11 (64 bits) | Intel Core i5-11400H | 16 GB RAM | NVIDIA RTX Serie 30
* **Virtualización:** Oracle VM VirtualBox 7.x (Ubuntu 24.04 LTS, 8 GB RAM, 4 vCPUs, Aceleración 3D habilitada)
* **Middleware:** ROS 2 Jazzy Jalisco + Gazebo Harmonic (`gz-sim8`) + Python 3.12

### Instalación Completa de Dependencias (Fases 1 a 4)

Ejecutar en una terminal de Ubuntu 24.04 para instalar todos los paquetes de simulación, puente ROS-Gazebo, visión artificial y navegación autónoma utilizados en el proyecto:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros-gz-image \
  ros-jazzy-cv-bridge \
  ros-jazzy-image-transport \
  ros-jazzy-rqt-image-view \
  python3-opencv \
  python3-numpy \
  ros-jazzy-turtlebot3 \
  ros-jazzy-turtlebot3-msgs \
  ros-jazzy-turtlebot3-simulations \
  ros-jazzy-turtlebot3-gazebo \
  ros-jazzy-turtlebot3-navigation2 \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander \
  ros-jazzy-tf-transformations
```

Verificación rápida de OpenCV y NumPy en Python 3:

```bash
python3 -c "import cv2, numpy; print('OpenCV:', cv2.__version__, '| NumPy:', numpy.__version__)"
```

---

## ⚙️ 6. Instalación y Compilación del Workspace ROS 2

Para desplegar los paquetes desde cero en una máquina limpia:

```bash
# 1. Crear el espacio de trabajo
mkdir -p ~/robot_inspeccion_ws/src

# 2. Clonar este repositorio y copiar los paquetes fuente a src/
cd ~
git clone [https://github.com/joelopezva-bit/Robotica-UNAL-Manizales.git](https://github.com/joelopezva-bit/Robotica-UNAL-Manizales.git)
cp -r ~/Robotica-UNAL-Manizales/proyecto_final_inspeccion_visual/paquetes_ros2/* ~/robot_inspeccion_ws/src/

# 3. Compilar ambos paquetes con colcon
cd ~/robot_inspeccion_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

# 4. Cargar el entorno y verificar los ejecutables registrados
source install/setup.bash
ros2 pkg executables inspection_vision
ros2 pkg executables inspection_mission
```

Los ejecutables disponibles deben ser:
* `inspection_vision vision_node`
* `inspection_mission patrulla_nav2`
* `inspection_mission mision_integrada`
* `inspection_mission demo_en_vivo`

---

## 🚀 7. Guía de Ejecución por Terminales

### ⚡ A. Demostración en Vivo (Sustentación Acotada — Estación P1 en ~3 min)

Ejecuta la misión autónoma hacia la **Estación P1** (`-0.55, -0.55, 45°`), detecta la placa **AZUL**, abre las ventanas de OpenCV (`Vista Original` y `Mascara HSV`) durante 6 segundos y guarda el reporte en `~/robot_inspeccion_ws/resultados/demo_vivo/`.

* **Terminal 1 — Simulador Físico Gazebo Harmonic:**
```bash
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

* **Terminal 2 — Navegación Autónoma Nav2, AMCL y RViz2:**
```bash
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=/opt/ros/jazzy/share/turtlebot3_navigation2/map/map.yaml params_file:=$HOME/robot_inspeccion_ws/src/inspection_mission/config/waffle_rapido.yaml
```

* **Terminal 3 — Nodo de Demostración en Vivo (`demo_en_vivo`):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_inspeccion_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle
export LIBGL_ALWAYS_SOFTWARE=1
ros2 run inspection_mission demo_en_vivo
```

---

### 🏭 B. Misión Integrada Completa (Fase 4 — Estaciones P1 y P2 + Reporte CSV)

Ejecuta el recorrido completo: **Estación P1** (placa **AZUL** $\rightarrow$ `ESTADO: NORMAL`) y **Estación P2** (placa **ROJA** $\rightarrow$ `ESTADO: ALERTA`), guardando todas las evidencias en `~/robot_inspeccion_ws/resultados/`.

* **Terminal 1 — Gazebo Harmonic:**
```bash
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

* **Terminal 2 — Nav2 + AMCL + RViz2:**
```bash
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=/opt/ros/jazzy/share/turtlebot3_navigation2/map/map.yaml params_file:=$HOME/robot_inspeccion_ws/src/inspection_mission/config/waffle_rapido.yaml
```

* **Terminal 3 — Misión Integrada (`mision_integrada`):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_inspeccion_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle
export LIBGL_ALWAYS_SOFTWARE=1
ros2 run inspection_mission mision_integrada
```

* **Inspección rápida de resultados generados:**
```bash
xdg-open ~/robot_inspeccion_ws/resultados/imagenes/
cat ~/robot_inspeccion_ws/resultados/reporte_M_*.csv
```

---

### 🧩 C. Ejecución Modular — Fase 1 (Entorno Gazebo Harmonic y Cámara Estática)

* **Terminal 1 (Mundo Gazebo):**
```bash
source /opt/ros/jazzy/setup.bash
gz sim ~/robot_inspeccion_ws/src/worlds/inspection_world.sdf
```

* **Terminal 2 (Puente ROS-GZ):**
```bash
source /opt/ros/jazzy/setup.bash
ros2 run ros_gz_image image_bridge /camera/image_raw
```

* **Terminal 3 (Visualizador de imágenes):**
```bash
source /opt/ros/jazzy/setup.bash
ros2 run rqt_image_view rqt_image_view
```

---

### 🧩 D. Ejecución Modular — Fase 2 (Nodo de Visión Artificial OpenCV: Rojo y Azul)

* **Terminal 1 (Mundo Gazebo):**
```bash
source /opt/ros/jazzy/setup.bash
gz sim ~/robot_inspeccion_ws/src/worlds/inspection_world.sdf
```

* **Terminal 2 (Puente ROS-GZ):**
```bash
source /opt/ros/jazzy/setup.bash
ros2 run ros_gz_image image_bridge /camera/image_raw
```

* **Terminal 3 (Nodo detector HSV Rojo/Azul):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_inspeccion_ws/install/setup.bash
ros2 run inspection_vision vision_node
```

---

### 🧩 E. Ejecución Modular — Fase 3 (Patrullaje Autónomo Multi-Waypoint con Nav2)

* **Terminal 1 (Gazebo Harmonic):**
```bash
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

* **Terminal 2 (Nav2 + AMCL):**
```bash
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=/opt/ros/jazzy/share/turtlebot3_navigation2/map/map.yaml params_file:=$HOME/robot_inspeccion_ws/src/inspection_mission/config/waffle_rapido.yaml
```

* **Terminal 3 (Nodo de patrullaje):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_inspeccion_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 run inspection_mission patrulla_nav2
```

---

## 📊 8. Resultados Experimentales y Criterio de Escalabilidad

| Estación | Pose Objetivo `(x, y, yaw)` | Marcador | Cobertura ROI | Votación | Diagnóstico Final | Estado |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **P1** | `(-0.55, -0.55, 45.0°)` | Placa Azul | `56.1 %` | `5 / 5` | **`NORMAL`** | `REACHED` |
| **P2** | `(-1.55, +0.55, 50.7°)` | Placa Roja | `> 45.0 %` | `5 / 5` | **`ALERTA`** | `REACHED` |

### Evaluación de Escalabilidad (Benchmark Computacional)
Durante la validación experimental se migró un entorno industrial complejo (`worlds/factory`, compuesto por 48 modelos 3D de bandas transportadoras y estanterías) desde Gazebo Classic hacia Gazebo Harmonic. El perfilamiento en máquina virtual evidenció una caída del **Real-Time Factor (`RTF`) al `3.20 %`** ($1\text{ s}$ simulado $\approx 31.25\text{ s}$ reales) debido al renderizado Ogre2 por software, además de carecer de mapa 2D preconstruido (`.yaml`/`.pgm`). Con criterio de ingeniería robótica, se seleccionó `turtlebot3_world` como entorno operativo definitivo, garantizando estabilidad temporal en AMCL/Nav2, cero *timeouts* en tiempo real y reproducibilidad total durante la sustentación.
