# Guía Técnica de Replicación y Despliegue: AMR con SLAM (`slam_toolbox`) + Nav2

Esta guía documenta la arquitectura verificada del robot móvil autónomo (**AMR**) diferencial en **ROS 2 Jazzy Jalisco** y **Gazebo Harmonic**, junto con el procedimiento paso a paso para replicar la simulación con mapeo SLAM y navegación autónoma desde cero en otra PC, así como las consideraciones técnicas para desplegarlo en un robot físico con **Raspberry Pi**.

> **Estado de verificación:** Todos los archivos de configuración, lanzadores, tópicos puenteados y el árbol TF descritos en este documento fueron compilados con `colcon build --symlink-install` y validados en ejecución en vivo sobre **Ubuntu 24.04.5 LTS + ROS 2 Jazzy + Gazebo Harmonic**.

---

## Tabla de Contenidos

1. [Parte 1: Resumen Técnico de Arquitectura](#parte-1-resumen-técnico-de-arquitectura)
   - [1.1 Estructura del Workspace (`~/amr_ws`)](#11-estructura-del-workspace-amr_ws)
   - [1.2 Especificaciones del Robot (`robot.urdf.xacro`)](#12-especificaciones-del-robot-roboturdfxacro)
   - [1.3 Paquetes, Nodos ROS 2 y Secuencia de Arranque](#13-paquetes-nodos-ros-2-y-secuencia-de-arranque)
   - [1.4 Tópicos Puenteados (`ros_gz_bridge`)](#14-tópicos-puenteados-ros_gz_bridge)
   - [1.5 Árbol de Transformaciones TF2 Verificado](#15-árbol-de-transformaciones-tf2-verificado)
   - [1.6 Configuración de SLAM, Nav2 y RViz2](#16-configuración-de-slam-nav2-y-rviz2)
   - [1.7 Mundos Gazebo y Mapas Disponibles](#17-mundos-gazebo-y-mapas-disponibles)
2. [Parte 2: Guía Paso a Paso de Replicación desde Cero (Ubuntu 24.04 + ROS 2 Jazzy)](#parte-2-guía-paso-a-paso-de-replicación-desde-cero-ubuntu-2404--ros-2-jazzy)
   - [2.1 Requisitos Previos e Instalación de ROS 2 Jazzy](#21-requisitos-previos-e-instalación-de-ros-2-jazzy)
   - [2.2 Instalación de Paquetes del Proyecto](#22-instalación-de-paquetes-del-proyecto)
   - [2.3 Clonado del Repositorio y Compilación](#23-clonado-del-repositorio-y-compilación)
   - [2.4 Lanzamiento de Simulación + SLAM + Nav2 + RViz2](#24-lanzamiento-de-simulación--slam--nav2--rviz2)
   - [2.5 Teleoperación y Exploración Manual](#25-teleoperación-y-exploración-manual)
   - [2.6 Navegación Autónoma con `Nav2 Goal` en RViz2](#26-navegación-autónoma-con-nav2-goal-en-rviz2)
   - [2.7 Guardado del Mapa Generado](#27-guardado-del-mapa-generado)
   - [2.8 Comandos de Diagnóstico y Verificación Rápida](#28-comandos-de-diagnóstico-y-verificación-rápida)
3. [Parte 3: Despliegue en Raspberry Pi (Robot Real vs. Simulación Remota)](#parte-3-despliegue-en-raspberry-pi-robot-real-vs-simulación-remota)
   - [3.1 Arquitectura Distribuida (Raspberry Pi + PC Estación Base)](#31-arquitectura-distribuida-raspberry-pi--pc-estación-base)
   - [3.2 Instalación Ligera en Raspberry Pi (Ubuntu 24.04 ARM64)](#32-instalación-ligera-en-raspberry-pi-ubuntu-2404-arm64)
   - [3.3 Adaptación al Hardware Real (`use_sim_time: false` y Drivers)](#33-adaptación-al-hardware-real-use_sim_time-false-y-drivers)
   - [3.4 Comunicación en Red (DDS, `ROS_DOMAIN_ID` y RViz2 Remoto)](#34-comunicación-en-red-dds-ros_domain_id-y-rviz2-remoto)
   - [3.5 Optimización de Nav2 y SLAM para CPU de Raspberry Pi](#35-optimización-de-nav2-y-slam-para-cpu-de-raspberry-pi)

---

## Parte 1: Resumen Técnico de Arquitectura

### 1.1 Estructura del Workspace (`~/amr_ws`)

El repositorio Git (`https://github.com/etronic85/amr_robot.git`) se clona dentro de `~/amr_ws/src/amr_robot` y contiene un subnivel `src/amr_robot/` donde residen los paquetes ROS 2. Esta estructura anidada es importante al navegar rutas o ejecutar scripts:

```text
~/amr_ws/
├── build/                                   # Artefactos de compilación colcon
├── install/                                 # Instalación con symlinks (--symlink-install)
├── log/                                     # Logs de colcon
└── src/
    └── amr_robot/                           # Raíz del repositorio Git (rama main)
        ├── GUIA_REPLICACION_SLAM.md         # Esta guía técnica
        ├── rebuild.sh                       # Script auxiliar de compilación
        ├── launch/
        │   └── navigation_slam.launch.py    # Wrapper rápido que delega en amr_gazebo
        └── src/
            └── amr_robot/
                ├── README.md
                ├── amr_description/         # [Paquete ament_cmake compilable]
                │   ├── CMakeLists.txt
                │   ├── package.xml
                │   ├── config/              # (Vacío en repo; display.launch.py busca view_robot.rviz)
                │   ├── launch/
                │   │   └── display.launch.py
                │   ├── meshes/
                │   ├── rviz/
                │   └── urdf/
                │       └── robot.urdf.xacro # Modelo URDF/Xacro + sensores + plugins Gazebo
                ├── amr_gazebo/              # [Paquete ament_cmake compilable]
                │   ├── CMakeLists.txt
                │   ├── package.xml
                │   ├── config/
                │   │   ├── mapper_params_online_async.yaml  # [NUEVO] Parámetros slam_toolbox
                │   │   ├── nav2_params.yaml                 # Nav2 clásico con AMCL + mapa fijo
                │   │   ├── nav2_slam_params.yaml            # [NUEVO] Nav2 adaptado a SLAM y footprint real
                │   │   └── slam_nav2.rviz                   # [NUEVO] Perfil RViz2 para SLAM + Nav2
                │   ├── launch/
                │   │   ├── gazebo.launch.py                 # Solo simulación Gazebo (usa display.launch.py)
                │   │   ├── navigation.launch.py             # Solo Nav2 con AMCL y mapa estático
                │   │   ├── navigation_slam.launch.py        # [NUEVO] Launch unificado Sim + SLAM + Nav2 + RViz
                │   │   └── sim_nav.launch.py                # Simulación + Nav2 con mapa estático
                │   ├── maps/
                │   │   ├── mi_mapa_amr.pgm
                │   │   └── mi_mapa_amr.yaml
                │   └── worlds/
                │       ├── empty_world.sdf
                │       ├── habitacion_10x10.sdf             # Mundo por defecto (laberinto 10x10 m)
                │       ├── mi_mundo.sdf
                │       └── pista.sdf
                └── amr_navigation/          # [Carpeta auxiliar NO compilable: sin CMakeLists.txt/package.xml]
                    └── maps/
                        ├── laberinto_10x10.{pgm,yaml}
                        └── laberinto_slam.{pgm,yaml}
```

> **Nota sobre empaquetado:** `colcon` compila únicamente `amr_description` y `amr_gazebo` (ambos `ament_cmake`). La carpeta `amr_navigation/` no posee `CMakeLists.txt` ni `package.xml`, por lo que sirve exclusivamente como almacén de mapas de referencia. Además, los `package.xml` actuales solo declaran `ament_cmake`, por lo que todas las dependencias runtime deben instalarse mediante `apt` (ver [Sección 2.2](#22-instalación-de-paquetes-del-proyecto)).

---

### 1.2 Especificaciones del Robot (`robot.urdf.xacro`)

El robot (`name="amr_robot"`, instanciado en Gazebo como `mi_robot`) es una plataforma **diferencial** con dos ruedas motrices delanteras y una rueda loca (caster) trasera fija.

#### Geometría, Cinemática y Masas

| Componente | Link / Joint | Geometría | Posición respecto a `base_link` | Masa | Fricción Gazebo (`mu1`, `mu2`) |
|---|---|---|---|---|---|
| Huella en suelo | `base_footprint` → `base_link` (`fixed`) | Marco de referencia en suelo | `base_link` en `z = +0.085 m` | — | — |
| Chasis | `base_link` | Caja `0.65 × 0.55 × 0.04 m` | Centro en `xyz = (-0.325, 0, 0)` (`x ∈ [-0.65, 0.0]`, `y ∈ [-0.275, +0.275]`) | `15.0 kg` | — |
| Ruedas motrices (×2) | `left_wheel`, `right_wheel` (`continuous`, eje `Y`) | Cilindro `r = 0.085 m`, ancho `0.05 m`, trocha `0.52 m` | `xyz = (0, ±0.26, 0)` | `2.5 kg` c/u | `1.5`, `1.5` |
| Rueda caster trasera | `caster_wheel` (`fixed`) | Esfera `r = 0.04 m` | `xyz = (-0.50, 0, -0.045)` (toca el suelo en `z = 0`) | `1.0 kg` | `0.0`, `0.0` |
| LiDAR 2D | `laser_frame` (`fixed`) | Cilindro `r = 0.05 m`, alto `0.04 m` | `xyz = (-0.325, 0, +0.22)` (`z = 0.305 m` sobre el suelo) | `0.2 kg` | — |
| **Total** | — | — | — | **`21.2 kg`** | — |

> **Detalle crítico de diseño:** El origen de `base_link` / `base_footprint` está ubicado en el **eje motriz delantero (`x = 0`)**, no en el centro geométrico del chasis. Como la caja del chasis se extiende hacia atrás hasta `x = -0.65 m` y las ruedas sobresalen hasta `x = +0.085 m` y `y = ±0.285 m`, el robot tiene un **footprint asimétrico** con radio circunscrito real de `~0.738 m` medido desde `base_footprint`. Esto se refleja explícitamente en `nav2_slam_params.yaml`.

#### Sensor LiDAR 2D (`gpu_lidar`)

- **Tipo de sensor Gazebo:** `gpu_ray` montado en `laser_frame` (`gz_frame_id: laser_frame`).
- **Tópico:** `scan` a **10 Hz** (`always_on: true`, `visualize: true`).
- **Cobertura horizontal:** `360` muestras en `[-3.14159, +3.14159]` rad (360° completos, resolución angular ~1°).
- **Rango de medición:** `0.15 m` a `12.0 m` (resolución `0.01 m`).
- **Altura sobre el suelo:** `0.305 m`, lo que garantiza intersección limpia con los muros de `0.50 m` de altura en `habitacion_10x10.sdf`.

#### Plugins de Gazebo Harmonic en el URDF

| Plugin | Sistema | Configuración Principal |
|---|---|---|
| `gz-sim-diff-drive-system` | `gz::sim::systems::DiffDrive` | `left_wheel_joint` / `right_wheel_joint`, `wheel_separation=0.52`, `wheel_radius=0.085`, `max_wheel_torque=50.0`, `max_wheel_acceleration=5.0`, `topic=cmd_vel`, `odom_topic=odom`, `frame_id=odom`, `child_frame_id=base_footprint`, `publish_odom=true`, `publish_odom_tf=true`, `publish_wheel_tf=true`. |
| `gz-sim-joint-state-publisher-system` | `gz::sim::systems::JointStatePublisher` | Publica ángulos de ruedas en `joint_states`. |
| `gz-sim-sensors-system` | `gz::sim::systems::Sensors` | Motor de renderizado `ogre2` para el sensor `gpu_lidar`. |

---

### 1.3 Paquetes, Nodos ROS 2 y Secuencia de Arranque

El lanzamiento unificado está implementado en:
- **Launch principal:** `src/amr_robot/src/amr_robot/amr_gazebo/launch/navigation_slam.launch.py`
- **Launch wrapper en raíz del repo:** `src/amr_robot/launch/navigation_slam.launch.py` (delega automáticamente al launch instalado de `amr_gazebo` o al fuente si aún no está instalado).

#### Secuencia Escalonada de Arranque

| Tiempo | Componente / Paquete | Nodos / Acción | Motivo Técnico |
|---|---|---|---|
| **t = 0 s** | `robot_state_publisher` | Procesa `robot.urdf.xacro` con `xacro` y `use_sim_time: true` | Evita usar `display.launch.py` (que abría `joint_state_publisher_gui`, RViz duplicado e ignoraba `use_sim_time`). |
| **t = 0 s** | `ros_gz_sim` (`gz_sim.launch.py`) | Inicia Gazebo Harmonic (`-r` en gráfico o `-r -s` en `headless:=true`) | Carga `habitacion_10x10.sdf` con la simulación en marcha (`-r`) y cierre coordinado (`on_exit_shutdown: true`). |
| **t = 0 s** | `ros_gz_sim` (`create`) | Spawnea `mi_robot` desde `/robot_description` en `(0.0, 0.0, 0.15)` | Inserta el robot en el centro despejado del laberinto. |
| **t = 0 s** | `ros_gz_bridge` (`parameter_bridge`) | Puentes de reloj, control, odometría, LiDAR, TF y juntas | Expone `/clock`, `/scan`, `/odom`, `/tf` y `/joint_states` en ROS 2 antes de lanzar SLAM/Nav2. |
| **t = 5 s** | `slam_toolbox` (`online_async_launch.py`) | Nodo `slam_toolbox` (`autostart=true`, `use_lifecycle_manager=false`) | Arranca una vez estabilizados `/clock`, `/scan` y `odom -> base_footprint`. Publica `/map` y TF `map -> odom`. |
| **t = 5 s** | `rviz2` (si `use_rviz:=true`) | Visualizador cargado con `slam_nav2.rviz` y `use_sim_time: true` | Muestra robot, LiDAR, mapa vivo, costmaps, rutas y panel de Nav2. |
| **t = 8 s** | `nav2_bringup` (`navigation_launch.py`) | Stack Nav2 completo **sin** `amcl` ni `map_server` (`autostart=true`) | `slam_toolbox` provee la localización (`map -> odom`) y el mapa (`/map`), evitando conflicto de dos publicadores de `map -> odom`. |

#### Argumentos Configurables de `navigation_slam.launch.py`

| Argumento | Valor por defecto | Descripción |
|---|---|---|
| `use_sim_time` | `true` | Usa el reloj simulado `/clock` de Gazebo. |
| `world` | `<amr_gazebo>/worlds/habitacion_10x10.sdf` | Ruta absoluta al archivo de mundo `.sdf`. |
| `slam_params_file` | `<amr_gazebo>/config/mapper_params_online_async.yaml` | Archivo de parámetros YAML de `slam_toolbox`. |
| `nav2_params_file` | `<amr_gazebo>/config/nav2_slam_params.yaml` | Archivo de parámetros YAML de Nav2. |
| `rviz_config` | `<amr_gazebo>/config/slam_nav2.rviz` | Configuración visual de RViz2. |
| `use_rviz` | `true` | Lanza RViz2 automáticamente (`false` para servidores/headless). |
| `headless` | `false` | Si es `true`, ejecuta Gazebo solo servidor (`-r -s`) sin ventana gráfica. |

---

### 1.4 Tópicos Puenteados (`ros_gz_bridge`)

Todos los puentes fueron verificados en vivo mediante `parameter_bridge`:

| Tópico Gazebo | Tópico ROS 2 | Tipo ROS 2 | Tipo Gazebo | Dirección | Función |
|---|---|---|---|---|---|
| `/clock` | `/clock` | `rosgraph_msgs/msg/Clock` | `gz.msgs.Clock` | `GZ → ROS` (`[`) | Reloj maestro de simulación (`use_sim_time`). |
| `/cmd_vel` | `/cmd_vel` | `geometry_msgs/msg/Twist` | `gz.msgs.Twist` | `ROS → GZ` (`]`) | Comandos de velocidad desde Nav2 (`collision_monitor`) o teleop hacia `DiffDrive`. |
| `/odom` | `/odom` | `nav_msgs/msg/Odometry` | `gz.msgs.Odometry` | `GZ → ROS` (`[`) | Odometría de ruedas consumida por `bt_navigator` y `velocity_smoother`. |
| `/scan` | `/scan` | `sensor_msgs/msg/LaserScan` | `gz.msgs.LaserScan` | `GZ → ROS` (`[`) | Lecturas LiDAR 360° en `frame_id: laser_frame` para SLAM, costmaps y `collision_monitor`. |
| `/model/mi_robot/tf` | `/tf` *(remapeado)* | `tf2_msgs/msg/TFMessage` | `gz.msgs.Pose_V` | `GZ → ROS` (`[`) | Publica la transformada dinámica `odom -> base_footprint`. |
| `/joint_states` | `/joint_states` | `sensor_msgs/msg/JointState` | `gz.msgs.Model` | `GZ → ROS` (`[`) | Alimenta a `robot_state_publisher` para publicar las TF de `left_wheel` y `right_wheel`. |

---

### 1.5 Árbol de Transformaciones TF2 Verificado

Cadena completa validada en vivo (sin frames huérfanos ni saltos de tiempo):

```text
map
 └──► odom                      [slam_toolbox, ~10 Hz]
       └──► base_footprint      [gz DiffDrive vía ros_gz_bridge, ~50 Hz]
             └──► base_link     [robot_state_publisher, estática z=+0.085 m]
                   ├──► left_wheel    [robot_state_publisher, ~20 Hz vía /joint_states]
                   ├──► right_wheel   [robot_state_publisher, ~20 Hz vía /joint_states]
                   ├──► caster_wheel  [robot_state_publisher, estática xyz=(-0.50, 0, -0.045)]
                   └──► laser_frame   [robot_state_publisher, estática xyz=(-0.325, 0, +0.22)]
```

---

### 1.6 Configuración de SLAM, Nav2 y RViz2

#### A. SLAM Toolbox (`amr_gazebo/config/mapper_params_online_async.yaml`)
- **Modo:** `online_async` con `mode: mapping` y `solver_plugin: solver_plugins::CeresSolver` (`SPARSE_NORMAL_CHOLESKY`, `LEVENBERG_MARQUARDT`).
- **Frames y tópico:** `map_frame: map`, `odom_frame: odom`, `base_frame: base_footprint`, `scan_topic: /scan`, `use_sim_time: true`.
- **Rango LiDAR:** `min_laser_range: 0.15`, `max_laser_range: 12.0` (exactamente alineados con el URDF).
- **Resolución y actualización:** `resolution: 0.05` m/celda, `map_update_interval: 1.5` s, `transform_publish_period: 0.02` s, `minimum_travel_distance: 0.2` m, `minimum_travel_heading: 0.2` rad.
- **Cierre de lazos y guardado:** `do_loop_closing: true`, `use_map_saver: true`, `enable_interactive_mode: true`, `stack_size_to_use: 40000000`.

#### B. Nav2 para SLAM (`amr_gazebo/config/nav2_slam_params.yaml`)
- **`use_sim_time: true`** declarado explícitamente en los 13 nodos Nav2 (`bt_navigator`, `controller_server`, `local_costmap`, `global_costmap`, `map_saver`, `planner_server`, `smoother_server`, `behavior_server`, `waypoint_follower`, `route_server`, `velocity_smoother`, `collision_monitor`, `docking_server`).
- **Consistencia de frames:** `global_frame: map`, `odom_frame_id: odom`, `robot_base_frame` / `base_frame_id: base_footprint` en toda la pila.
- **Footprint poligonal real:**
  ```yaml
  footprint: "[[0.10, 0.30], [0.10, -0.30], [-0.66, -0.30], [-0.66, 0.30]]"
  ```
  Cubre el chasis desplazado (`x ∈ [-0.65, 0.0]`, `y ∈ [-0.275, +0.275]`) y las ruedas motrices (`x ∈ [-0.085, +0.085]`, `y ∈ [-0.285, +0.285]`) con margen de seguridad.
- **Capa de inflación ajustada en validación en vivo:** `inflation_radius: 0.78` m y `cost_scaling_factor: 4.5` (en `local_costmap` y `global_costmap`), superando el radio circunscrito (`~0.738 m`) para que `MPPIController` (`CostCritic` con `consider_footprint: true`) evalúe colisiones orientadas (SE2) con precisión sin falsas alertas.
- **Controlador y cinemática diferencial:** `nav2_mppi_controller::MPPIController` con `motion_model: "DiffDrive"`, `vx_max: 0.5` m/s, `vx_min: -0.25` m/s, `vy_max: 0.0`, `wz_max: 1.5` rad/s, `ax_max: 2.0`, `az_max: 2.5`. Límites idénticos en `velocity_smoother`.
- **Formato de comandos de velocidad:** `enable_stamped_cmd_vel: false` en todos los publicadores de velocidad (`controller_server`, `behavior_server`, `velocity_smoother`, `collision_monitor`, `docking_server`) para emitir `geometry_msgs/msg/Twist` compatible con `ros_gz_bridge` y `DiffDrive`.
- **Costmaps para exploración SLAM:**
  - `local_costmap`: ventana deslizante `4 × 4 m`, `0.05 m/celda`, `voxel_layer` + `inflation_layer`, `/scan` con `raytrace_max_range: 11.0`, `obstacle_max_range: 10.0`, `min_range: 0.15`.
  - `global_costmap`: `static_layer` (`subscribe_to_updates: True`, `map_subscribe_transient_local: True`) + `obstacle_layer` + `inflation_layer`, `track_unknown_space: true`.
  - `planner_server`: `NavfnPlanner` con `allow_unknown: true` (permite planificar hacia zonas aún no mapeadas durante la exploración).

#### C. Perfil Visual RViz2 (`amr_gazebo/config/slam_nav2.rviz`)
- **Fixed Frame:** `map` (vista inicial cenital `TopDownOrtho`).
- **Displays habilitados:** `Grid`, `RobotModel` (`/robot_description`, QoS `Transient Local`), `TF`, `LaserScan` (`/scan`, QoS `Best Effort`, naranja), `Map` (`/map` + `/map_updates`), grupo **Global Planner** (`Global Costmap` + `Path` `/plan` rojo) y grupo **Controller** (`Local Costmap` + `Local Plan` `/local_plan` azul + `Footprint` `/local_costmap/published_footprint` verde).
- **Paneles y herramientas:** panel lateral `Navigation 2` y barra superior con `2D Pose Estimate` (`/initialpose`) y `Nav2 Goal` (`nav2_rviz_plugins/GoalTool` + `/goal_pose`).

---

### 1.7 Mundos Gazebo y Mapas Disponibles

| Archivo en `amr_gazebo/worlds/` | Descripción | Estado / Notas Técnicas |
|---|---|---|
| `habitacion_10x10.sdf` *(defecto)* | Recinto cerrado `10 × 10 m` (muros de `0.5 m` de alto) con 4 muros interiores en espiral/laberinto. Robot nace libre en `(0, 0)`. | **Recomendado y validado** con `navigation_slam.launch.py`. |
| `empty_world.sdf` | Plano abierto `100 × 100 m` sin obstáculos. | Útil para pruebas de odometría/cinemática (sin paredes para scan matching de SLAM). |
| `mi_mundo.sdf` | 9 muros interiores (altura `1.0 m`) en `x ∈ [-1.0, 2.6], y ∈ [-5.5, -1.2]`. | **Advertencia:** declara su propio plugin `gz-sim-sensors-system` (ver nota abajo). |
| `pista.sdf` | Recinto `10 × 8 m` (altura `1.0 m`) con 3 divisiones internas. | **Advertencia:** declara `gz-sim-sensors-system` duplicado y descarga `Sun`/`Ground Plane` desde Gazebo Fuel (requiere internet o caché local). |

> **⚠️ Advertencia técnica sobre `gz-sim-sensors-system` duplicado:** El archivo `amr_description/urdf/robot.urdf.xacro` ya incluye `<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">` con `<render_engine>ogre2</render_engine>`. Al lanzar mundos que también declaran ese mismo plugin en el `<world>` (`mi_mundo.sdf` y `pista.sdf`), Gazebo Harmonic puede emitir advertencias o presentar conflictos de renderizado del LiDAR GPU. Si se desea usar `mi_mundo.sdf` o `pista.sdf`, conviene eliminar el bloque `gz-sim-sensors-system` del archivo `.sdf` del mundo (o dejarlo únicamente en el mundo y quitarlo del URDF).

#### Mapas 2D Preexistentes (para el modo clásico AMCL)
- `amr_gazebo/maps/mi_mapa_amr.{pgm,yaml}` (`198 × 199 px`, `0.050 m/px`, origen `[-4.958, -4.999, 0]`) — usado por `navigation.launch.py` / `sim_nav.launch.py`.
- `amr_navigation/maps/laberinto_10x10.{pgm,yaml}` y `laberinto_slam.{pgm,yaml}` (`198 × 198 px`, `0.050 m/px`, origen `[-4.948, -4.946, 0]`) — respaldos de referencia.

---

## Parte 2: Guía Paso a Paso de Replicación desde Cero (Ubuntu 24.04 + ROS 2 Jazzy)

Esta sección permite reproducir exactamente el entorno en una PC nueva con **Ubuntu 24.04 LTS (Noble Numbat)**.

### 2.1 Requisitos Previos e Instalación de ROS 2 Jazzy

Si la PC todavía no tiene ROS 2 Jazzy instalado, ejecutá:

```bash
# 1. Configurar locale UTF-8
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 2. Habilitar repositorio Universe y agregar fuente oficial de ROS 2
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
  sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 3. Instalar ROS 2 Jazzy Desktop
sudo apt update && sudo apt install -y ros-jazzy-desktop
```

### 2.2 Instalación de Paquetes del Proyecto

Instalá todos los paquetes ROS 2, Gazebo Harmonic, SLAM Toolbox, Nav2, RViz2 y herramientas auxiliares necesarios:

```bash
sudo apt update && sudo apt install -y \
  git \
  python3-colcon-common-extensions \
  ros-jazzy-ros-gz \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2 \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-tf2-tools
```

### 2.3 Clonado del Repositorio y Compilación

```bash
# 1. Crear el workspace y clonar el repositorio
mkdir -p ~/amr_ws/src
cd ~/amr_ws/src
git clone https://github.com/etronic85/amr_robot.git

# 2. Cargar ROS 2 Jazzy y compilar ambos paquetes (amr_description y amr_gazebo)
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

# 3. Cargar el overlay del workspace en la terminal actual
source ~/amr_ws/install/setup.bash
```

> **Nota sobre `rebuild.sh`:** El script está ubicado en `~/amr_ws/src/amr_robot/rebuild.sh` (no en la raíz de `~/amr_ws`). Si lo ejecutás como subproceso (`~/amr_ws/src/amr_robot/rebuild.sh`), su `source install/setup.bash` interno no modifica tu shell actual; para que las variables queden activas en la terminal debés ejecutar `source ~/amr_ws/src/amr_robot/rebuild.sh` o correr `source ~/amr_ws/install/setup.bash` después. Cada vez que agregues un archivo nuevo en `launch/`, `config/`, `worlds/` o `maps/`, volvé a ejecutar `colcon build --symlink-install` para generar el symlink en `install/`.

### 2.4 Lanzamiento de Simulación + SLAM + Nav2 + RViz2

#### Modo Gráfico Completo (Recomendado en PC de escritorio)

Abrí una terminal y ejecutá:

```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch amr_gazebo navigation_slam.launch.py
```

Alternativamente, también podés lanzarlo mediante el wrapper en la raíz del repositorio:

```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch src/amr_robot/launch/navigation_slam.launch.py
```

> **Espera inicial:** Aguardá aproximadamente **10–12 segundos** tras el lanzamiento para que terminen de arrancar Gazebo (`t=0s`), `slam_toolbox` + RViz2 (`t=5s`) y el stack de Nav2 (`t=8s`). Verificá en el panel **Navigation 2** de RViz2 que aparezca `Navigation: active`.

#### Modo Headless (Sin GUI de Gazebo ni RViz2 — servidores, SSH o pruebas automatizadas)

```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch amr_gazebo navigation_slam.launch.py headless:=true use_rviz:=false
```

#### Lanzar con Otro Mundo `.sdf`

```bash
ros2 launch amr_gazebo navigation_slam.launch.py \
  world:=$(ros2 pkg prefix amr_gazebo)/share/amr_gazebo/worlds/empty_world.sdf
```

### 2.5 Teleoperación y Exploración Manual

Para conducir el robot manualmente mientras `slam_toolbox` construye el mapa inicial, abrí una **segunda terminal**:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Controles principales en la ventana de teleop:
- `i` / `,`: avanzar / retroceder.
- `j` / `l`: girar sobre su eje (izquierda / derecha).
- `k`: detener el robot.
- `z` / `x`: reducir velocidades lineal y angular (recomendado bajar a `~0.3 m/s` y `~0.8 rad/s` para obtener bordes de muro nítidos en el mapa SLAM).

### 2.6 Navegación Autónoma con `Nav2 Goal` en RViz2

Con la simulación y SLAM activos:
1. Comprobá en RViz2 que el Fixed Frame es `map` y que ya se visualizan el **LaserScan** (naranja), el **Map** (gris/negro) y el **Footprint** (polígono verde alrededor del robot).
2. En el panel izquierdo **Navigation 2**, confirmá que el estado sea **active**.
3. Seleccioná la herramienta **`Nav2 Goal`** en la barra superior de RViz2.
4. Hacé clic en el punto destino sobre el mapa y arrastrá para definir la orientación final del robot.
5. Nav2 calculará el camino global (`/plan`, línea roja), las trayectorias locales MPPI (`/local_plan`, línea azul) y comandará `/cmd_vel` evitando obstáculos mientras `slam_toolbox` continúa ampliando el mapa en tiempo real (`allow_unknown: true` habilita objetivos incluso hacia pasillos todavía sin explorar).

### 2.7 Guardado del Mapa Generado

Una vez completada la exploración del entorno, **sin cerrar** `navigation_slam.launch.py`, abrí otra terminal para guardar el mapa en dos formatos complementarios:

#### Opción A: Mapa 2D Estándar (`.pgm` + `.yaml`) para Nav2 / AMCL

```bash
source /opt/ros/jazzy/setup.bash
source ~/amr_ws/install/setup.bash

ros2 run nav2_map_server map_saver_cli \
  -f ~/amr_ws/src/amr_robot/src/amr_robot/amr_gazebo/maps/mi_mapa_slam \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
```

Esto genera `mi_mapa_slam.pgm` y `mi_mapa_slam.yaml`, listos para reutilizar posteriormente en navegación con mapa estático (`navigation.launch.py`).

#### Opción B: Grafo Serializado de `slam_toolbox` (`.posegraph` + `.data`)

Permite guardar la estructura de grafo completa para **continuar mapeando** o **localizar con `slam_toolbox`** más adelante:

```bash
source /opt/ros/jazzy/setup.bash

ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '/home/$USER/amr_ws/mapa_slam_grafo'}"
```

### 2.8 Comandos de Diagnóstico y Verificación Rápida

Ejecutá cualquiera de estos comandos en una terminal con el entorno cargado (`source /opt/ros/jazzy/setup.bash && source ~/amr_ws/install/setup.bash`):

```bash
# 1. Listar tópicos y nodos activos
ros2 topic list
ros2 node list

# 2. Verificar frecuencias de los tópicos críticos
ros2 topic hz /clock
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic hz /map

# 3. Verificar transformación completa map -> base_footprint en tiempo real
ros2 run tf2_ros tf2_echo map base_footprint

# 4. Generar diagrama PDF del árbol TF completo (frames_YYYY-MM-DD_HH.MM.SS.pdf)
ros2 run tf2_tools view_frames

# 5. Verificar estado lifecycle de slam_toolbox y bt_navigator
ros2 lifecycle get /slam_toolbox
ros2 lifecycle get /bt_navigator
```

#### Problemas Comunes y Solución Rápida

| Síntoma | Causa Probable | Solución |
|---|---|---|
| `Package 'amr_gazebo' not found` | No se cargó el workspace o no se compiló. | Ejecutar `source /opt/ros/jazzy/setup.bash && source ~/amr_ws/install/setup.bash` (y `colcon build --symlink-install` si faltaba compilar). |
| `/map` no aparece o no actualiza en RViz2 | El robot aún no se movió `0.2 m` / `0.2 rad` o `slam_toolbox` todavía está inicializando. | Esperar 10 s tras el launch y mover ligeramente el robot con teleop. |
| `Message Filter dropping message: frame 'laser_frame'` | Desfase de reloj (`use_sim_time`) o `robot_state_publisher` sin arrancar. | Confirmar `ros2 topic hz /clock` y que `robot_state_publisher` corra con `use_sim_time:=true`. |
| El robot no se mueve al enviar `Nav2 Goal` | `collision_monitor` bloquea por obstáculo muy cercano o Nav2 no terminó de activarse. | Revisar `ros2 lifecycle get /bt_navigator` y verificar que `/scan` no reporte puntos dentro del footprint. |

---

## Parte 3: Despliegue en Raspberry Pi (Robot Real vs. Simulación Remota)

Para llevar esta misma arquitectura al **AMR físico equipado con Raspberry Pi (4 o 5)**, el diseño se divide en dos máquinas dentro de la misma red local: la **Raspberry Pi** ejecuta los drivers de hardware, `robot_state_publisher`, `slam_toolbox` y `Nav2`; la **PC estación base** ejecuta únicamente **RViz2** y la teleoperación.

### 3.1 Arquitectura Distribuida (Raspberry Pi + PC Estación Base)

```text
┌──────────────────────────────────────────────────────────┐        Red Local (Wi-Fi / Ethernet)
│              RASPBERRY PI (Ubuntu 24.04 ARM64)           │        Mismo ROS_DOMAIN_ID + CycloneDDS
│  - Driver motores / base diferencial (/cmd_vel, /odom,   │◄────────────────────────────────────────┐
│    TF odom->base_footprint, /joint_states)               │                                         │
│  - Driver LiDAR 2D real (/scan en laser_frame)           │                                         │
│  - robot_state_publisher (URDF real, use_sim_time=false) │                                         ▼
│  - slam_toolbox (online_async, use_sim_time=false)       │        ┌────────────────────────────────────┐
│  - Nav2 (navigation_launch.py, use_sim_time=false)       │        │   PC ESTACIÓN BASE (Ubuntu 24.04)  │
│  [SIN Gazebo, SIN ros_gz_bridge, SIN RViz2]              │        │  - RViz2 (slam_nav2.rviz)          │
└──────────────────────────────────────────────────────────┘        │  - teleop_twist_keyboard / joystick│
                                                                    └────────────────────────────────────┘
```

### 3.2 Instalación Ligera en Raspberry Pi (Ubuntu 24.04 ARM64)

En la Raspberry Pi instalá **Ubuntu Server 24.04 LTS (64-bit ARM64)** y únicamente la base de ROS 2 + navegación/SLAM (**no** instales `ros-jazzy-desktop`, `ros-jazzy-ros-gz` ni `ros-jazzy-rviz2` para ahorrar RAM, disco y CPU):

```bash
# Después de agregar el repositorio oficial de ROS 2 Jazzy (ver Sección 2.1):
sudo apt update && sudo apt install -y \
  git \
  chrony \
  python3-colcon-common-extensions \
  ros-jazzy-ros-base \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-tf2-tools \
  ros-jazzy-rmw-cyclonedds-cpp
```

Al compilar en Raspberry Pi con RAM limitada (por ejemplo 4 GB), limitá el paralelismo de `colcon`:

```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

### 3.3 Adaptación al Hardware Real (`use_sim_time: false` y Drivers)

Al pasar de Gazebo al robot real, se reemplazan exactamente **dos componentes** (`gz_sim` y `ros_gz_bridge`) por los drivers físicos, manteniendo intacta la interfaz ROS 2 hacia `slam_toolbox` y `Nav2`:

1. **Reloj de sistema real (`use_sim_time: false`):**
   - Cambiá `use_sim_time: false` en tu copia de `mapper_params_online_async.yaml` y en los 13 nodos de `nav2_slam_params.yaml` (o creá variantes `*_real.yaml` específicas para hardware).
   - Lanzá `robot_state_publisher`, `slam_toolbox` y `nav2_bringup` con `use_sim_time:=false`.
2. **Driver de tracción diferencial (motores + encoders):**
   - Puede ser un nodo propio por puerto serial/CAN, `micro-ROS` (ESP32/STM32) o `ros2_control` con `diff_drive_controller`.
   - **Contrato requerido con el resto del sistema:**
     - **Suscribe:** `/cmd_vel` (`geometry_msgs/msg/Twist`, gracias a `enable_stamped_cmd_vel: false`).
     - **Publica:** `/odom` (`nav_msgs/msg/Odometry` con `header.frame_id: odom` y `child_frame_id: base_footprint`), transformada dinámica `odom -> base_footprint` en `/tf`, y opcionalmente `/joint_states` para `left_wheel_joint` / `right_wheel_joint`.
   - Verificá que `wheel_radius` (`0.085 m`) y `wheel_ytrack` (`0.52 m`) medidos en el robot real coincidan con el driver y con `robot.urdf.xacro`.
3. **Driver de LiDAR 2D físico (ej. RPLIDAR A1/A2/S1 con `sllidar_ros2`, o LDLiDAR con `ldlidar_stl_ros2`):**
   - **Contrato requerido:** publicar `/scan` (`sensor_msgs/msg/LaserScan`) con `frame_id: laser_frame`.
   - Ajustá en `robot.urdf.xacro` la posición exacta de `laser_joint` (`xyz` y `rpy`, especialmente si el LiDAR físico está rotado 180° en `yaw`) y en `mapper_params_online_async.yaml` los valores reales de `min_laser_range` y `max_laser_range` según la hoja de datos del sensor.
4. **Lanzamiento modular en la Raspberry Pi:**
   En lugar de `navigation_slam.launch.py` (que inicia Gazebo), creá un launch de robot físico que arranque únicamente:
   - `robot_state_publisher` (`use_sim_time: false`)
   - Driver de motores/odometría + driver de LiDAR
   - `slam_toolbox/launch/online_async_launch.py` (`use_sim_time:=false`)
   - `nav2_bringup/launch/navigation_launch.py` (`use_sim_time:=false`)

### 3.4 Comunicación en Red (DDS, `ROS_DOMAIN_ID` y RViz2 Remoto)

Para visualizar y controlar el robot desde la PC estación base sin sobrecargar la Raspberry Pi:

1. **Sincronización horaria:** asegurate de que ambas máquinas tengan reloj sincronizado (`chrony` o `systemd-timesyncd`); desviaciones mayores a unos cientos de milisegundos provocan errores de extrapolación TF en RViz2 y Nav2.
2. **Variables de entorno idénticas en Raspberry Pi y PC** (agregar al final de `~/.bashrc` en ambas máquinas):
   ```bash
   export ROS_DOMAIN_ID=42
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   ```
   *(Instalá `sudo apt install -y ros-jazzy-rmw-cyclonedds-cpp` también en la PC; CycloneDDS suele ser mucho más estable que FastDDS sobre Wi-Fi para tráfico de `/scan` y costmaps.)*
3. **Abrir RViz2 únicamente en la PC estación base:**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/amr_ws/install/setup.bash

   rviz2 -d $(ros2 pkg prefix amr_gazebo)/share/amr_gazebo/config/slam_nav2.rviz \
     --ros-args -p use_sim_time:=false
   ```
   Si el tráfico de costmaps satura el Wi-Fi, desactivá temporalmente en RViz2 el display `Global Costmap` o reducí `publish_frequency` en `nav2_slam_params.yaml`.

### 3.5 Optimización de Nav2 y SLAM para CPU de Raspberry Pi

`MPPIController` con `batch_size: 2000` a `20 Hz` funciona con holgura en una PC x86_64, pero puede saturar el CPU de una Raspberry Pi 4 (o provocar advertencias de *control loop missed its desired rate*). Si observás uso alto de CPU (`htop`), aplicá estos ajustes progresivos en `nav2_slam_params.yaml` y `mapper_params_online_async.yaml`:

#### Nivel 1: Aligerar MPPI, Costmaps y SLAM (Conservando MPPI)

- En `controller_server`:
  - `controller_frequency: 10.0` (en lugar de `20.0`)
  - `FollowPath.batch_size: 600` (o `800` en Raspberry Pi 5; en lugar de `2000`)
  - `FollowPath.time_steps: 40` (en lugar de `56`)
- En `local_costmap`:
  - `update_frequency: 3.0`, `publish_frequency: 1.0`
  - Cambiar `voxel_layer` por `nav2_costmap_2d::ObstacleLayer` (más liviano y suficiente para un LiDAR 2D planar).
- En `slam_toolbox` (`mapper_params_online_async.yaml`):
  - `throttle_scans: 2` (procesa 1 de cada 2 barridos LiDAR si el sensor corre a ≥10 Hz)
  - `map_update_interval: 2.5` (en lugar de `1.5`)

#### Nivel 2: Cambiar a un Controlador Ultraliviano (`RegulatedPurePursuitController` o `DWBLocalPlanner`)

Si necesitás mínimo consumo de CPU en Raspberry Pi 4, reemplazá el bloque `FollowPath` de `controller_server` en `nav2_slam_params.yaml` por **Regulated Pure Pursuit** (muy eficiente y robusto para robots diferenciales en pasillos):

```yaml
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: 0.4
      lookahead_dist: 0.6
      min_lookahead_dist: 0.3
      max_lookahead_dist: 0.9
      lookahead_time: 1.5
      rotate_to_heading_angular_vel: 1.0
      transform_tolerance: 0.2
      use_velocity_scaled_lookahead_dist: true
      min_approach_linear_velocity: 0.08
      approach_velocity_scaling_dist: 0.6
      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 1.0
      use_regulated_linear_velocity_scaling: true
      use_cost_regulated_linear_velocity_scaling: true
      regulated_linear_scaling_min_radius: 0.9
      regulated_linear_scaling_min_speed: 0.15
      use_rotate_to_heading: true
      allow_reversing: false
      rotate_to_heading_min_angle: 0.785
      max_angular_accel: 2.5
      max_robot_pose_search_dist: 10.0
```

> **Alternativa:** También podés usar `dwb_core::DWBLocalPlanner` si preferís evaluación de velocidad dinámica con menor carga computacional que MPPI. En cualquier caso, mantené el mismo `footprint` poligonal, `inflation_radius: 0.78`, `enable_stamped_cmd_vel: false` y las velocidades máximas seguras para tu plataforma física.
