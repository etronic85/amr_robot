## 🤖 Simulación en Gazebo Harmonic (ROS 2 Jazzy)

Esta sección describe los pasos para compilar el espacio de trabajo y lanzar la simulación del robot AMR utilizando **ROS 2 Jazzy Jalisco** y **Gazebo Harmonic**.

### ⚠️ Nota Importante sobre el Entorno
El espacio de trabajo está configurado para ejecutarse en **Ubuntu 24.04 con ROS 2 Jazzy**. Asegúrate de cargar siempre las variables de entorno de Jazzy antes de ejecutar los comandos de simulación para evitar el error `Package 'amr_gazebo' not found`.

---

### 🚀 Pasos para Ejecutar la Simulación

Sigue este orden utilizando dos pestañas o ventanas de terminal en tu estación de trabajo:

#### Paso 1: Compilar el Workspace (Terminal 1)
Cada vez que se modifiquen los archivos de recursos, mundos (`.sdf`) o configuraciones dentro de `src`, se debe reconstruir el espacio de trabajo para actualizar la carpeta `install`:

cd ~/amr_ws
./rebuild.sh

#### Paso 2: Lanzar Gazebo con el Entorno Cargado (Terminal 2)
Abre una nueva pestaña de terminal y ejecuta lo siguiente para cargar las variables de ROS 2 Jazzy, acoplar tu espacio de trabajo y desplegar el simulador:


cd ~/amr_ws

source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch amr_gazebo gazebo.launch.py
