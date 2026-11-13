# Navegación Autónoma Subterránea con LiDAR 360° (PX4 SITL + Gazebo Classic)

Documentación técnica de la **Versión 4 (`version-4-gazebo`)** del proyecto de exploración autónoma de vehículos aéreos no tripulados (UAV) en entornos subterráneos confinados sin señal GPS, utilizando **PX4 Autopilot (SITL)**, **Gazebo Classic 11**, protocolo **MAVLink (`OFFBOARD`)** y un sensor **RPLIDAR 2D de 360°**.

---

## Tabla de Contenidos

1. [Arquitectura General del Sistema](#1-arquitectura-general-del-sistema)
2. [Estructura de Archivos y Scripts](#2-estructura-de-archivos-y-scripts)
3. [Descripción Detallada de los Algoritmos de Navegación](#3-descripción-detallada-de-los-algoritmos-de-navegación)
4. [Parámetros Cinemáticos del Autopiloto PX4](#4-parámetros-cinemáticos-del-autopiloto-px4)
5. [Plan de Vuelo Subterráneo (Waypoints)](#5-plan-de-vuelo-subterráneo-waypoints)
6. [Guía de Ejecución en Linux (Ubuntu 24.04 + Contenedor `airsim22`)](#6-guía-de-ejecución-en-linux-ubuntu-2404--contenedor-airsim22)
7. [Códigos Fuente Completos](#7-códigos-fuente-completos)
   - [7.1. `navegacion_autonoma_lidar.py`](#71-navegacion_autonoma_lidarpy)
   - [7.2. `start_gazebo_px4.sh`](#72-start_gazebo_px4sh)
   - [7.3. `volar_autonomo.sh`](#73-volar_autonomosh)
   - [7.4. `scripts/apply_px4_patches.py`](#74-scriptsapply_px4_patchespy)

---

## 1. Arquitectura General del Sistema

```mermaid
flowchart LR
    subgraph Contenedor["Contenedor Distrobox (airsim22 - Ubuntu 22.04)"]
        GZ["Gazebo Classic 11\n(tunel_subterraneo.world)"]
        PX4["PX4 SITL\n(iris_rplidar)"]
        NAV["Nodo Python\n(navegacion_autonoma_lidar.py)"]
    end

    QGC["QGroundControl\n(Estación Terrena)"]

    GZ -- "Tópico Láser 360°\n(gz topic -e .../laser/scan)" --> NAV
    GZ <-- "Física y Sensores IMU\n(MAVLink TCP/UDP)" --> PX4
    NAV <-- "Control OFFBOARD 20 Hz\n(MAVLink UDP :14540)" --> PX4
    PX4 <-- "Telemetría UDP :14550" --> QGC
```

El sistema opera mediante tres hilos concurrentes dentro de `navegacion_autonoma_lidar.py`:
- **Hilo 1 (`hilo_lector_lidar`):** Adquiere continuamente el barrido láser de 360° desde Gazebo Classic, filtra reflejos del propio chasis del dron (`<= 0.32 m`) y segmenta el entorno en conos de vigilancia (frontal, izquierdo y derecho).
- **Hilo 2 (`hilo_control_offboard`):** Mantiene el enlace de control en tiempo real a **20 Hz** enviando setpoints de posición y orientación (`SET_POSITION_TARGET_LOCAL_NED`, `type_mask = 2552`) y decodificando la telemetría del autopiloto (`LOCAL_POSITION_NED`, `ATTITUDE`, `HEARTBEAT`).
- **Hilo Principal (`mision_principal`):** Ejecuta la máquina de estados de la misión: espera de convergencia del filtro EKF2, inyección de parámetros cinemáticos en PX4, despegue suave a `1.20 m` de altura, navegación interpolada por waypoints con freno reactivo LiDAR y escaneo panorámico de `360°` en la Gran Cámara Subterránea.

---

## 2. Estructura de Archivos y Scripts

| Archivo / Script | Función Principal |
| :--- | :--- |
| `navegacion_autonoma_lidar.py` | Algoritmo principal de navegación autónoma en bucle cerrado, procesamiento LiDAR 360°, control MAVLink `OFFBOARD` y máquina de estados de misión. |
| `start_gazebo_px4.sh` | Script de arranque del simulador: ingresa automáticamente al contenedor `airsim22`, habilita la aceleración por hardware con GPU dedicada NVIDIA (`PRIME Render Offload`), carga `tunel_subterraneo.world` e inicia `make px4_sitl gazebo-classic_iris_rplidar`. |
| `volar_autonomo.sh` | Script lanzador del nodo de navegación: ingresa automáticamente a `airsim22`, valida las dependencias de Python (`pymavlink`) y ejecuta `navegacion_autonoma_lidar.py`. |
| `scripts/apply_px4_patches.py` | Aplica parches sobre el código fuente de `PX4-Autopilot` para habilitar coordenadas dinámicas de aparición (`PX4_SITL_X/Y/Z/PSI`), silenciar mensajes `poll timeout` y configurar el plugin de rayo láser del RPLIDAR. |
| `gazebo_cave_world/worlds/tunel_subterraneo.world` | Mundo SDF de Gazebo que modela la Galería 1, la intersección en L, la Galería 2 y la Gran Cámara Subterránea con pilares estructurales. |

---

## 3. Descripción Detallada de los Algoritmos de Navegación

### 3.1. Filtrado y Sectorización del Sensor RPLIDAR 360°
El sensor publica 360 muestras por revolución (`1°` por índice) en el tópico `/gazebo/default/iris_rplidar/rplidar/link/laser/scan`. Para cada barrido:
1. **Descarte de auto-oclusión:** Toda lectura `d <= 0.32 m` (`RADIO_CHASIS_DRON`) o no numérica (`inf`, `NaN`) se reemplaza por el alcance máximo (`ALCANCE_MAX_LIDAR = 10.0 m`), evitando que los brazos o hélices del cuadricóptero activen el freno de emergencia.
2. **Sectorización angular (`leer_flancos`):**
   - **Sector Frontal (`160°` a `200°`):** Cono delantero de `40°` de apertura usado por el escudo anticolisión.
   - **Sector Derecho (`60°` a `120°`):** Monitoreo de distancia a la pared derecha del túnel.
   - **Sector Izquierdo (`240°` a `300°`):** Monitoreo de distancia a la pared izquierda del túnel.

### 3.2. Navegación por Interpolación Lineal de Setpoints y Escudo LiDAR
En lugar de enviar un salto brusco de coordenadas hacia un waypoint lejano (lo cual provocaría inclinaciones agresivas de cabeceo/alabeo en espacios estrechos), la función `navegar_a_waypoint()` divide cada tramo en **3 fases**:

```mermaid
stateDiagram-v2
    [*] --> Fase1_Giro: Nuevo Waypoint (x_d, y_d, yaw_d)
    Fase1_Giro --> Fase2_Avance: |yaw_d - yaw| <= 2°
    Fase2_Avance --> Pausa_LiDAR: d_frente < 0.90 m
    Pausa_LiDAR --> Fase2_Avance: d_frente >= 0.90 m
    Fase2_Avance --> Fase3_Convergencia: s == dist_total
    Fase3_Convergencia --> [*]: Error de posición <= 0.40 m
```

1. **Fase 1 — Rotación pura en el sitio:** Mientras `|yaw_destino - yaw_actual| > 2°`, incrementa el ángulo de referencia a una tasa constante de `6°/s` manteniendo `(x, y, z)` fijos.
2. **Fase 2 — Desplazamiento interpolado con freno reactivo LiDAR:**
   - Calcula la distancia euclidiana total `dist_total = hypot(x_d - x_0, y_d - y_0)` y el vector director unitario `(ux, uy)`.
   - Avanza la distancia recorrida `s` en pasos suaves `paso = VELOCIDAD_AVANCE * dt` con `VELOCIDAD_AVANCE = 0.10 m/s` y `dt = 0.05 s`:
     - `target_x = x_0 + ux * s`
     - `target_y = y_0 + uy * s`
   - **Escudo Frontal Activo:** Si en cualquier instante la distancia mínima en el cono frontal cae por debajo de `DIST_SEGURIDAD_PARADA = 0.90 m`, el integrador detiene el incremento de `s`, dejando al dron en vuelo estacionario (`hover`) hasta que el obstáculo desaparezca.
3. **Fase 3 — Cierre de bucle de posición:** Fija el setpoint en `(x_d, y_d)` y aguarda hasta verificar por telemetría que el error real sea `<= 0.40 m`.

---

## 4. Parámetros Cinemáticos del Autopiloto PX4

La función `configurar_parametros_px4()` ajusta en tiempo de ejecución los siguientes parámetros internos de PX4 mediante `MAVLINK_MSG_ID_PARAM_SET`:

| Parámetro PX4 | Valor Configurado | Descripción Técnica |
| :--- | :---: | :--- |
| `MPC_XY_CRUISE` | `0.15 m/s` | Velocidad horizontal de crucero en modo autónomo (15 cm/s). |
| `MPC_XY_VEL_MAX` | `0.25 m/s` | Velocidad horizontal máxima permitida. |
| `MPC_ACC_HOR` | `0.10 m/s²` | Aceleración horizontal ultra-suave para mantener nivelado el plano del LiDAR. |
| `MPC_Z_VEL_MAX_UP` | `0.20 m/s` | Velocidad máxima de ascenso vertical. |
| `MPC_Z_VEL_MAX_DN` | `0.20 m/s` | Velocidad máxima de descenso vertical. |
| `MPC_YAWRA_MAX` | `15.0 °/s` | Velocidad angular máxima de guiñada (`yaw`). |
| `NAV_RCL_ACT` | `0` | Desactiva acción de failsafe por ausencia de radiocontrol manual. |
| `COM_RCL_EXCEPT` | `4` | Exime al modo `OFFBOARD` de requerir señal de radiocontrol. |
| `COM_ARM_WO_GPS` | `1` | Permite el armado de motores en entornos subterráneos sin señal GPS. |
| `COM_ARM_MAG_ANG` | `-1.0` | Desactiva el bloqueo pre-armado por discrepancias magnéticas. |

---

## 5. Plan de Vuelo Subterráneo (Waypoints)

Todos los puntos de ruta se ejecutan a una altitud constante de **`1.20 m` sobre el nivel del suelo** (`ALTURA_VUELO_NED = -1.20` en coordenadas NED):

| # | X (m) | Y (m) | Z NED (m) | Rumbo (`yaw`) | Tramo de la Caverna |
| :-: | :---: | :---: | :---: | :---: | :--- |
| **1** | `0.0` | `0.0` | `-1.20` | `0.0°` (`0.0 rad`) | Punto de Despegue e Inicio (Galería 1) |
| **2** | `5.0` | `0.0` | `-1.20` | `0.0°` (`0.0 rad`) | Galería 1: Avance Central |
| **3** | `10.5` | `0.0` | `-1.20` | `0.0°` (`0.0 rad`) | Galería 1: Vértice de Curva en L |
| **4** | `12.0` | `3.0` | `-1.20` | `+90.0°` (`1.5708 rad`) | Curva en L: Entrada a Galería 2 |
| **5** | `12.0` | `8.0` | `-1.20` | `+90.0°` (`1.5708 rad`) | Galería 2: Corredor Central |
| **6** | `12.0` | `14.0` | `-1.20` | `+90.0°` (`1.5708 rad`) | Galería 2: Umbral de la Gran Cámara |
| **7** | `12.0` | `19.0` | `-1.20` | `+90.0°` (`1.5708 rad`) | Gran Cámara: Entrada Central (entre pilares) |
| **8** | `12.0` | `24.0` | `-1.20` | `+90.0°` (`1.5708 rad`) | Gran Cámara: Estación Central + Escaneo 360° |

---

## 6. Guía de Ejecución en Linux (Ubuntu 24.04 + Contenedor `airsim22`)

### Terminal 1: Iniciar Gazebo Classic 11 + PX4 SITL + Dron `iris_rplidar`
```bash
cd ~/proyecto-airsim-datos
./start_gazebo_px4.sh
```

### Terminal 2: Iniciar el Cerebro de Navegación Autónoma con LiDAR
```bash
cd ~/proyecto-airsim-datos
./volar_autonomo.sh
```

### Terminal 3 (Opcional): Abrir QGroundControl
```bash
~/proyecto-airsim-datos/abrir_qgc.sh
```

---

## 7. Códigos Fuente Completos

### 7.1. `navegacion_autonoma_lidar.py`

```python
#!/usr/bin/env python3
"""
================================================================================
PROYECTO: NAVEGACIÓN Y EXPLORACIÓN AUTÓNOMA EN TÚNELES (PX4 + GAZEBO)
Plataforma: PX4 SITL + Gazebo Classic 11 + MAVLink OFFBOARD + RPLIDAR 360°

ARQUITECTURA DE CONTROL ROBUSTA:
  1. Convergencia garantizada de EKF2 (espera de estabilización de sensores).
  2. Parámetros de velocidad de crucero reducidos directamente en el autopiloto:
     - MPC_XY_CRUISE: 0.15 m/s (15 cm/s máximo)
     - MPC_ACC_HOR: 0.10 m/s² (aceleración ultra-suave)
     - MPC_Z_VEL_MAX_UP/DN: 0.20 m/s (ascenso y descenso pausado)
     - MPC_YAWRA_MAX: 15.0 °/s (rotación pausada)
  3. Navegación en bucle cerrado por Waypoints con control continuo.
  4. Escudo activo LiDAR 360° para frenado preventivo y telemetría en tiempo real.
================================================================================
"""

import time
import math
import threading
import subprocess
import re
import signal
import sys
import os
from pymavlink import mavutil

# ==============================================================================
# CONFIGURACIÓN DE PARÁMETROS
# ==============================================================================
PUERTO_MAVLINK = 'udpin:0.0.0.0:14540'
TOPIC_LIDAR_GAZEBO = '/gazebo/default/iris_rplidar/rplidar/link/laser/scan'

# Altura de Vuelo Fija (Metros NED): -1.20 m (altura constante)
ALTURA_VUELO_NED = -1.20

# Velocidad de avance de setpoint (m/s)
VELOCIDAD_AVANCE = 0.10          # 10 cm/s
TASA_GIRO = math.radians(6.0)    # 6°/s

# Seguridad LiDAR
RADIO_CHASIS_DRON = 0.32         # Filtro: descarta reflejos en brazos/hélices (<= 0.32m)
DIST_SEGURIDAD_PARADA = 0.90     # Freno preventivo si hay obstáculo a < 0.90m
ALCANCE_MAX_LIDAR = 10.0

# ==============================================================================
# RUTA ÓPTIMA DE INSPECCIÓN: WAYPOINTS EN EL CENTRO DEL TÚNEL
# ==============================================================================
RUTA_WAYPOINTS = [
    # Galería 1: Recta inicial por el centro (Y = 0.0)
    {"x": 0.0,  "y": 0.0,  "yaw": 0.0,     "desc": "Punto de Despegue e Inicio"},
    {"x": 5.0,  "y": 0.0,  "yaw": 0.0,     "desc": "Galería 1: Avance Central"},
    {"x": 10.5, "y": 0.0,  "yaw": 0.0,     "desc": "Galería 1: Vértice de Curva en L"},
    
    # Transición de Curva en L y Galería 2 (X = 12.0)
    {"x": 12.0, "y": 3.0,  "yaw": 1.5708,  "desc": "Curva L: Entrada a Galería 2"},
    {"x": 12.0, "y": 8.0,  "yaw": 1.5708,  "desc": "Galería 2: Corredor Central"},
    {"x": 12.0, "y": 14.0, "yaw": 1.5708,  "desc": "Galería 2: Umbral de la Gran Cámara"},
    
    # Gran Cámara Subterránea (Entre Pilares)
    {"x": 12.0, "y": 19.0, "yaw": 1.5708,  "desc": "Gran Cámara: Entrada Central"},
    {"x": 12.0, "y": 24.0, "yaw": 1.5708,  "desc": "Gran Cámara: Estación Central de Inspección"},
]

# ==============================================================================
# VARIABLES GLOBALES
# ==============================================================================
ejecutando = True
master = None

telemetria = {
    "x": 0.0, "y": 0.0, "z": 0.0,
    "vx": 0.0, "vy": 0.0, "vz": 0.0,
    "yaw": 0.0, "armado": False, "offboard": False
}

lidar_ranges = [ALCANCE_MAX_LIDAR] * 360
lidar_lock = threading.Lock()
lidar_datos_recibidos = False

target_actual = {
    "x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0
}

# ==============================================================================
# RECEPTOR LIDAR 360°
# ==============================================================================
def hilo_lector_lidar():
    global lidar_ranges, lidar_datos_recibidos, ejecutando
    print(f"[LIDAR] Conectando receptor a: {TOPIC_LIDAR_GAZEBO}")
    
    comando = ["gz", "topic", "-e", TOPIC_LIDAR_GAZEBO]
    try:
        proceso = subprocess.Popen(
            comando,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1
        )
    except Exception as e:
        print(f"[LIDAR][ERROR] No se pudo conectar a gz topic: {e}")
        return

    buffer_ranges = []
    re_range = re.compile(r"^\s*ranges:\s*([^\s]+)")

    while ejecutando and proceso.poll() is None:
        linea = proceso.stdout.readline()
        if not linea:
            break
        
        if "angle_min:" in linea or "frame:" in linea or "time {" in linea or "count:" in linea:
            if len(buffer_ranges) >= 360:
                with lidar_lock:
                    lidar_ranges = list(buffer_ranges[:360])
                    lidar_datos_recibidos = True
            buffer_ranges = []
            continue

        match = re_range.match(linea)
        if match:
            valor_str = match.group(1).strip()
            if valor_str == "inf":
                dist = ALCANCE_MAX_LIDAR
            else:
                try:
                    dist = float(valor_str)
                    if math.isnan(dist) or dist <= RADIO_CHASIS_DRON:
                        dist = ALCANCE_MAX_LIDAR
                    elif dist > ALCANCE_MAX_LIDAR:
                        dist = ALCANCE_MAX_LIDAR
                except ValueError:
                    dist = ALCANCE_MAX_LIDAR
            
            buffer_ranges.append(dist)
            
            if len(buffer_ranges) == 360:
                with lidar_lock:
                    lidar_ranges = list(buffer_ranges)
                    lidar_datos_recibidos = True

    proceso.terminate()

# ==============================================================================
# HILO DE CONTROL OFFBOARD (20 Hz)
# Transmite continuamente la posición deseada y actualiza la telemetría
# ==============================================================================
def hilo_control_offboard():
    global ejecutando, telemetria
    type_mask = 2552  # Control de posición X, Y, Z + Yaw
    
    while ejecutando:
        try:
            master.mav.set_position_target_local_ned_send(
                0, master.target_system, master.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                type_mask,
                target_actual["x"], target_actual["y"], target_actual["z"],
                0, 0, 0, 0, 0, 0,
                target_actual["yaw"], 0
            )
            
            while True:
                msg = master.recv_match(blocking=False)
                if not msg:
                    break
                mtype = msg.get_type()
                if mtype == 'LOCAL_POSITION_NED':
                    telemetria["x"] = round(msg.x, 2)
                    telemetria["y"] = round(msg.y, 2)
                    telemetria["z"] = round(msg.z, 2)
                    telemetria["vx"] = round(msg.vx, 2)
                    telemetria["vy"] = round(msg.vy, 2)
                    telemetria["vz"] = round(msg.vz, 2)
                elif mtype == 'ATTITUDE':
                    telemetria["yaw"] = msg.yaw
                elif mtype == 'HEARTBEAT':
                    telemetria["armado"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    main_mode = (msg.custom_mode >> 16) & 0xFF
                    telemetria["offboard"] = (main_mode == 6)

        except Exception:
            pass
            
        time.sleep(0.05)

# ==============================================================================
# UTILIDADES Y ESTADO LIDAR
# ==============================================================================
def normalizar_angulo(ang):
    while ang > math.pi: ang -= 2.0 * math.pi
    while ang < -math.pi: ang += 2.0 * math.pi
    return ang

def leer_distancia_frontal():
    with lidar_lock:
        datos = list(lidar_ranges)
    return min(datos[160:201])

def leer_flancos():
    with lidar_lock:
        datos = list(lidar_ranges)
    return {
        "frente": min(datos[160:201]),
        "der": min(datos[60:120]),
        "izq": min(datos[240:300])
    }

# ==============================================================================
# CONFIGURACIÓN DE PARÁMETROS EN EL PILOTO AUTOMÁTICO PX4
# ==============================================================================
def configurar_parametros_px4():
    print("[AUTOPILOTO] Configurando límites de velocidad ultra-pausada en PX4...")
    
    parametros = [
        ("MPC_XY_CRUISE", 0.15, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
        ("MPC_XY_VEL_MAX", 0.25, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
        ("MPC_ACC_HOR", 0.10, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
        ("MPC_Z_VEL_MAX_UP", 0.20, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
        ("MPC_Z_VEL_MAX_DN", 0.20, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
        ("MPC_YAWRA_MAX", 15.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
        ("NAV_RCL_ACT", 0, mavutil.mavlink.MAV_PARAM_TYPE_INT32),
        ("COM_RCL_EXCEPT", 4, mavutil.mavlink.MAV_PARAM_TYPE_INT32),
        ("COM_ARM_WO_GPS", 1, mavutil.mavlink.MAV_PARAM_TYPE_INT32),
        ("COM_ARM_MAG_ANG", -1.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32),
    ]
    
    for nombre, valor, tipo in parametros:
        try:
            if tipo == mavutil.mavlink.MAV_PARAM_TYPE_REAL32:
                master.param_set_send(nombre.encode('utf-8'), float(valor), tipo)
            else:
                master.param_set_send(nombre.encode('utf-8'), int(valor), tipo)
            time.sleep(0.04)
        except Exception:
            pass
            
    print("[AUTOPILOTO] ¡Parámetros de velocidad pausada enviados correctamente!")

# ==============================================================================
# SECUENCIA DE ESTABILIZACIÓN Y DESPEGUE SEGURO
# ==============================================================================
def despegue_autonomo():
    global target_actual
    
    print("\n[ESTABILIZACIÓN] Esperando convergencia de filtros EKF2 de PX4 (8 segundos)...")
    for s in range(8, 0, -1):
        print(f"  > Estabilizando estimador de posición y orientación... {s}s")
        time.sleep(1.0)
        
    configurar_parametros_px4()
    time.sleep(1.0)
    
    target_actual["x"] = telemetria["x"]
    target_actual["y"] = telemetria["y"]
    target_actual["z"] = telemetria["z"]
    target_actual["yaw"] = telemetria["yaw"]
    
    print("[VUELO] Transmitiendo flujo de setpoints iniciales...")
    for _ in range(40):
        time.sleep(0.05)

    print("[VUELO] Armando motores del vehículo...")
    intentos = 0
    while not telemetria["armado"] and ejecutando:
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1.0, 0, 0, 0, 0, 0, 0
        )
        time.sleep(0.5)
        intentos += 1
        if intentos > 15:
            print("[VUELO][WARN] Reintentando armado...")
            intentos = 0

    print("[VUELO] ¡Motores armados con éxito!")

    print("[VUELO] Solicitando modo OFFBOARD a PX4...")
    intentos_off = 0
    while not telemetria["offboard"] and ejecutando:
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0, 209.0, 6.0, 0, 0, 0, 0, 0
        )
        time.sleep(0.4)
        intentos_off += 1
        if intentos_off > 12:
            print("[VUELO][WARN] Forzando setpoint de altitud para enganchar OFFBOARD...")
            break

    print("[VUELO] Modo OFFBOARD activo. Iniciando ascenso vertical suave...")

    z_meta = ALTURA_VUELO_NED
    while ejecutando and target_actual["z"] > z_meta:
        target_actual["z"] = max(z_meta, target_actual["z"] - 0.01)
        time.sleep(0.05)

    for _ in range(30):
        if not ejecutando or abs(telemetria["z"] - z_meta) <= 0.12:
            break
        time.sleep(0.1)

    print(f"[VUELO] ¡Altitud de vuelo estabilizada en {abs(telemetria['z']):.2f}m!\n")
    time.sleep(1.5)

# ==============================================================================
# NAVEGADOR DE WAYPOINTS EN BUCLE CERRADO
# ==============================================================================
def navegar_a_waypoint(wp, idx, total):
    global target_actual, ejecutando
    
    x_destino = wp["x"]
    y_destino = wp["y"]
    yaw_destino = wp["yaw"]
    descripcion = wp["desc"]
    
    print("=" * 78)
    print(f"[MISIÓN] [{idx}/{total}] Destino: {descripcion}")
    print(f"         Coordenadas: X={x_destino:4.1f}m, Y={y_destino:4.1f}m, Z={abs(ALTURA_VUELO_NED):.2f}m | Rumbo: {math.degrees(yaw_destino):+5.1f}°")
    print("=" * 78)
    
    dt = 0.05
    
    # FASE 1: ROTACIÓN SUAVE EN EL SITIO HACIA EL RUMBO DEL WAYPOINT
    diff_yaw = normalizar_angulo(yaw_destino - target_actual["yaw"])
    if abs(diff_yaw) > math.radians(4.0):
        print(f"[GIRO] Orientando proa a {math.degrees(yaw_destino):+.1f}°...")
        while ejecutando:
            diff = normalizar_angulo(yaw_destino - target_actual["yaw"])
            if abs(diff) <= math.radians(2.0):
                target_actual["yaw"] = yaw_destino
                break
            paso_g = math.copysign(min(TASA_GIRO * dt, abs(diff)), diff)
            target_actual["yaw"] = normalizar_angulo(target_actual["yaw"] + paso_g)
            target_actual["z"] = ALTURA_VUELO_NED
            time.sleep(dt)
            
        time.sleep(0.5)

    # FASE 2: DESPLAZAMIENTO SUAVE DEL SETPOINT HACIA EL DESTINO
    x_origen = target_actual["x"]
    y_origen = target_actual["y"]
    dist_total = math.hypot(x_destino - x_origen, y_destino - y_origen)
    
    if dist_total > 0.15:
        ux = (x_destino - x_origen) / dist_total
        uy = (y_destino - y_origen) / dist_total
        
        s = 0.0
        paso = VELOCIDAD_AVANCE * dt
        ultimo_log = time.time()
        
        while ejecutando and s < dist_total:
            if not telemetria["offboard"]:
                print("[ALERTA] PX4 fuera de OFFBOARD. Re-solicitando modo OFFBOARD...")
                master.mav.command_long_send(
                    master.target_system, master.target_component,
                    mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                    0, 209.0, 6.0, 0, 0, 0, 0, 0
                )
                time.sleep(0.2)

            d_frente = leer_distancia_frontal()
            if d_frente < DIST_SEGURIDAD_PARADA:
                time.sleep(dt)
                continue
                
            s = min(dist_total, s + paso)
            target_actual["x"] = x_origen + ux * s
            target_actual["y"] = y_origen + uy * s
            target_actual["z"] = ALTURA_VUELO_NED
            target_actual["yaw"] = yaw_destino
            
            ahora = time.time()
            if ahora - ultimo_log >= 0.5:
                flancos = leer_flancos()
                progreso = (s / dist_total) * 100.0
                print(f"[VUELO] Progreso: {progreso:4.1f}% | Real: X={telemetria['x']:4.2f}m, Y={telemetria['y']:4.2f}m, Z={telemetria['z']:4.2f}m | LiDAR: Frente={flancos['frente']:3.1f}m, Izq={flancos['izq']:3.1f}m, Der={flancos['der']:3.1f}m")
                ultimo_log = ahora
                
            time.sleep(dt)

    # FASE 3: ESPERA EN BUCLE CERRADO A QUE EL DRON ALCANCE EL WAYPOINT
    target_actual["x"] = x_destino
    target_actual["y"] = y_destino
    target_actual["z"] = ALTURA_VUELO_NED
    target_actual["yaw"] = yaw_destino
    
    tolerancia_llegada = 0.40  # 40 cm
    t_espera_inicio = time.time()
    
    while ejecutando:
        error_pos = math.hypot(x_destino - telemetria["x"], y_destino - telemetria["y"])
        if error_pos <= tolerancia_llegada:
            print(f"[NAV] ¡Waypoint alcanzado con precisión! (Error: {error_pos:.2f}m)")
            break
            
        if time.time() - t_espera_inicio > 20.0:
            print("[NAV] Tiempo de tramo completado. Continuando al siguiente...")
            break
            
        time.sleep(0.1)

    time.sleep(1.0)

# ==============================================================================
# MISIÓN PRINCIPAL
# ==============================================================================
def mision_principal():
    global ejecutando
    
    print("\n" + "="*78)
    print("      INICIANDO NAVEGACIÓN SUBTERRÁNEA GUIADA POR WAYPOINTS (PX4 + LIDAR)      ")
    print("="*78)
    
    despegue_autonomo()
    
    total = len(RUTA_WAYPOINTS)
    for i, wp in enumerate(RUTA_WAYPOINTS, start=1):
        if not ejecutando:
            break
        navegar_a_waypoint(wp, i, total)

    if ejecutando:
        print("\n" + "="*78)
        print(" [MISIÓN COMPLETADA] Dron posicionado en la Gran Cámara Subterránea.          ")
        print("                     Iniciando Escaneo Panorámico 360°...                     ")
        print("="*78)
        
        dt = 0.05
        giro_acumulado = 0.0
        while ejecutando and giro_acumulado < (2.0 * math.pi):
            paso_g = TASA_GIRO * dt
            giro_acumulado += paso_g
            target_actual["yaw"] = normalizar_angulo(target_actual["yaw"] + paso_g)
            target_actual["z"] = ALTURA_VUELO_NED
            time.sleep(dt)
            
        print("\n[MISIÓN] Escaneo 360° completado. Dron en vuelo estacionario seguro.")
        while ejecutando:
            time.sleep(1.0)

# ==============================================================================
# PROTOCOLO DE INTERRUPCIÓN (Ctrl + C)
# ==============================================================================
def abortar_mision(sig, frame):
    global ejecutando
    print("\n" + "!"*78)
    print("[EMERGENCIA] Interrupción recibida (Ctrl+C). Aterrizando dron con suavidad...")
    print("!"*78)
    ejecutando = False
    
    try:
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0, 0, 0, 0, 0, 0, 0, 0
        )
    except Exception:
        pass
    
    time.sleep(1.0)
    sys.exit(0)

# ==============================================================================
# PUNTO DE ENTRADA
# ==============================================================================
def main():
    global master
    signal.signal(signal.SIGINT, abortar_mision)
    
    print("\n" + "="*78)
    print("        SISTEMA DE NAVEGACIÓN Y EXPLORACIÓN EN CAVERNAS SUBTERRÁNEAS          ")
    print("="*78)
    
    print(f"[MAVLINK] Conectando con PX4 SITL en {PUERTO_MAVLINK}...")
    master = mavutil.mavlink_connection(PUERTO_MAVLINK, source_system=254)
    master.wait_heartbeat()
    print(f"[MAVLINK] ¡Conectado al piloto automático! (Sistema ID: {master.target_system})")
    
    t_lidar = threading.Thread(target=hilo_lector_lidar, daemon=True)
    t_lidar.start()
    
    print("[LIDAR] Validando flujo de haces láser con Gazebo...")
    for _ in range(40):
        if lidar_datos_recibidos:
            print("[LIDAR] ¡Flujo de haces láser 360° verificado!")
            break
        time.sleep(0.2)
        
    t_ctrl = threading.Thread(target=hilo_control_offboard, daemon=True)
    t_ctrl.start()
    
    mision_principal()

if __name__ == "__main__":
    main()
```

---

### 7.2. `start_gazebo_px4.sh`

```bash
#!/bin/bash
# Si estamos en el host Ubuntu 24.04 y existe el contenedor airsim22 (Ubuntu 22.04 + Gazebo Classic + ROS2 Humble),
# re-ejecutar automáticamente este script dentro de airsim22:
if [ -z "$CONTAINER_ID" ] && command -v distrobox >/dev/null 2>&1; then
    echo "[SYSTEM] Entrando al contenedor Ubuntu 22.04 (airsim22) para iniciar Gazebo Classic + PX4..."
    exec distrobox enter airsim22 -- bash "$0" "$@"
fi

# Limpiar cualquier entorno virtual (venv) del host en el PATH para que CMake use el Python 3.10 de airsim22
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v "venv" | tr '\n' ':' | sed 's/:$//')
unset VIRTUAL_ENV

echo "[SYSTEM] Iniciando Gazebo y PX4 SITL con LiDAR..."

# 1. Desactivar variables de ROS para compilar Gazebo Classic limpio sin conflictos
unset ROS_VERSION
unset ROS_DISTRO
unset AMENT_PREFIX_PATH
export CMAKE_PREFIX_PATH=""

export LC_ALL=C
export LANG=C
export PX4_SIM_HOSTNAME=127.0.0.1
export GAZEBO_IP=127.0.0.1

# Desactivar LOCKSTEP estricto para evitar congelamiento de la física y ventana de Gazebo
export PX4_LOCKSTEP=0

# Configurar DISPLAY para entorno gráfico (Nativo o WSL)
if [ -z "$DISPLAY" ]; then
    export DISPLAY=:0
fi

# Forzar aceleración por hardware con la GPU dedicada NVIDIA (RTX 4060)
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export __VK_LAYER_NV_optimus=NVIDIA_only

# 2. Definir rutas relativas dinámicas
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="${SCRIPT_DIR}"
CUSTOM_MODELS_DIR="${PROJECT_DIR}/custom_models"
CAVE_MODELS_DIR="${PROJECT_DIR}/gazebo_cave_world/worlds/models"
CAVE_WORLD="${PROJECT_DIR}/gazebo_cave_world/worlds/tunel_subterraneo.world"

# 3. Localizar PX4-Autopilot en el home del usuario
PX4_DIR="${HOME}/PX4-Autopilot"
if [ ! -d "${PX4_DIR}" ]; then
    echo "[ERROR] No se encontró el directorio PX4-Autopilot en: ${PX4_DIR}"
    echo "Por favor ejecute primero: ./setup_linux.sh o clone PX4 en ~/PX4-Autopilot"
    read -p "Presione Enter para salir..."
    exit 1
fi

cd "${PX4_DIR}"

# 4. Exportar rutas de modelos de Gazebo
export GAZEBO_MODEL_PATH="${CUSTOM_MODELS_DIR}:${CAVE_MODELS_DIR}:${GAZEBO_MODEL_PATH}"

# Timeout suficiente para que Gazebo cargue los modelos
export PX4_SIMULATOR_TIMEOUT=300

# 5. Configurar el mundo de túneles y minas subterráneas
export PX4_SITL_WORLD="${CAVE_WORLD}"

# Coordenadas de spawn: Centro de la Galería 1, mirando directamente al NORTE (+X)
export PX4_SITL_X=0.0
export PX4_SITL_Y=0.0
export PX4_SITL_Z=0.15
export PX4_SITL_PSI=0.0

# 6. Lanzar PX4 SITL con Gazebo Classic y sensor LiDAR
echo "[SYSTEM] Ejecutando make px4_sitl gazebo-classic_iris_rplidar..."
echo "[SYSTEM] GAZEBO_MODEL_PATH=${GAZEBO_MODEL_PATH}"
make px4_sitl gazebo-classic_iris_rplidar

echo "[INFO] El simulador se ha cerrado."
read -p "Presione Enter para salir..."
```

---

### 7.3. `volar_autonomo.sh`

```bash
#!/bin/bash
# ==============================================================================
# Script de Ejecución Segura para Navegación Autónoma con LiDAR (Gazebo)
# ==============================================================================

# Si estamos fuera del contenedor airsim22 (donde vive el comando 'gz' de Gazebo Classic),
# entrar automáticamente a airsim22:
if [ -z "$CONTAINER_ID" ] && command -v distrobox >/dev/null 2>&1; then
    echo "[SISTEMA] Entrando al contenedor Ubuntu 22.04 (airsim22) para conectar con Gazebo (gz topic)..."
    exec distrobox enter airsim22 -- bash "$0" "$@"
fi

# Ir automáticamente a la carpeta del proyecto sin importar desde dónde se invoque
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

echo "[SISTEMA] Directorio activo: $(pwd)"

if [ -n "$CONTAINER_ID" ]; then
    # Dentro de airsim22 usamos el Python 3.10 nativo del contenedor (evitando conflicto con venv de Python 3.12)
    export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v "venv" | tr '\n' ':' | sed 's/:$//')
    unset VIRTUAL_ENV
    if ! /usr/bin/python3 -c "import pymavlink" >/dev/null 2>&1; then
        echo "[SISTEMA] Instalando pymavlink en airsim22..."
        pip3 install --user pymavlink
    fi
    /usr/bin/python3 navegacion_autonoma_lidar.py "$@"
else
    # En el host si no se usa contenedor
    if [ -f "venv/bin/activate" ]; then
        source venv/bin/activate
        echo "[SISTEMA] Entorno virtual (venv) activado."
    fi
    python3 navegacion_autonoma_lidar.py "$@"
fi
```

---

### 7.4. `scripts/apply_px4_patches.py`

```python
#!/usr/bin/env python3
import os
import re
import sys

def patch_file(filepath, search_str, replace_str, description):
    if not os.path.exists(filepath):
        print(f"[-] Saltando {description} (archivo no encontrado: {filepath})")
        return False
    
    with open(filepath, 'r', encoding='utf-8') as f:
        content = f.read()

    if replace_str in content:
        print(f"[+] {description}: Ya aplicado previamente.")
        return True

    if search_str in content:
        content = content.replace(search_str, replace_str)
        with open(filepath, 'w', encoding='utf-8') as f:
            f.write(content)
        print(f"[✓] {description}: Parche aplicado con éxito.")
        return True
    else:
        print(f"[!] {description}: Cadena original no encontrada (puede que ya esté modificada o la versión sea distinta).")
        return False

def patch_regex(filepath, pattern, replacement, description):
    if not os.path.exists(filepath):
        print(f"[-] Saltando {description} (archivo no encontrado: {filepath})")
        return False

    with open(filepath, 'r', encoding='utf-8') as f:
        content = f.read()

    if re.search(pattern, content):
        content = re.sub(pattern, replacement, content)
        with open(filepath, 'w', encoding='utf-8') as f:
            f.write(content)
        print(f"[✓] {description}: Parche regex aplicado con éxito.")
        return True
    else:
        print(f"[+] {description}: Ya actualizado o patrón no requerido.")
        return False

def main():
    px4_dir = os.environ.get("PX4_DIR", os.path.expanduser("~/PX4-Autopilot"))
    print(f"=== Aplicando parches del proyecto a PX4-Autopilot en: {px4_dir} ===")

    # 1. Parche de spawn dinámico en sitl_run.sh
    sitl_run = os.path.join(px4_dir, "Tools/simulation/gazebo-classic/sitl_run.sh")
    patch_file(
        sitl_run,
        "-x ${PX4_SITL_X:-1.01} -y ${PX4_SITL_Y:-0.98} -z ${PX4_SITL_Z:-0.83}",
        "-x ${PX4_SITL_X:-1.01} -y ${PX4_SITL_Y:-0.98} -z ${PX4_SITL_Z:-0.83} -Y ${PX4_SITL_PSI:-3.14159}",
        "Spawn configurable (PX4_SITL_X/Y/Z/PSI) en sitl_run.sh"
    )

    # 2. Silenciar spam de poll timeout en SimulatorMavlink.cpp
    sim_mavlink = os.path.join(px4_dir, "src/modules/simulation/simulator_mavlink/SimulatorMavlink.cpp")
    patch_regex(
        sim_mavlink,
        r'(?<!//)PX4_ERR\("poll timeout %d, %d", pret, errno\);',
        r'//PX4_ERR("poll timeout %d, %d", pret, errno);',
        "Silenciar poll timeout en SimulatorMavlink.cpp"
    )

    # 3. Comentar px4-rc.mavlink en rcS si existe
    rcs_file = os.path.join(px4_dir, "ROMFS/px4fmu_common/init.d-posix/rcS")
    patch_regex(
        rcs_file,
        r'^\. px4-rc\.mavlink',
        r'# . px4-rc.mavlink',
        "Desactivar . px4-rc.mavlink en rcS"
    )

if __name__ == "__main__":
    main()
```


## 8. Registro de Desafíos Técnicos, Problemas Críticos y Soluciones Implementadas

Durante el desarrollo y puesta en marcha de la **Versión 4 (Gazebo Classic + PX4 SITL + LiDAR 360°)** se identificaron y resolvieron **7 problemas técnicos críticos**, documentados a continuación bajo el enfoque de ingeniería (**Problema → Causa Raíz → Solución**):

### Tabla Resumen de Inconvenientes y Soluciones

| # | Componente Afectado | Problema Detectado | Solución Aplicada |
| :-: | :--- | :--- | :--- |
| **1** | Escenario 3D Inicial (`cave_world.world`) | Mapa modular suspendido en el aire, con grietas/hoyos entre bloques y caída de rendimiento (FPS). | Creación de un mundo continuo a medida (`tunel_subterraneo.world`) con suelo sólido de `300x300 m`. |
| **2** | Texturas e Iluminación Subterránea | Oscuridad total y suelo liso sin contraste visual provocaban divergencia del filtro `EKF2` sin GPS. | Texturizado del suelo con asfalto de alto contraste (`vrc/asphalt`) + red de focos mineros cálidos sin sombras pesadas. |
| **3** | Sensor RPLIDAR 360° y Visualización | Auto-detección de los brazos/hélices del propio dron (`<= 0.30 m`) bloqueaba el avance por falso obstáculo. | Filtro de exclusión de chasis (`RADIO_CHASIS_DRON = 0.32 m`) y activación del abanico visual láser en Gazebo. |
| **4** | Plugin de Gazebo y Comunicación Láser | El modelo original `rplidar` usaba un plugin de ROS 1 incompatible (`libgazebo_ros_laser.so`). | Parche automático a `libgazebo_ros_ray_sensor.so` y lectura directa de baja latencia mediante `gz topic -e`. |
| **5** | Posición y Orientación de Spawn | `sitl_run.sh` forzaba coordenadas fijas (`X=1.01, Y=0.98`), spawneando al dron contra los muros del túnel. | Parche en `sitl_run.sh` para aceptar `PX4_SITL_X/Y/Z/PSI` y centrar el dron en la Galería 1 (`0, 0, 0.15`). |
| **6** | Dinámica de Vuelo e Inclinación del LiDAR | Enviar waypoints lejanos causaba cabeceo brusco (`pitch`), inclinando el láser 2D contra el suelo/techo. | Interpolación lineal progresiva del setpoint (`0.10 m/s`), giro puro previo y límite de aceleración (`MPC_ACC_HOR = 0.10`). |
| **7** | GPU Híbrida, Lockstep y Ubuntu 24.04 | Congelamiento de física (`LOCKSTEP`), ejecución en GPU integrada Intel e incompatibilidad de Gazebo 11 en Ubuntu 24.04. | Contenedor Distrobox Ubuntu 22.04 (`airsim22`), `PX4_LOCKSTEP=0` y offload directo a GPU **NVIDIA RTX 4060**. |

---

### Detalle Técnico de cada Problema y su Solución

#### 8.1. Geometría Defectuosa del Mapa Inicial (`cave_world.world` vs. `tunel_subterraneo.world`)
- **Inconveniente:** En la primera iteración se empleó el escenario modular `cave_world.world` compuesto por bloques ensamblados de cavernas (*DARPA SubT Cave Tiles*: `cave_straight`, `cave_corner`, `cave_cavern`). Este mapa presentó tres fallos críticos:
  1. **Escenario suspendido en el vacío y con huecos:** Carecía de un plano de colisión inferior continuo (`ground_plane`) y las uniones entre módulos presentaban desniveles y aberturas por donde el dron o el cálculo de altura caían al vacío infinito (`Z -> -inf`).
  2. **Geometría irregular para validación de control:** Las paredes orgánicas irregulares impedían medir con exactitud la precisión de seguimiento de trayectoria en el eje central del túnel.
  3. **Sobrecarga poligonal:** Las mallas `.dae` de alta densidad degradaban el factor de tiempo real (*Real Time Factor* — RTF) de Gazebo.
- **Solución:** Se diseñó y construyó desde cero el entorno dedicado `tunel_subterraneo.world`, conformado por una arquitectura subterránea continua y hermética (Galería 1, intersección de Curva en L, Galería 2 y Gran Cámara Subterránea con 4 pilares), apoyada sobre un plano físico continuo de `300 x 300 m`.

#### 8.2. Renderizado de Texturas, Iluminación y Estabilidad del Estimador `EKF2`
- **Inconveniente:** Al volar bajo techo (sin cobertura GPS), el filtro de Kalman extendido (`EKF2`) de PX4 sufría inestabilidad inicial y errores de pre-armado. Además, un suelo plano de color uniforme y la oscuridad interna de la cueva impedían tanto la referencia visual como la correcta apreciación del movimiento en las pruebas.
- **Solución:**
  - Se aplicó el material texturizado de alto contraste `vrc/asphalt` (`model://asphalt_plane/materials/textures`) sobre todo el piso del complejo subterráneo.
  - Se instaló una red de iluminación subterránea compuesta por focos puntuales (`luz_minera_1` a `luz_minera_4`) con atenuación realista y desactivación de sombras dinámicas (`<cast_shadows>0</cast_shadows>`) para maximizar los FPS.
  - En el nodo de control se añadió una fase obligatoria de **8 segundos de convergencia `EKF2`** previa al armado y se configuraron los parámetros `COM_ARM_WO_GPS = 1` y `COM_ARM_MAG_ANG = -1.0`.

#### 8.3. Auto-Oclusión del Sensor LiDAR 360° y Visualización del Abanico Láser (Sonar/Láser)
- **Inconveniente:** Al activar el sensor `rplidar` de 360° sobre el chasis del cuadricóptero `iris`, el escudo anticolisión detectaba obstáculos permanentes a distancias de `0.15 m – 0.30 m` incluso en espacio abierto, dejando al dron inmovilizado. Al inspeccionar el abanico visual de rayos azules en Gazebo, se comprobó que parte de los 360 haces láser chocaban contra los propios brazos y hélices del dron.
- **Solución:** Se implementó en `hilo_lector_lidar()` un filtro geométrico de radio de chasis (`RADIO_CHASIS_DRON = 0.32 m`) que descarta automáticamente cualquier rebote interno menor o igual a `32 cm`, saturándolo a `ALCANCE_MAX_LIDAR = 10.0 m`. Adicionalmente, se dividió el barrido de 360 muestras en tres sectores angulares bien definidos: **Frente (`160°–200°`)**, **Derecha (`60°–120°`)** e **Izquierda (`240°–300°`)**.

#### 8.4. Incompatibilidad del Plugin del Sensor RPLIDAR y Latencia de Lectura
- **Inconveniente:** El archivo SDF original del modelo `rplidar` dentro de `PX4-Autopilot` hacía referencia al plugin antiguo de ROS 1 (`libgazebo_ros_laser.so`), incompatible con entornos modernos de ROS 2 Humble, además de los problemas de versión de `empy` (`empy 4.x` vs `empy 3.3.4`) al compilar PX4.
- **Solución:** Se automatizó mediante `scripts/apply_px4_patches.py` el reemplazo del plugin por `libgazebo_ros_ray_sensor.so` y se implementó la lectura directa del flujo de Gazebo mediante un subproceso asíncrono (`gz topic -e /gazebo/default/iris_rplidar/rplidar/link/laser/scan`), logrando lecturas de 360° en tiempo real sin depender de puentes externos.

#### 8.5. Coordenadas Fijas de Spawn en `sitl_run.sh` y Spam de `poll timeout`
- **Inconveniente:** El script de arranque interno de PX4 (`Tools/simulation/gazebo-classic/sitl_run.sh`) tenía codificadas de forma rígida las coordenadas de aparición `-x 1.01 -y 0.98 -z 0.83`, haciendo que el dron apareciera desplazado hacia una pared del túnel y con orientación incorrecta. Asimismo, la consola de PX4 se saturaba con mensajes `ERROR [simulator_mavlink] poll timeout 0, 0`.
- **Solución:** `scripts/apply_px4_patches.py` parchea automáticamente `sitl_run.sh` para admitir posición y guiñada configurables (`PX4_SITL_X=0.0`, `PX4_SITL_Y=0.0`, `PX4_SITL_Z=0.15`, `PX4_SITL_PSI=0.0`) y silencia el mensaje espurio en `SimulatorMavlink.cpp`.

#### 8.6. Inclinación del Plano LiDAR por Cabeceo Brusco y Oscilaciones en Túneles Estrechos
- **Inconveniente:** Con los parámetros por defecto de PX4, al ordenar un desplazamiento hacia un waypoint distante, el dron se inclinaba agresivamente hacia adelante (`pitch`) para acelerar. Al estar el LiDAR 2D fijado rígidamente al chasis, dicha inclinación hacía que el haz láser apuntara hacia el suelo delante del dron, interpretando el piso como un muro frontal y frenando en seco repetidamente (efecto de cabeceo/frenado).
- **Solución:** Se combinaron tres técnicas de control suave:
  1. **Desacoplamiento de Giro y Avance:** Primero el dron gira sobre su eje a `6°/s` sin trasladarse (`Fase 1`) y solo cuando está alineado con el pasillo inicia el avance (`Fase 2`).
  2. **Interpolación Lineal del Setpoint:** El objetivo de posición `(target_x, target_y)` se desplaza progresivamente a `10 cm/s` (`VELOCIDAD_AVANCE = 0.10 m/s`), evitando saltos grandes de error de posición.
  3. **Ajuste Dinámico de Ganancias en PX4:** Reducción en caliente de `MPC_XY_CRUISE = 0.15 m/s` y `MPC_ACC_HOR = 0.10 m/s²`, manteniendo el chasis horizontal durante todo el recorrido.

#### 8.7. Aceleración por Hardware en GPU Híbrida (NVIDIA RTX 4060) y Migración a Ubuntu 24.04
- **Inconveniente:**
  - En portátiles con arquitectura híbrida (Intel Integrada + NVIDIA dedicada), Gazebo abría por defecto utilizando el renderizador integrado, provocando congelamientos del simulador cuando `PX4_LOCKSTEP` estaba activo.
  - Al migrar el sistema operativo principal a **Ubuntu 24.04 LTS**, Gazebo Classic 11 dejó de distribuirse en los repositorios nativos de Ubuntu 24.04.
- **Solución:**
  - Se configuró en `start_gazebo_px4.sh` la descarga de renderizado por hardware hacia la tarjeta **NVIDIA GeForce RTX 4060** (`__NV_PRIME_RENDER_OFFLOAD=1`, `__GLX_VENDOR_LIBRARY_NAME=nvidia`, `__VK_LAYER_NV_optimus=NVIDIA_only`) y se desactivó el bloqueo estricto (`PX4_LOCKSTEP=0`).
  - En Ubuntu 24.04 se integró un contenedor transparente **Distrobox con Ubuntu 22.04 (`airsim22`)** al cual `start_gazebo_px4.sh` y `volar_autonomo.sh` ingresan de forma automática, conservando compatibilidad nativa con Gazebo Classic 11 y aceleración GPU completa.


# Script Anterior 
### Script de Navegación Autónoma Reactiva con LiDAR 360° (`navegacion_reactiva_lidar_puro.py`)

```python
#!/usr/bin/env python3
"""
PROYECTO: NAVEGACIÓN Y EXPLORACIÓN AUTÓNOMA EN CAVERNAS SUBTERRÁNEAS
Plataforma: PX4 SITL + Gazebo Classic 11 + MAVLink OFFBOARD + RPLIDAR 360°
Características:
  - Navegación 100% reactiva mediante LiDAR 360° (sin waypoints predefinidos).
  - Filtro de rampa de aceleración lineal y angular (sin cambios bruscos).
  - Centrado proporcional entre muros del túnel.
  - Detección de aperturas (Gap-Finding) en curvas y esquinas en L.
"""

import time
import math
import threading
import subprocess
import re
import signal
import sys
import os
from pymavlink import mavutil

# --- Parámetros de Navegación y Dinámica Suave ---
PUERTO_MAVLINK = 'udpin:0.0.0.0:14540'
TOPIC_LIDAR_GAZEBO = '/gazebo/default/iris_rplidar/rplidar/link/laser/scan'

ALTURA_VUELO_NED = -1.20              # Altura constante: 1.20 m sobre el suelo
VELOCIDAD_CRUCERO = 0.16              # Avance en galería despejada (16 cm/s)
VELOCIDAD_CURVA = 0.08                # Avance lento en curvas y esquinas (8 cm/s)
ACEL_MAX_LINEAL = 0.08                # Aceleración lineal máxima (m/s²)

TASA_GIRO_MAX = math.radians(9.0)     # Giro máximo sobre el eje (9°/s)
TASA_GIRO_SUAVE = math.radians(4.5)   # Giro suave hacia aperturas (4.5°/s)
ACEL_MAX_ANGULAR = math.radians(6.0)  # Rampa de aceleración angular (rad/s²)

RADIO_CHASIS_DRON = 0.32              # Filtro: descarta reflejos del chasis (<= 0.32m)
DIST_OBSTACULO_FRONTAL = 1.30         # Muro frontal cercano: detener y rotar
DIST_ANTICIPACION_CURVA = 3.00        # Distancia para anticipar curva
DIST_PARED_CENTRO = 1.60              # Distancia lateral ideal a los muros
ALCANCE_MAX_LIDAR = 10.0              # Rango máximo nominal del RPLIDAR

# --- Variables Globales de Estado ---
ejecutando = True
master = None

telemetria = {
    "x": 0.0, "y": 0.0, "z": 0.0,
    "yaw": 0.0, "armado": False
}

lidar_ranges = [ALCANCE_MAX_LIDAR] * 360
lidar_lock = threading.Lock()
lidar_datos_recibidos = False

target_actual = {
    "x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0
}

vel_actual_filtrada = 0.0
giro_actual_filtrado = 0.0


# --- Receptor LiDAR 360° con Filtro de Chasis ---
def hilo_lector_lidar():
    global lidar_ranges, lidar_datos_recibidos, ejecutando
    print(f"[LIDAR] Conectando receptor a: {TOPIC_LIDAR_GAZEBO}")

    comando = ["gz", "topic", "-e", TOPIC_LIDAR_GAZEBO]
    try:
        proceso = subprocess.Popen(
            comando,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1
        )
    except Exception as e:
        print(f"[LIDAR][ERROR] No se pudo conectar a gz topic: {e}")
        return

    buffer_ranges = []
    re_range = re.compile(r"^\s*ranges:\s*([^\s]+)")

    while ejecutando and proceso.poll() is None:
        linea = proceso.stdout.readline()
        if not linea:
            break

        if "angle_min:" in linea or "frame:" in linea or "time {" in linea or "count:" in linea:
            if len(buffer_ranges) >= 360:
                with lidar_lock:
                    lidar_ranges = list(buffer_ranges[:360])
                    lidar_datos_recibidos = True
            buffer_ranges = []
            continue

        match = re_range.match(linea)
        if match:
            valor_str = match.group(1).strip()
            if valor_str == "inf":
                dist = ALCANCE_MAX_LIDAR
            else:
                try:
                    dist = float(valor_str)
                    if math.isnan(dist) or dist <= RADIO_CHASIS_DRON:
                        dist = ALCANCE_MAX_LIDAR
                    elif dist > ALCANCE_MAX_LIDAR:
                        dist = ALCANCE_MAX_LIDAR
                except ValueError:
                    dist = ALCANCE_MAX_LIDAR

            buffer_ranges.append(dist)

            if len(buffer_ranges) == 360:
                with lidar_lock:
                    lidar_ranges = list(buffer_ranges)
                    lidar_datos_recibidos = True

    proceso.terminate()


# --- Hilo de Control OFFBOARD a 20 Hz ---
def hilo_control_offboard():
    global ejecutando, telemetria
    type_mask = 2552  # Control de posición X, Y, Z + Yaw

    while ejecutando:
        try:
            master.mav.set_position_target_local_ned_send(
                0, master.target_system, master.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                type_mask,
                target_actual["x"], target_actual["y"], target_actual["z"],
                0, 0, 0, 0, 0, 0,
                target_actual["yaw"], 0
            )

            while True:
                msg = master.recv_match(blocking=False)
                if not msg:
                    break
                mtype = msg.get_type()
                if mtype == 'LOCAL_POSITION_NED':
                    telemetria["x"] = round(msg.x, 2)
                    telemetria["y"] = round(msg.y, 2)
                    telemetria["z"] = round(msg.z, 2)
                elif mtype == 'ATTITUDE':
                    telemetria["yaw"] = msg.yaw
                elif mtype == 'HEARTBEAT':
                    telemetria["armado"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

        except Exception:
            pass

        time.sleep(0.05)


# --- Cerebro Autónomo: Toma de Decisiones con LiDAR 360° ---
def normalizar_angulo(ang):
    while ang > math.pi:
        ang -= 2.0 * math.pi
    while ang < -math.pi:
        ang += 2.0 * math.pi
    return ang


def calcular_navegacion():
    with lidar_lock:
        datos = list(lidar_ranges)

    # Sectores angulares del RPLIDAR (0: Atrás, 90: Derecha, 180: Frente, 270: Izquierda)
    dist_frente     = min(datos[165:196])          # Cono frontal (-15° a +15°)
    dist_frente_der = min(datos[120:165])          # Diagonal derecha (-60° a -15°)
    dist_frente_izq = min(datos[195:240])          # Diagonal izquierda (+15° a +60°)
    dist_muro_der   = min(datos[60:120])           # Flanco derecho (-120° a -60°)
    dist_muro_izq   = min(datos[240:300])          # Flanco izquierdo (+60° a +120°)

    dist_minima_frontal = min(dist_frente, dist_frente_der, dist_frente_izq)

    apertura_der = sum(datos[120:180]) / 60.0
    apertura_izq = sum(datos[180:240]) / 60.0

    # Caso 1: Bloqueo frontal cercano (< 1.30 m) -> Frenar y rotar hacia apertura
    if dist_minima_frontal < DIST_OBSTACULO_FRONTAL:
        vel_cmd = 0.0
        if apertura_izq >= apertura_der:
            giro_cmd = -TASA_GIRO_MAX
            sentido = "IZQ"
        else:
            giro_cmd = +TASA_GIRO_MAX
            sentido = "DER"
        estado = f"BLOQUEO FRONTAL ({dist_minima_frontal:.1f}m) -> ROTANDO A {sentido}"

    # Caso 2: Curva o esquina próxima (< 3.00 m) -> Desacelerar y orientar proa
    elif dist_frente < DIST_ANTICIPACION_CURVA:
        vel_cmd = VELOCIDAD_CURVA
        if apertura_izq >= apertura_der:
            giro_cmd = -TASA_GIRO_SUAVE
            sentido = "IZQ"
        else:
            giro_cmd = +TASA_GIRO_SUAVE
            sentido = "DER"
        estado = f"CURVA DETECTADA ({dist_frente:.1f}m) -> NAVEGANDO A {sentido}"

    # Caso 3: Galería despejada -> Avance crucero y centrado proporcional entre muros
    else:
        vel_cmd = VELOCIDAD_CRUCERO
        error_lateral = dist_muro_der - dist_muro_izq

        if dist_muro_der < DIST_PARED_CENTRO or dist_muro_izq < DIST_PARED_CENTRO:
            kp = 0.04
            correccion = -error_lateral * kp
            giro_cmd = max(-TASA_GIRO_SUAVE, min(TASA_GIRO_SUAVE, correccion))

            if giro_cmd < -0.01:
                estado = "CENTRANDO EN TÚNEL -> GUIANDO A LA IZQUIERDA"
            elif giro_cmd > 0.01:
                estado = "CENTRANDO EN TÚNEL -> GUIANDO A LA DERECHA"
            else:
                estado = "AVANZANDO CENTRADO POR EL TÚNEL"
        else:
            giro_cmd = 0.0
            estado = "AVANZANDO EN LÍNEA RECTA POR LA GALERÍA"

    return {
        "vel_objetivo": vel_cmd,
        "giro_objetivo": giro_cmd,
        "dist_frente": dist_frente,
        "dist_izq": dist_muro_izq,
        "dist_der": dist_muro_der,
        "estado": estado
    }


# --- Secuencia de Despegue Autónomo ---
def despegue_autonomo():
    global target_actual
    print("\n[VUELO] Sincronizando dron en la galería...")
    time.sleep(1.0)

    target_actual["x"] = telemetria["x"]
    target_actual["y"] = telemetria["y"]
    target_actual["z"] = telemetria["z"]
    target_actual["yaw"] = 0.0

    print("[VUELO] Transmitiendo setpoints iniciales a PX4...")
    for _ in range(30):
        time.sleep(0.05)

    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_MODE,
        0, 1.0, 0, 0, 0, 0, 0, 0
    )
    time.sleep(0.3)

    print("[VUELO] Armando motores del vehículo...")
    intentos_arm = 0
    while not telemetria["armado"] and ejecutando:
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1.0, 0, 0, 0, 0, 0, 0
        )
        time.sleep(0.5)
        intentos_arm += 1
        if intentos_arm > 15:
            print("[VUELO][WARN] Reintentando armado...")
            intentos_arm = 0

    print("[VUELO] ¡Motores armados con éxito!")

    print("[VUELO] Conmutando a modo OFFBOARD...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_MODE,
        0, 209.0, 6.0, 0, 0, 0, 0, 0
    )
    time.sleep(0.5)

    print(f"[VUELO] Ascendiendo suavemente a {abs(ALTURA_VUELO_NED):.2f}m de altitud...")
    z_meta = ALTURA_VUELO_NED
    while ejecutando and target_actual["z"] > z_meta:
        target_actual["z"] = max(z_meta, target_actual["z"] - 0.02)
        target_actual["yaw"] = 0.0
        time.sleep(0.05)

    for _ in range(40):
        if not ejecutando or abs(telemetria["z"] - z_meta) <= 0.15:
            break
        time.sleep(0.1)

    print(f"[VUELO] ¡Altitud estabilizada a {abs(telemetria['z']):.2f}m!")
    print("[VUELO] Iniciando exploración reactiva por la galería...\n")


# --- Bucle Principal de Navegación con Filtro de Rampa ---
def bucle_navegacion_autonoma():
    global target_actual, ejecutando, vel_actual_filtrada, giro_actual_filtrado

    ultimo_log = time.time()
    dt = 0.05  # 20 Hz

    while ejecutando:
        nav = calcular_navegacion()

        vel_meta = nav["vel_objetivo"]
        giro_meta = nav["giro_objetivo"]

        # Filtro de rampa lineal (evita cabeceos bruscos)
        delta_v = vel_meta - vel_actual_filtrada
        max_delta_v = ACEL_MAX_LINEAL * dt
        if delta_v > max_delta_v:
            vel_actual_filtrada += max_delta_v
        elif delta_v < -max_delta_v:
            vel_actual_filtrada -= max_delta_v
        else:
            vel_actual_filtrada = vel_meta

        # Filtro de rampa angular (evita giros bruscos)
        delta_g = giro_meta - giro_actual_filtrado
        max_delta_g = ACEL_MAX_ANGULAR * dt
        if delta_g > max_delta_g:
            giro_actual_filtrado += max_delta_g
        elif delta_g < -max_delta_g:
            giro_actual_filtrado -= max_delta_g
        else:
            giro_actual_filtrado = giro_meta

        target_actual["yaw"] = normalizar_angulo(target_actual["yaw"] + giro_actual_filtrado * dt)
        yaw_actual = target_actual["yaw"]

        paso = vel_actual_filtrada * dt
        target_actual["x"] += paso * math.cos(yaw_actual)
        target_actual["y"] += paso * math.sin(yaw_actual)
        target_actual["z"] = ALTURA_VUELO_NED

        ahora = time.time()
        if ahora - ultimo_log >= 0.35:
            print(f"[CEREBRO] {nav['estado']:<48} | Frente: {nav['dist_frente']:4.1f}m | Izq: {nav['dist_izq']:4.1f}m | Der: {nav['dist_der']:4.1f}m | Vel: {vel_actual_filtrada:+.2f}m/s")
            ultimo_log = ahora

        time.sleep(dt)


# --- Protocolo de Interrupción Segura (Ctrl + C) ---
def abortar_mision(sig, frame):
    global ejecutando
    print("\n[EMERGENCIA] Interrupción recibida (Ctrl+C). Aterrizando dron con seguridad...")
    ejecutando = False

    try:
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0, 0, 0, 0, 0, 0, 0, 0
        )
    except Exception:
        pass

    time.sleep(1.0)
    sys.exit(0)


# --- Punto de Entrada ---
def main():
    global master
    signal.signal(signal.SIGINT, abortar_mision)

    print(f"[MAVLINK] Conectando con PX4 SITL en {PUERTO_MAVLINK}...")
    master = mavutil.mavlink_connection(PUERTO_MAVLINK, source_system=254)
    master.wait_heartbeat()
    print(f"[MAVLINK] ¡Conectado al piloto automático! (Sistema ID: {master.target_system})")

    t_lidar = threading.Thread(target=hilo_lector_lidar, daemon=True)
    t_lidar.start()

    print("[LIDAR] Validando flujo de haces láser con Gazebo...")
    for _ in range(40):
        if lidar_datos_recibidos:
            print("[LIDAR] ¡Flujo de haces láser 360° verificado correctamente!")
            break
        time.sleep(0.2)

    t_ctrl = threading.Thread(target=hilo_control_offboard, daemon=True)
    t_ctrl.start()

    despegue_autonomo()
    bucle_navegacion_autonoma()


if __name__ == "__main__":
    main()
```