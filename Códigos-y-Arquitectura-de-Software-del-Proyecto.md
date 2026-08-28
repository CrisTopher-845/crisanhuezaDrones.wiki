## 1. Contexto y Propósito de la Transición
En las fases iniciales de simulación y pruebas, el control del vehículo aéreo no tripulado (UAV) se gestionó mediante **QGroundControl (QGC)**, una estación de control terrestre (GCS) basada en una Interfaz Gráfica de Usuario (GUI). Aunque esta herramienta es ideal para operaciones manuales y validación rápida, el alcance del proyecto requirió migrar hacia un entorno de ejecución programático basado en Python.

El propósito de esta transición fue eliminar la dependencia de la intervención humana en la planificación de rutas, permitiendo que el dron ejecute misiones de manera autónoma, escalable y capaz de reaccionar dinámicamente a los datos del entorno.

---

## 2. Análisis del Entorno Visual: QGroundControl
QGroundControl se utilizó para las primeras simulaciones debido a su accesibilidad y diseño visual.

* **Metodología:** La planificación de misiones se realiza mediante la colocación manual de waypoints (puntos de ruta) sobre un mapa interactivo.
* **Ventajas:** Curva de aprendizaje baja, excelente representación espacial y telemetría visual inmediata.

### Limitaciones para el proyecto:
* **Rigidez:** Las misiones son estáticas; una vez cargado el plan de vuelo, es difícil alterar la ruta de forma automatizada basándose en variables externas.
* **Intervención Manual:** Requiere que un operador interactúe con la interfaz para cada vuelo.
* **Aislamiento de Datos:** Dificulta la ingesta de telemetría en tiempo real hacia otros scripts u bases de datos personalizadas para su posterior análisis.

---

## 3. Justificación del Enfoque Programático: Python
La implementación de scripts en Python transforma al dron de un simple vehículo teledirigido a un nodo de un sistema informático complejo.

* **Automatización Total:** Permite la ejecución de misiones de principio a fin (armado, despegue, recorrido y aterrizaje) ejecutando un solo script, garantizando una repetibilidad milimétrica en las simulaciones.
* **Lógica Condicional Dinámica:** A diferencia de los waypoints estáticos, Python permite insertar bucles y condicionales. El dron puede tomar decisiones en tiempo real (por ejemplo, abortar la misión o cambiar la ruta) si los sensores reportan anomalías.
* **Integración y Escalabilidad:** Facilita la conexión directa de los datos de vuelo con otras bibliotecas de análisis (pandas), bases de datos o algoritmos de Inteligencia Artificial dentro del mismo flujo de trabajo.

---

## 4. Arquitectura de Desarrollo (Fase Temprana)
Para lograr un sistema integral y desacoplado, la arquitectura se dividió en dos capas principales: una interfaz de visualización (**Frontend**) en HTML, y un entorno de control lógico (**Backend**) en Python.

### 4.1. Capa de Visualización y Dashboard (`index.html`)
**¿Por qué HTML?** Separar la visualización gráfica de la lógica de vuelo permite que cualquier supervisor pueda monitorear la misión desde un navegador web de forma remota, sin necesidad de tener el simulador pesado instalado en su equipo. Es el estándar para la construcción de Dashboards.

Este archivo define la estructura visual (DOM) y actúa como un cliente pasivo que "escucha" y grafica en tiempo real los datos provenientes de Python (vía API REST).

<details>
<summary>Haga clic para expandir el código HTML del Dashboard</summary>

```html
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>GCS AirSim - Estación Terrena</title>

<!-- Librería de Gráficos -->
<script src="https://cdn.jsdelivr.net/npm/chart.js"></script>

<!-- Librerías para el Mapa Geoespacial (Leaflet) -->
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>

<style>
/* =========================
   CONFIGURACIÓN GENERAL
========================= */
*{ box-sizing:border-box; margin:0; padding:0; font-family:"Segoe UI",sans-serif; }
body{ background:#070f1f; color:#f8fafc; padding:15px; width: 96%; max-width: 2300px; margin: 0 auto; }

/* =========================
   HEADER
========================= */
header{ text-align:center; margin-bottom:20px; }
header h1{ color:#38bdf8; font-size:32px; letter-spacing:3px; }
.subtitulo{ margin-top:8px; color:#94a3b8; font-size:14px; }
.estado{ margin-top:15px; display:flex; justify-content:center; gap:15px; }
.badge{ background:#132238; border:1px solid #334155; padding:8px 18px; border-radius:20px; font-size:13px; color:#22c55e; }

/* =========================
   PANEL TELEMETRIA
========================= */
.telemetria{ display:grid; grid-template-columns:repeat(6,1fr); gap:15px; margin-bottom:20px; }
.card{ 
    background:linear-gradient(145deg,#1e293b,#162033); 
    border:2px solid #334155; 
    border-radius:15px; 
    padding:18px; 
    text-align:center; 
    transition: all 0.3s ease; 
}
.card.clickable { cursor: pointer; }
.card.clickable:hover { 
    transform: translateY(-5px); 
    box-shadow: 0 10px 15px -3px rgba(0,0,0,0.3); 
    border-color: #38bdf8; 
}
.card.active { 
    border-color: #38bdf8; 
    background: linear-gradient(145deg, #1e293b, #0f172a); 
    box-shadow: 0 0 20px rgba(56, 189, 248, 0.3); 
}

.icon{ font-size:22px; color:#38bdf8; }
.titulo{ font-size:12px; color:#94a3b8; margin-top:8px; }
.valor{ font-size:28px; font-weight:bold; color:#fb7185; margin-top:5px; }
.unidad{ font-size:13px; color:#cbd5e1; }

/* =========================
   DASHBOARD PRINCIPAL (RADAR Y MAPA)
========================= */
.layout-graficos { display:grid; grid-template-columns: 600px 1fr; gap:20px; margin-bottom: 20px;}
.panel{ background:#111c31; border:1px solid #334155; border-radius:18px; padding:20px; display:flex; flex-direction:column; align-items:center; width: 100%; }
.panel h2{ color:#38bdf8; font-size:20px; margin-bottom:20px; letter-spacing:1px; text-align: center; width: 100%; transition: color 0.3s; }

/* Radar */
canvas{ background:#020617; border-radius:12px; }
#radar{ border:1px solid #38bdf8; width: 100%; max-width: 600px; height: auto; aspect-ratio: 1/1; }

/* Mapa Global Leaflet */
#mapa-container {
    width: 100%; 
    height: 100%; 
    min-height: 400px; 
    border-radius: 12px; 
    border: 1px solid #38bdf8; 
    overflow: hidden;
    filter: invert(100%) hue-rotate(180deg) brightness(95%) contrast(90%);
}

/* =========================
   GRÁFICO Y TERMINAL (BLINDADOS)
========================= */
.layout-inferior { display: grid; grid-template-columns: 1fr 1fr; gap: 20px; width: 100%; height: 400px; }
.layout-inferior > div { height: 100%; min-height: 0; display: flex; flex-direction: column; align-items: stretch; }
.layout-inferior h2 { flex-shrink: 0; }
.panel-consola { background:#111c31; border:1px solid #334155; border-radius:18px; padding:20px; width: 100%; }
.panel-consola h2 { color:#38bdf8; font-size:20px; margin-bottom:15px; letter-spacing:1px; text-align: center;}
.chart-wrapper { position: relative; flex: 1 1 auto; min-height: 0; width: 100%; }

#consola {
    background: #020617; 
    border: 1px solid #1e293b; 
    border-radius: 8px;
    flex: 1 1 auto;
    min-height: 0;
    width: 100%; 
    overflow-y: auto; 
    padding: 15px;
    font-family: 'Consolas', 'Courier New', monospace; 
    font-size: 13px; 
    color: #a3e635; 
    line-height: 1.6;
}

.t-time { color: #94a3b8; }
.t-coord { color: #38bdf8; }
.t-vel { color: #fb7185; }

#consola::-webkit-scrollbar { width: 8px; }
#consola::-webkit-scrollbar-track { background: #020617; }
#consola::-webkit-scrollbar-thumb { background: #334155; border-radius: 4px; }
#consola::-webkit-scrollbar-thumb:hover { background: #38bdf8; }

/* =========================
   FOOTER
========================= */
.footer{ margin-top:20px; background:#111c31; border:1px solid #334155; border-radius:15px; padding:15px; display:flex; justify-content:center; gap:40px; color:#38bdf8; }
</style>
</head>
<body>

<header>
    <h1>🚁 ESTACIÓN TERRENA AIRSIM</h1>
    <div class="subtitulo">MISIÓN AUTÓNOMA | SISTEMA DE TELEMETRÍA EN TIEMPO REAL</div>
    <div class="estado">
        <div class="badge">● SIMULACIÓN ACTIVA</div>
        <div class="badge">● AIRSIM CONECTADO</div>
        <div class="badge">● TELEMETRÍA ONLINE</div>
    </div>
</header>

<section class="telemetria">
    <!-- Tarjetas Interactivas -->
    <div class="card" id="card-tiempo"><div class="icon">⏱</div><div class="titulo">TIEMPO</div><div class="valor" id="tiempo">0</div></div>
    <div class="card clickable active" id="card-z" onclick="seleccionarMetrica('z', 'Altitud Z', '#22d3ee', 'card-z')"><div class="icon">📡</div><div class="titulo">ALTITUD Z</div><div class="valor" id="altitud">0</div></div>
    <div class="card clickable" id="card-x" onclick="seleccionarMetrica('x', 'Posición X', '#a3e635', 'card-x')"><div class="icon">📍</div><div class="titulo">POS X</div><div class="valor" id="x">0</div></div>
    <div class="card clickable" id="card-y" onclick="seleccionarMetrica('y', 'Posición Y', '#facc15', 'card-y')"><div class="icon">📍</div><div class="titulo">POS Y</div><div class="valor" id="y">0</div></div>
    <div class="card clickable" id="card-velx" onclick="seleccionarMetrica('vel_x', 'Velocidad X', '#fb7185', 'card-velx')"><div class="icon">🚀</div><div class="titulo">VEL X</div><div class="valor" id="velx">0</div></div>
    <div class="card clickable" id="card-vely" onclick="seleccionarMetrica('vel_y', 'Velocidad Y', '#c084fc', 'card-vely')"><div class="icon">🚀</div><div class="titulo">VEL Y</div><div class="valor" id="vely">0</div></div>
</section>

<section class="layout-graficos">
    <div class="panel"><h2>🛰 RADAR LOCAL (NED)</h2><canvas id="radar" width="800" height="800"></canvas></div>
    <div class="panel"><h2>🌍 MAPA GEOESPACIAL GLOBAL (GPS)</h2><div id="mapa-container"></div></div>
</section>

<section class="layout-inferior">
    <div class="panel"><h2 id="titulo-grafico">📈 PERFIL HISTÓRICO</h2><div class="chart-wrapper"><canvas id="graficoAltitud"></canvas></div></div>
    <div class="panel-consola"><h2>💻 CONSOLA DE EVENTOS</h2><div id="consola"><span class="t-time">[Sistema]</span> Inicializando terminal...<br></div></div>
</section>

<div class="footer">
    <span>⚙ MODO: AUTÓNOMO</span>
    <span>🖥 SIMULADOR: AIRSIM</span>
    <span>📄 LOG CSV: ACTIVO</span>
</div>

<!-- Scripts de Lógica omitidos para brevedad en este documento -->
</body>
</html>
```
</details>

### 4.2. Capa de Control (La API original de AirSim)
En las primeras fases, se usó Python en conjunto con la API nativa de AirSim (`airsim.MultirotorClient()`). 
* **Lógica de Vuelo:** Se conectaba directamente al motor gráfico, armaba motores y enviaba velocidades para completar la ruta.
* **Extracción de Datos:** Extraía la telemetría del entorno 3D y la enviaba al dashboard web vía Flask.

> [!WARNING]
> Este enfoque original fue posteriormente **reemplazado**, ya que la API de AirSim genera un movimiento irrealista (paradas en seco y ausencia de inercia), alejándose de la física real de un dron físico.

---

## 5. Evolución Definitiva de la Arquitectura (Integración Docker, MAVLink y PX4/ArduPilot)

Para elevar el rigor técnico del proyecto a estándares de la industria aeroespacial, se tomó la decisión arquitectónica de **abandonar la API cerrada del simulador**. En su lugar, se implementó una arquitectura de *Digital Twin* utilizando el protocolo universal **MAVLink** en conjunto con un controlador de vuelo (PX4/ArduPilot) operando dentro de contenedores **Docker**.

### Justificación de la Arquitectura Actual:
1. **Desacoplamiento Estructural:** El entorno 3D (AirSim) ya no toma decisiones; su única función es renderizar gráficos, simular física (gravedad, viento) y enviar datos de sensores. El "cerebro" ahora es el controlador PX4/ArduPilot real.
2. **Control PID Real y Física:** El dron ya no se mueve como un objeto de videojuego. PX4/ArduPilot procesan la masa, inercias y aplican un lazo de control PID para ajustar las RPM de cada motor virtual.
3. **Agnosticismo de Hardware (Portabilidad):** El script en Python actual ignora si controla un videojuego o un dron físico. Al usar MAVLink, si se conecta la placa al dron real, el código no requiere modificación alguna.

### Capa de Control Lógico Actualizado (Modo Offboard)
El script ahora actúa exclusivamente como una **Estación de Control Terrestre programática**, comunicándose mediante puertos UDP locales. Empaqueta instrucciones de alto nivel (como armar motores o navegar a coordenadas) y escucha la telemetría ya procesada por el filtro EKF del controlador de vuelo, retransmitiéndola a la web.

A continuación, la lógica nuclear actual de nuestro controlador en Python (Orquestador). *(El código ha sido refactorizado para soportar ejecución en contenedores Docker y manejar rutinas de Failsafe ante interrupciones de teclado).*

```python
import time
import csv
import threading
import logging
import math
import traceback
import signal
import sys
from pymavlink import mavutil
from flask import Flask, render_template, jsonify

# Configuración de logs de Flask
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

app = Flask(__name__)
ALTURA_SEGURA = -115.0  # -115m en estándar NED (Negativo es hacia arriba)
ARCHIVO_LOG = "mision_mapeo_final.csv"

grabando_telemetria = True
telemetria_actual = { "tiempo": 0, "x": 0.0, "y": 0.0, "z": 0.0, "vel_x": 0.0, "vel_y": 0.0 }
target_actual = { "x": 0.0, "y": 0.0, "z": 0.0 }

# --- CONEXIÓN GLOBAL MAVLINK A PX4 ---
print("[MAVLINK] Abriendo túnel UDP hacia el host... (Esperando heartbeat)")
master = mavutil.mavlink_connection('udpout:host.docker.internal:14580', source_system=254)

while True:
    master.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    if master.recv_match(type='HEARTBEAT', blocking=True, timeout=1.0):
        print("[MAVLINK] ¡Heartbeat recibido desde PX4!")
        break

master.target_system = 1
master.target_component = 1

@app.route('/')
def home():
    return render_template('index.html')

@app.route('/api/datos')
def obtener_datos():
    return jsonify(telemetria_actual)

def registrar_datos():
    """Hilo secundario de Telemetría MAVLink y Transmisión de Setpoints"""
    global grabando_telemetria, telemetria_actual
    start_time = time.time()
    
    while grabando_telemetria:
        try:
            with open(ARCHIVO_LOG, mode='w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(["Tiempo(s)", "X", "Y", "Z", "Vel_X", "Vel_Y"])
                
                while grabando_telemetria:
                    # Inyección obligatoria de Setpoints para modo Offboard
                    master.mav.set_position_target_local_ned_send(
                        0, master.target_system, master.target_component,
                        mavutil.mavlink.MAV_FRAME_LOCAL_NED, int(0b110111111000), 
                        target_actual["x"], target_actual["y"], target_actual["z"],
                        0, 0, 0, 0, 0, 0, 0, 0
                    )
                    
                    msg = master.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=1.0)
                    if msg:
                        t = round(time.time() - start_time, 2)
                        writer.writerow([t, msg.x, msg.y, msg.z, msg.vx, msg.vy])
                        telemetria_actual.update({"tiempo": t, "x": round(msg.x, 2), "y": round(msg.y, 2), "z": round(msg.z, 2)})
            break 
        except PermissionError:
            time.sleep(3)

def navegar_a_punto(target_x, target_y, target_z, tolerancia=4.0):
    target_actual.update({"x": float(target_x), "y": float(target_y), "z": float(target_z)})
    while grabando_telemetria:
        distancia = math.sqrt((target_actual["x"] - telemetria_actual["x"])**2 + (target_actual["y"] - telemetria_actual["y"])**2 + (target_actual["z"] - telemetria_actual["z"])**2)
        if distancia <= tolerancia:
            break
        time.sleep(0.1)

def ejecutar_vuelo():
    global grabando_telemetria
    time.sleep(4) 
    
    try:
        print("[FLIGHT_CTRL] Solicitando modo de vuelo: OFFBOARD (PX4)")
        master.mav.command_long_send(master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 209.0, 6.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        time.sleep(1)

        print("[FLIGHT_CTRL] Armando Motores...")
        while True:
            master.mav.command_long_send(
                master.target_system, master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            )
            msg = master.recv_match(type='HEARTBEAT', blocking=True, timeout=5.0)
            if msg and (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                print("[FLIGHT_CTRL] Motores armados exitosamente.")
                break
            time.sleep(1)

        target_actual["z"] = ALTURA_SEGURA
        navegar_a_punto(0, 0, ALTURA_SEGURA, tolerancia=2.0)

        puntos_ruta = [(200.0, 0.0, ALTURA_SEGURA), (200.0, 200.0, ALTURA_SEGURA), (0.0, 0.0, ALTURA_SEGURA)]
        for pt in puntos_ruta:
            navegar_a_punto(pt[0], pt[1], pt[2])

        print("[FLIGHT_CTRL] Aterrizando...")
        master.mav.command_long_send(master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        
        while telemetria_actual["z"] < -1.0:
            time.sleep(0.5)
            
        time.sleep(3)
        grabando_telemetria = False
    except Exception:
        grabando_telemetria = False 

def activar_failsafe_rtl():
    try:
        master.mav.command_long_send(master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0, 0, 0, 0, 0, 0)
    except Exception:
        pass

if __name__ == '__main__':
    def signal_handler(sig, frame):
        global grabando_telemetria
        grabando_telemetria = False
        activar_failsafe_rtl()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)

    threading.Thread(target=registrar_datos, daemon=True).start()
    threading.Thread(target=ejecutar_vuelo, daemon=True).start()
    
    app.run(host='0.0.0.0', port=5001, use_reloader=False)
```

---

## 6. Capa de Monitoreo y Verificación (QGroundControl)
**¿Por qué utilizamos QGroundControl en paralelo con Python?**
QGroundControl (QGC) se integra como una Estación de Control Terrestre (GCS) complementaria enfocada exclusivamente en la telemetría visual y validación geoespacial de la misión. 

> [!TIP]
> Mientras el script de Python opera como el controlador lógico primario (Companion Computer), QGC actúa como un **auditor externo pasivo**. Esto permite visualizar el comportamiento del gemelo digital y el estado de los subsistemas sin interferir en el bucle de control principal.

**Arquitectura de Red y Resolución de Puertos:** 
Para lograr la coexistencia de ambos sistemas de control sin generar colisiones de sockets (`WinError 10013`) ni bloqueos por conflictos de identidad en la red MAVLink (`System ID`), se aprovecha la capacidad de ruteo múltiple del controlador PX4. QGC consume los datos a través del puerto UDP estándar `14550`, mientras que el script de Python establece una conexión bidireccional directa y libre de cortafuegos mediante el canal UDP `14580` / `14540` (canal Onboard).
