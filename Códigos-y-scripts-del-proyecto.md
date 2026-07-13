# Documentación Técnica: Transición del Control de Vuelo
## 1. Contexto y Propósito de la Transición
En las fases iniciales de simulación y pruebas, el control del vehículo aéreo no tripulado (UAV) se gestionó mediante QGroundControl (QGC), una estación de control terrestre (GCS) basada en una Interfaz Gráfica de Usuario (GUI). Aunque esta herramienta es ideal para operaciones manuales y validación rápida, el alcance del proyecto requirió migrar hacia un entorno de ejecución programático basado en Python.

El propósito de esta transición fue eliminar la dependencia de la intervención humana en la planificación de rutas, permitiendo que el dron ejecute misiones de manera autónoma, escalable y capaz de reaccionar dinámicamente a los datos del entorno.

## 2. Análisis del Entorno Visual: QGroundControl
QGroundControl se utilizó para las primeras simulaciones debido a su accesibilidad y diseño visual.

* Metodología: La planificación de misiones se realiza mediante la colocación manual de waypoints (puntos de ruta) sobre un mapa interactivo.

* Ventajas: Curva de aprendizaje baja, excelente representación espacial y telemetría visual inmediata.

* Limitaciones para el proyecto:

* Rigidez: Las misiones son estáticas; una vez cargado el plan de vuelo, es difícil alterar la ruta de forma automatizada basándose en variables externas.

* Intervención Manual: Requiere que un operador interactúe con la interfaz para cada vuelo.

* Aislamiento de Datos: Dificulta la ingesta de telemetría en tiempo real hacia otros scripts u bases de datos personalizadas para su posterior análisis.
## 3. Justificación del Enfoque Programático: Python
La implementación de scripts en Python mediante la API del simulador (como AirSim/Mavlink) transforma al dron de un simple vehículo teledirigido a un nodo de un sistema informático complejo.

Automatización Total: Permite la ejecución de misiones de principio a fin (armado, despegue, recorrido y aterrizaje) ejecutando un solo script, garantizando una repetibilidad milimétrica en las simulaciones.

Lógica Condicional Dinámica: A diferencia de los waypoints estáticos, Python permite insertar bucles y condicionales. El dron puede tomar decisiones en tiempo real (por ejemplo, cambiar de altitud o abortar la misión) si los sensores reportan anomalías.

Integración y Escalabilidad: El uso de Python facilita la conexión directa de los datos de vuelo con otras bibliotecas de análisis, bases de datos o algoritmos de inteligencia artificial dentro del mismo flujo de trabajo.

## 4. Códigos y Scripts Implementados
Para lograr un sistema integral y desacoplado, la arquitectura del proyecto se dividió en dos capas principales: un entorno de control lógico (Backend) manejado mediante scripts en Python, y una interfaz de visualización (Frontend) estructurada en HTML. A continuación, se detalla la justificación y función de cada uno.

### 4.1. Capa de Visualización y Dashboard (Código .html)
¿Por qué utilizamos HTML?
El uso de un archivo .html responde a la necesidad de construir una Interfaz de Usuario (UI) remota y accesible. Separar la visualización gráfica de la lógica de vuelo permite que cualquier usuario o supervisor pueda monitorear la misión desde un navegador web sin necesidad de interactuar con la terminal de comandos o tener el simulador instalado en su equipo. Es el estándar para la construcción de Dashboards de telemetría.

Función y qué hace el código:
Este archivo se encarga de definir la estructura visual de la página (el DOM - Document Object Model). Su función principal es crear los contenedores (como tablas, paneles y espacios para gráficos) donde se inyectarán los datos en tiempo real. Actúa como un cliente pasivo que "escucha" los datos que provienen del script principal, mostrando parámetros críticos como altitud, velocidad, coordenadas GPS y estado de la conexión de una manera limpia e interpretable por humanos.

``` <!DOCTYPE html>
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
    /* Filtro CSS para oscurecer el mapa y darle estilo militar/GCS */
    filter: invert(100%) hue-rotate(180deg) brightness(95%) contrast(90%);
}

/* =========================
   GRÁFICO Y TERMINAL (BLINDADOS)
========================= */
.layout-inferior { 
    display: grid; 
    grid-template-columns: 1fr 1fr; 
    gap: 20px; 
    width: 100%; 
    height: 400px; /* Altura máxima bloqueada */
}

.layout-inferior > div {
    height: 100%; 
    min-height: 0; /* TRUCO MAESTRO 1: Evita que la cuadrícula crezca por el contenido */
    display: flex;
    flex-direction: column;
    align-items: stretch; /* Obliga a que los elementos interiores ocupen todo el ancho */
}

.layout-inferior h2 {
    flex-shrink: 0; /* Evita que los títulos se aplasten */
}

.panel-consola { background:#111c31; border:1px solid #334155; border-radius:18px; padding:20px; width: 100%; }
.panel-consola h2 { color:#38bdf8; font-size:20px; margin-bottom:15px; letter-spacing:1px; text-align: center;}

/* El contenedor del gráfico protegido firmemente */
.chart-wrapper { 
    position: relative; 
    flex: 1 1 auto; 
    min-height: 0; /* TRUCO MAESTRO 2: Permite a Chart.js achicarse y ajustarse */
    width: 100%; 
}

/* Consola blindada */
#consola {
    background: #020617; 
    border: 1px solid #1e293b; 
    border-radius: 8px;
    flex: 1 1 auto; /* Toma el espacio libre */
    min-height: 0; /* TRUCO MAESTRO 3: Corta el crecimiento y OBLIGA a usar la barra de Scroll */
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

<!-- TELEMETRÍA (Botones Interactivos) -->
<section class="telemetria">
    <div class="card" id="card-tiempo">
        <div class="icon">⏱</div><div class="titulo">TIEMPO DE MISIÓN</div><div class="valor" id="tiempo">0</div><div class="unidad">segundos</div>
    </div>
    <div class="card clickable active" id="card-z" onclick="seleccionarMetrica('z', 'Altitud Z', '#22d3ee', 'card-z')">
        <div class="icon">📡</div><div class="titulo">ALTITUD Z</div><div class="valor" id="altitud">0</div><div class="unidad">metros</div>
    </div>
    <div class="card clickable" id="card-x" onclick="seleccionarMetrica('x', 'Posición X', '#a3e635', 'card-x')">
        <div class="icon">📍</div><div class="titulo">POSICIÓN X</div><div class="valor" id="x">0</div><div class="unidad">metros</div>
    </div>
    <div class="card clickable" id="card-y" onclick="seleccionarMetrica('y', 'Posición Y', '#facc15', 'card-y')">
        <div class="icon">📍</div><div class="titulo">POSICIÓN Y</div><div class="valor" id="y">0</div><div class="unidad">metros</div>
    </div>
    <div class="card clickable" id="card-velx" onclick="seleccionarMetrica('vel_x', 'Velocidad X', '#fb7185', 'card-velx')">
        <div class="icon">🚀</div><div class="titulo">VELOCIDAD X</div><div class="valor" id="velx">0</div><div class="unidad">m/s</div>
    </div>
    <div class="card clickable" id="card-vely" onclick="seleccionarMetrica('vel_y', 'Velocidad Y', '#c084fc', 'card-vely')">
        <div class="icon">🚀</div><div class="titulo">VELOCIDAD Y</div><div class="valor" id="vely">0</div><div class="unidad">m/s</div>
    </div>
</section>

<!-- MEDIO: RADAR Y MAPA GEOESPACIAL -->
<section class="layout-graficos">
    <div class="panel">
        <h2>🛰 RADAR LOCAL (NED)</h2>
        <canvas id="radar" width="800" height="800"></canvas>
    </div>
    
    <div class="panel">
        <h2>🌍 MAPA GEOESPACIAL GLOBAL (GPS)</h2>
        <!-- Contenedor del Mapa interactivo -->
        <div id="mapa-container"></div>
    </div>
</section>

<!-- INFERIOR: GRÁFICO DINÁMICO Y TERMINAL -->
<section class="layout-inferior">
    <div class="panel">
        <h2 id="titulo-grafico">📈 PERFIL DE ALTITUD Z</h2>
        <div class="chart-wrapper">
            <canvas id="graficoAltitud"></canvas>
        </div>
    </div>

    <div class="panel-consola">
        <h2>💻 CONSOLA DE EVENTOS</h2>
        <div id="consola">
            <span class="t-time">[Sistema]</span> Inicializando terminal de telemetría...<br>
            <span class="t-time">[Sistema]</span> Inicializando módulos GPS y GIS...<br>
            <span class="t-time">[Sistema]</span> Esperando conexión con el dron...<br>
        </div>
    </div>
</section>

<div class="footer">
    <span>⚙ MODO: AUTÓNOMO</span>
    <span>🖥 SIMULADOR: AIRSIM</span>
    <span>📄 LOG CSV: ACTIVO</span>
</div>

<script>
/* =========================
      ESTADO GLOBAL
========================= */
let metricaActual = 'z'; 
let historial = { tiempo: [], z: [], x: [], y: [], vel_x: [], vel_y: [] };

/* =========================
      MAPA GEOESPACIAL (LEAFLET)
========================= */
// Origen GPS simulado (Puedes cambiarlo a cualquier latitud/longitud del mundo)
// Por defecto: Coordenadas del campus de Microsoft en Redmond (Escenario típico de AirSim)
const ORIGEN_LAT = 47.641468;
const ORIGEN_LON = -122.140165;

// Inicializar el mapa
const mapa = L.map('mapa-container', { zoomControl: false }).setView([ORIGEN_LAT, ORIGEN_LON], 18);

// Cargar la capa de OpenStreetMap
L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
    maxZoom: 20,
    attribution: '© OpenStreetMap'
}).addTo(mapa);

// Crear el marcador del dron y la línea de ruta GPS
const markerDron = L.circleMarker([ORIGEN_LAT, ORIGEN_LON], { color: '#ef4444', radius: 6, fillOpacity: 1 }).addTo(mapa);
const rutaGPS = L.polyline([], { color: '#facc15', weight: 4 }).addTo(mapa);

// Función para convertir metros (NED) a Lat/Lon reales
function metrosAGps(metrosX, metrosY) {
    // 1 grado de latitud son aprox 111,111 metros
    const lat = ORIGEN_LAT + (metrosX / 111111);
    // La longitud varía según la latitud (coseno)
    const lon = ORIGEN_LON + (metrosY / (111111 * Math.cos(ORIGEN_LAT * (Math.PI / 180))));
    return [lat, lon];
}

/* =========================
      RADAR NED
========================= */
const canvas = document.getElementById("radar");
const ctx = canvas.getContext("2d");
const centro = 400; 
const escala = 1.6; 
let rutaLocal = [];

function dibujarRadar(){
    ctx.clearRect(0,0,800,800);
    ctx.strokeStyle="#1e3a5f";
    ctx.lineWidth=1;
    for(let i=0;i<=800;i+=50){
        ctx.beginPath(); ctx.moveTo(i,0); ctx.lineTo(i,800); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(0,i); ctx.lineTo(800,i); ctx.stroke();
    }
    ctx.strokeStyle="#075985";
    for(let r=100;r<=350;r+=50){
        ctx.beginPath(); ctx.arc(centro,centro,r,0,Math.PI*2); ctx.stroke();
    }
    ctx.strokeStyle="#38bdf8";
    ctx.beginPath(); ctx.moveTo(400,0); ctx.lineTo(400,800); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0,400); ctx.lineTo(800,400); ctx.stroke();
}

/* =========================
      GRAFICO DINÁMICO
========================= */
const grafico = new Chart(document.getElementById("graficoAltitud"), {
    type:"line",
    data:{
        labels: [],
        datasets:[{
            label: "Altitud Z",
            data: [],
            borderColor: "#22d3ee",
            backgroundColor: "rgba(34, 211, 238, 0.1)",
            borderWidth: 3,
            tension: .4,
            fill: true
        }]
    },
    options:{
        responsive:true,
        maintainAspectRatio:false,
        animation: { duration: 400 },
        scales:{ y:{ suggestedMin:-130, suggestedMax:10 } }
    }
});

function seleccionarMetrica(metrica, label, color, cardId) {
    metricaActual = metrica;
    
    document.getElementById("titulo-grafico").innerText = `📈 PERFIL DE ${label.toUpperCase()}`;
    document.getElementById("titulo-grafico").style.color = color;
    
    grafico.data.datasets[0].label = label;
    grafico.data.datasets[0].borderColor = color;
    grafico.data.datasets[0].backgroundColor = color + "20"; 

    if (metrica === 'z') {
        grafico.options.scales.y.suggestedMin = -130;
        grafico.options.scales.y.suggestedMax = 10;
    } else {
        delete grafico.options.scales.y.suggestedMin;
        delete grafico.options.scales.y.suggestedMax;
    }

    document.querySelectorAll('.card.clickable').forEach(c => c.classList.remove('active'));
    document.getElementById(cardId).classList.add('active');

    grafico.data.datasets[0].data = historial[metricaActual];
    grafico.update();
}

/* =========================
      ACTUALIZAR DATOS
========================= */
const terminal = document.getElementById("consola");

async function actualizar(){
    try{
        const respuesta = await fetch("/api/datos");
        const datos = await respuesta.json();

        // 1. Tarjetas numéricas
        document.getElementById("tiempo").innerHTML = datos.tiempo;
        document.getElementById("altitud").innerHTML = Math.abs(datos.z);
        document.getElementById("x").innerHTML = datos.x;
        document.getElementById("y").innerHTML = datos.y;
        document.getElementById("velx").innerHTML = datos.vel_x;
        document.getElementById("vely").innerHTML = datos.vel_y;

        // 2. Radar Local
        let px = centro + datos.y*escala;
        let py = centro - datos.x*escala;

        rutaLocal.push({ x:px, y:py });
        dibujarRadar();

        if(rutaLocal.length>1){
            ctx.beginPath();
            ctx.strokeStyle="#38bdf8";
            ctx.lineWidth=4; 
            ctx.moveTo(rutaLocal[0].x, rutaLocal[0].y);
            rutaLocal.forEach(p => { ctx.lineTo(p.x, p.y); });
            ctx.stroke();
        }

        ctx.beginPath();
        ctx.fillStyle="#ef4444";
        ctx.arc(px, py, 9, 0, Math.PI*2); 
        ctx.fill();

        // 3. Actualizar Mapa GPS
        // Nota: En AirSim X es Norte, Y es Este.
        const coordGps = metrosAGps(datos.x, datos.y);
        markerDron.setLatLng(coordGps);
        rutaGPS.addLatLng(coordGps);
        mapa.panTo(coordGps); // Mantiene la cámara siguiendo al dron

        // 4. Gráfico Histórico
        if(datos.tiempo > 0) {
            historial.tiempo.push(datos.tiempo);
            historial.z.push(datos.z);
            historial.x.push(datos.x);
            historial.y.push(datos.y);
            historial.vel_x.push(datos.vel_x);
            historial.vel_y.push(datos.vel_y);

            if(historial.tiempo.length > 40){
                historial.tiempo.shift();
                historial.z.shift();
                historial.x.shift();
                historial.y.shift();
                historial.vel_x.shift();
                historial.vel_y.shift();
            }
            
            grafico.data.labels = historial.tiempo;
            grafico.data.datasets[0].data = historial[metricaActual];
            grafico.update();
            
            // 5. Terminal Auto-scroll
            const linea = `> <span class="t-time">[Seg: ${datos.tiempo}]</span> | <span class="t-coord">Lat: ${coordGps[0].toFixed(5)} Lon: ${coordGps[1].toFixed(5)}</span> | <span class="t-vel">Z: ${datos.z}m</span><br>`;
            terminal.innerHTML += linea;
            terminal.scrollTop = terminal.scrollHeight; 
        }
    }
    catch(error){
        console.log("Esperando conexión...");
    }
}

setInterval(actualizar, 500);
dibujarRadar();

</script>
</body>
</html>
```

### 4.2. Capa de Control Lógico y API (Código .py)
¿Por qué utilizamos Python?
Python es el núcleo operativo del sistema. Se eligió debido a su robustez, su amplia compatibilidad con bibliotecas de análisis de datos y, principalmente, por su integración nativa con la API del simulador (AirSim). Al utilizar Python, pasamos de un control manual a un control programático, donde las decisiones de vuelo y la extracción de telemetría ocurren en milisegundos y de manera totalmente automatizada.

Función y qué hace el código:
El script .py cumple un doble propósito fundamental (Control y Comunicación):

1. Lógica de Vuelo: Se conecta directamente al simulador, arma los motores del dron, ejecuta el despegue autónomo (takeoff) y envía los comandos matemáticos de posición o velocidad para completar la ruta planificada.

1. Extracción y Puente de Datos: Extrae constantemente la telemetría del entorno tridimensional, procesa estos valores y los empaqueta (generalmente en formato JSON) para enviarlos dinámicamente hacia la interfaz gráfica (.html), manteniendo el Dashboard actualizado en tiempo real.

```
import airsim
import time
import csv
import threading
import logging
import math
from flask import Flask, render_template, jsonify

# Desactivar logs internos redundantes de Flask
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

app = Flask(__name__)

# Configuración para evitar caché y forzar recarga
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0
app.config['TEMPLATES_AUTO_RELOAD'] = True

# --- CONFIGURACIÓN DE VUELO SEGURA ---
ALTURA_SEGURA = -100  # Altura de 100 metros
VELOCIDAD = 10        # Velocidad en m/s
ARCHIVO_LOG = "mision_mapeo_final.csv"

grabando_telemetria = True
telemetria_actual = { "tiempo": 0, "x": 0.0, "y": 0.0, "z": 0.0, "vel_x": 0.0, "vel_y": 0.0 }

# --- RUTAS WEB (API DE FLASK) ---
@app.route('/')
def home():
    # Asegúrate de tener index.html en la carpeta 'templates'
    return render_template('index.html')

@app.route('/api/datos')
def obtener_datos():
    return jsonify(telemetria_actual)

# --- 1. MONITOR DE TELEMETRÍA ---
def registrar_datos():
    global grabando_telemetria, telemetria_actual
    print("[Telemetría] Canal de datos secundario activo.")
    
    # Bucle inteligente y seguro para conectar (Evita el error de 'NoneType')
    cliente_telemetria = None
    conectado = False
    
    while not conectado:
        try:
            # Eliminamos el argumento 'ip' que causaba el TypeError
            cliente_telemetria = airsim.MultirotorClient()
            cliente_telemetria.confirmConnection()
            conectado = True  # Solo sale del bucle si la conexión es exitosa
        except Exception:
            print("[Telemetría] Esperando a que el simulador esté en 'Play'...")
            time.sleep(2)
            
    start_time = time.time()
    
    # Bucle de protección contra PermissionError (Archivo abierto en Excel)
    while grabando_telemetria:
        try:
            with open(ARCHIVO_LOG, mode='w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(["Tiempo(s)", "X", "Y", "Z", "Vel_X", "Vel_Y"])
                print("[Telemetría] Archivo CSV listo. Grabando datos...")
                
                while grabando_telemetria:
                    try:
                        estado = cliente_telemetria.getMultirotorState()
                        pos = estado.kinematics_estimated.position
                        vel = estado.kinematics_estimated.linear_velocity
                        tiempo_actual = round(time.time() - start_time, 2)
                        
                        writer.writerow([tiempo_actual, pos.x_val, pos.y_val, pos.z_val, vel.x_val, vel.y_val])
                        
                        telemetria_actual["tiempo"] = tiempo_actual
                        telemetria_actual["x"] = round(pos.x_val, 2)
                        telemetria_actual["y"] = round(pos.y_val, 2)
                        telemetria_actual["z"] = round(pos.z_val, 2)
                        telemetria_actual["vel_x"] = round(vel.x_val, 2)
                        telemetria_actual["vel_y"] = round(vel.y_val, 2)
                        
                        # --- Línea recuperada para ver los datos en vivo en la terminal ---
                        print(f"   [En Vivo] Seg: {tiempo_actual} | X: {telemetria_actual['x']}m | Y: {telemetria_actual['y']}m | Alt Z: {telemetria_actual['z']}m | Vel X: {telemetria_actual['vel_x']} | Vel Y: {telemetria_actual['vel_y']}")
                        
                        time.sleep(0.5)
                    except Exception as e:
                        time.sleep(1)
            break  # Sale del bucle principal si termina correctamente
        except PermissionError:
            print(f"\n🚨 ALERTA: No se puede guardar en '{ARCHIVO_LOG}'.")
            print("➡️ POSIBLE CAUSA: Tienes el archivo abierto en Excel u otro programa.")
            print("➡️ SOLUCIÓN: Cierra el archivo. Reintentando en 3 segundos...\n")
            time.sleep(3)

# --- 2. PILOTO AUTOMÁTICO ---
def ejecutar_vuelo():
    global grabando_telemetria
    
    print("\n[SERVIDOR] Iniciando conexión de piloto automático con AirSim...")
    
    # Bucle inteligente y seguro para conectar el piloto
    client = None
    conectado = False
    
    while not conectado:
        try:
            # Eliminamos el argumento 'ip' que causaba el TypeError
            client = airsim.MultirotorClient()
            client.confirmConnection()
            conectado = True  # Solo avanza si logra conectar
        except Exception:
            time.sleep(2)
            
    try:
        client.enableApiControl(True)
        client.armDisarm(True)

        VELOCIDAD_ASCENSO = 15
        print(f"\n[DRON] Despegando y ascendiendo a {abs(ALTURA_SEGURA)} metros...")
        client.takeoffAsync().join() 
        client.moveToPositionAsync(0, 0, ALTURA_SEGURA, VELOCIDAD_ASCENSO).join()

        client.simSetWind(airsim.Vector3r(5, 3, 0))

        puntos_ruta = [
            (100, 0, ALTURA_SEGURA, VELOCIDAD),
            (50, 75, ALTURA_SEGURA, VELOCIDAD),
            (-75, 75, ALTURA_SEGURA, VELOCIDAD),
            (-75, -75, ALTURA_SEGURA, VELOCIDAD),
            (50, -75, ALTURA_SEGURA, VELOCIDAD),
            (100, 0, ALTURA_SEGURA, VELOCIDAD),
            (0, 0, ALTURA_SEGURA, VELOCIDAD)
        ]

        for punto in puntos_ruta:
            client.moveToPositionAsync(punto[0], punto[1], punto[2], punto[3]).join()

        client.simSetWind(airsim.Vector3r(0, 0, 0))
        client.landAsync().join()
        client.armDisarm(False)
        client.enableApiControl(False)

        grabando_telemetria = False
        print(f"\n--- Operación finalizada ---")
    except Exception as e:
        print(f"\n[ERROR DE VUELO] Simulación interrumpida: {e}")

if __name__ == '__main__':
    # Hilos iniciados para telemetría y ejecución de vuelo
    threading.Thread(target=registrar_datos, daemon=True).start()
    threading.Thread(target=ejecutar_vuelo, daemon=True).start()
    
    # Bucle inteligente para encontrar un puerto libre automáticamente
    puerto_actual = 5000
    while puerto_actual < 5020: # Intentará hasta 20 puertos distintos si es necesario
        try:
            print(f"\n" + "="*50)
            print(f"✅ ESTACIÓN TERRENA LISTA EN: http://127.0.0.1:{puerto_actual}")
            print("="*50 + "\n")
            # Intenta iniciar Flask. Si falla, saltará al 'except'
            app.run(port=puerto_actual, use_reloader=False)
            break  # Si se cierra correctamente por el usuario, sale del bucle
        except OSError:
            print(f"⚠️ Puerto {puerto_actual} ocupado por un proceso fantasma. Saltando al siguiente...")
            puerto_actual += 1 # Le suma 1 al puerto y vuelve a intentar
```

## Evolución de la Arquitectura (Integración de MAVLink y PX4)
Para elevar el rigor técnico del proyecto y acercarlo a los estándares de la industria aeroespacial, se tomó la decisión arquitectónica de abandonar el uso de la API nativa y cerrada del simulador. En su lugar, se implementó una arquitectura de Gemelo Digital (Digital Twin) utilizando el protocolo universal de telecomunicaciones para vehículos no tripulados: MAVLink, en conjunto con el controlador de vuelo de código abierto PX4 en su modalidad SITL (Software-In-The-Loop).

Esta transición se justifica por los siguientes pilares de la ingeniería de software:

* Desacoplamiento Estructural (Separación de Responsabilidades): El sistema ahora divide claramente el "cerebro" lógico del "cuerpo" virtual. El entorno 3D (AirSim) ya no toma decisiones de vuelo; su única función es renderizar el entorno, simular la física pura (gravedad, viento, colisiones) y alimentar los sensores virtuales.

* Fidelidad Física y Control PID Real: Al delegar el control de vuelo a PX4, el dron dejó de moverse como un objeto de videojuego con paradas instantáneas. Ahora, PX4 procesa la inercia, la masa del vehículo y aplica algoritmos de control PID para ajustar dinámicamente las RPM de cada motor virtual, logrando un comportamiento de vuelo hiperrealista (incluyendo fenómenos como el sobreimpulso o overshoot en las curvas).

* Agnosticismo del Hardware (Portabilidad): El uso de MAVLink permite que el equipo de desarrollo programe las misiones en un lenguaje universal. El script de Python actual ignora por completo si está controlando un modelo 3D en Unreal Engine o un dron físico real. Si la placa controladora se traslada a un vehículo físico, el código de la estación terrena no requiere modificación alguna.

## Capa de Control Lógico (Código .py) ACTUALIZADO
¿Por qué utilizamos Python con MAVLink?
Python actúa como la Estación de Control Terrestre (GCS - Ground Control Station) del sistema. Se eliminó la dependencia directa con el motor gráfico, transformando el script en un nodo de telecomunicaciones independiente. Python ya no le da órdenes al simulador, sino que empaqueta instrucciones de alto nivel (como armar motores, cambiar a modo autónomo o despegar a coordenadas específicas) y las transmite al controlador de vuelo (PX4) mediante puertos UDP locales.

Función y qué hace el código en la nueva arquitectura:
El script cumple ahora un rol de orquestación y monitoreo a través de dos flujos de trabajo concurrentes:

1. Planificación y Ejecución de Misiones (Modo Offboard): A través del puerto de red, Python establece comunicación con PX4. Realiza el bypass de las comprobaciones de hardware físico (como sensores de batería), inyecta el flujo constante de coordenadas (Setpoints) requerido por el protocolo de seguridad, fuerza el modo de vuelo autónomo (Offboard) y guía al dron punto por punto calculando la distancia vectorial en 3D para transicionar entre waypoints.

1. Extracción de Telemetría (Sensor Fusión): En un hilo paralelo, el script escucha pasivamente los paquetes de datos MAVLink del tipo LOCAL_POSITION_NED emitidos por PX4. Estos paquetes contienen la posición geoespacial y cinemática ya filtrada y procesada por el controlador de vuelo. El script extrae estos valores en milisegundos, los formatea y los expone a través de una API REST (Flask) para alimentar la interfaz gráfica dinámica, logrando un ciclo de retroalimentación en tiempo real.
```
import time
import csv
import threading
import logging
import math
from pymavlink import mavutil
from flask import Flask, render_template, jsonify

# Desactivar logs internos redundantes de Flask
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

app = Flask(__name__)
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0
app.config['TEMPLATES_AUTO_RELOAD'] = True

# --- CONFIGURACIÓN DE VUELO SEGURA ---
ALTURA_SEGURA = -150  # -10m en estándar NED (Negativo es hacia arriba)
ARCHIVO_LOG = "mision_mapeo_final.csv"

grabando_telemetria = True
telemetria_actual = { "tiempo": 0, "x": 0.0, "y": 0.0, "z": 0.0, "vel_x": 0.0, "vel_y": 0.0 }

# --- CONEXIÓN GLOBAL MAVLINK A PX4 ---
print("[SISTEMA] Buscando conexión con el cerebro PX4...")
master = mavutil.mavlink_connection('udpin:127.0.0.1:14550')
master.wait_heartbeat()
print("[SISTEMA] ¡Conexión establecida con éxito! Latido (Heartbeat) de PX4 recibido.")

# --- RUTAS WEB (API DE FLASK) ---
@app.route('/')
def home():
    return render_template('index.html')

@app.route('/api/datos')
def obtener_datos():
    return jsonify(telemetria_actual)

# --- 1. MONITOR DE TELEMETRÍA (MAVLINK) ---
def registrar_datos():
    global grabando_telemetria, telemetria_actual
    print("[Telemetría] Canal de datos secundario activo escuchando sensores.")
    start_time = time.time()
    
    while grabando_telemetria:
        try:
            with open(ARCHIVO_LOG, mode='w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(["Tiempo(s)", "X", "Y", "Z", "Vel_X", "Vel_Y"])
                print("[Telemetría] Archivo CSV listo. Grabando datos...")
                
                while grabando_telemetria:
                    msg = master.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=1.0)
                    if msg:
                        tiempo_actual = round(time.time() - start_time, 2)
                        writer.writerow([tiempo_actual, msg.x, msg.y, msg.z, msg.vx, msg.vy])
                        
                        telemetria_actual["tiempo"] = tiempo_actual
                        telemetria_actual["x"] = round(msg.x, 2)
                        telemetria_actual["y"] = round(msg.y, 2)
                        telemetria_actual["z"] = round(msg.z, 2)
                        telemetria_actual["vel_x"] = round(msg.vx, 2)
                        telemetria_actual["vel_y"] = round(msg.vy, 2)
                        
                        print(f"   [En Vivo] Seg: {tiempo_actual} | X: {telemetria_actual['x']}m | Y: {telemetria_actual['y']}m | Alt Z: {telemetria_actual['z']}m")
                        
                    time.sleep(0.1)
            break 
        except PermissionError:
            print(f"\n🚨 ALERTA: No se puede guardar en '{ARCHIVO_LOG}'.")
            time.sleep(3)

# --- FUNCIÓN HELPER: NAVEGACIÓN Y JOIN() ---
def navegar_a_punto(target_x, target_y, target_z, tolerancia=2.0):
    print(f"[NAVEGACIÓN] Dirigiéndose a X:{target_x}, Y:{target_y}, Z:{target_z}")
    while grabando_telemetria:
        master.mav.set_position_target_local_ned_send(
            0, master.target_system, master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            int(0b110111111000), 
            target_x, target_y, target_z,
            0, 0, 0, 0, 0, 0, 0, 0
        )
        
        dist_x = target_x - telemetria_actual["x"]
        dist_y = target_y - telemetria_actual["y"]
        dist_z = target_z - telemetria_actual["z"]
        distancia = math.sqrt(dist_x**2 + dist_y**2 + dist_z**2)
        
        if distancia <= tolerancia:
            print(f"📍 Punto alcanzado. Moviéndose al siguiente waypoint.")
            break
            
        time.sleep(0.5)

# --- 2. PILOTO AUTOMÁTICO (MAVLINK) ---
def ejecutar_vuelo():
    global grabando_telemetria
    print("\n[SERVIDOR] Iniciando conexión de piloto automático con PX4...")
    time.sleep(2) 
    
    try:
        print("\n[DRON] Preparando sistema (Inyectando coordenadas base)...")
        # PX4 EXIGE recibir un flujo de coordenadas antes de permitir el modo autónomo.
        for _ in range(15):
            master.mav.set_position_target_local_ned_send(
                0, master.target_system, master.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                int(0b110111111000), 
                0, 0, ALTURA_SEGURA, 
                0, 0, 0, 0, 0, 0, 0, 0
            )
            time.sleep(0.1)

        # 1. ACTIVAR MODO AUTÓNOMO (Offboard)
        print("[DRON] Activando modo de vuelo autónomo (Offboard)...")
        master.mav.command_long_send(master.target_system, master.target_component,
                                     mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 
                                     1, 6, 0, 0, 0, 0, 0)
        time.sleep(1)

        # 2. ARMAR MOTORES (Bypass de batería)
        print("[DRON] Armando Motores (¡Despegue inminente!)...")
        master.mav.command_long_send(master.target_system, master.target_component,
                                     mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 
                                     1, 21196, 0, 0, 0, 0, 0)

        # 3. CONTROL DE ALTURA 
        navegar_a_punto(0, 0, ALTURA_SEGURA)

        # 4. RUTA DE MAPEO
        puntos_ruta = [
            (100, 0, ALTURA_SEGURA),
            (50, 75, ALTURA_SEGURA),
            (-75, 75, ALTURA_SEGURA),
            (-75, -75, ALTURA_SEGURA),
            (50, -75, ALTURA_SEGURA),
            (100, 0, ALTURA_SEGURA),
            (0, 0, ALTURA_SEGURA)
        ]

        print("\n[DRON] Altura alcanzada. Iniciando ruta de mapeo...")
        for punto in puntos_ruta:
            navegar_a_punto(punto[0], punto[1], punto[2])

        # 5. ATERRIZAJE
        print("\n[DRON] Misión completada. Iniciando Aterrizaje...")
        master.mav.command_long_send(master.target_system, master.target_component,
                                     mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)

        grabando_telemetria = False
        print(f"\n--- Operación finalizada ---")
    except Exception as e:
        print(f"\n[ERROR DE VUELO] Simulación interrumpida: {e}")

# ==============================================================
# BLOQUE DE ARRANQUE 
# ==============================================================
if __name__ == '__main__':
    threading.Thread(target=registrar_datos, daemon=True).start()
    threading.Thread(target=ejecutar_vuelo, daemon=True).start()
    
    puerto_actual = 5000
    while puerto_actual < 5020: 
        try:
            print(f"\n" + "="*50)
            print(f"✅ ESTACIÓN TERRENA LISTA EN: http://127.0.0.1:{puerto_actual}")
            print("="*50 + "\n")
            app.run(port=puerto_actual, use_reloader=False)
            break
        except OSError:
            puerto_actual += 1
```
## Capa de Monitoreo y Verificación todos los entornos + (QGroundControl)
### ¿Por qué utilizamos QGroundControl en paralelo con Python? 
QGroundControl (QGC) se integra como una Estación de Control Terrestre (GCS) complementaria enfocada exclusivamente en la telemetría visual y validación geoespacial de la misión. Mientras el script de Python opera como el controlador lógico primario (Companion Computer), QGC actúa como un auditor externo pasivo. Esto permite visualizar el comportamiento del gemelo digital y el estado de los subsistemas sin interferir en el bucle de control principal.

Arquitectura de Red y Resolución de Puertos: Para lograr la coexistencia de ambos sistemas de control sin generar colisiones de sockets (WinError 10013) ni bloqueos por conflictos de identidad en la red MAVLink (System ID), se aprovecha la capacidad de ruteo múltiple del controlador PX4. QGC consume los datos a través del puerto UDP estándar 14550, mientras que el script de Python establece una conexión bidireccional directa y libre de cortafuegos mediante el puerto UDP 14030 (canal Onboard).