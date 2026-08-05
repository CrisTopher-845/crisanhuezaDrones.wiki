## 1. Contexto y Propósito de la Transición
En las fases iniciales de simulación y pruebas, el control del vehículo aéreo no tripulado (UAV) se gestionó mediante QGroundControl (QGC), una estación de control terrestre (GCS) basada en una Interfaz Gráfica de Usuario (GUI). Aunque esta herramienta es ideal para operaciones manuales y validación rápida, el alcance del proyecto requirió migrar hacia un entorno de ejecución programático basado en Python.

El propósito de esta transición fue eliminar la dependencia de la intervención humana en la planificación de rutas, permitiendo que el dron ejecute misiones de manera autónoma, escalable y capaz de reaccionar dinámicamente a los datos del entorno.
## 2. Análisis del Entorno Visual: QGroundControl
QGroundControl se utilizó para las primeras simulaciones debido a su accesibilidad y diseño visual.

* Metodología: La planificación de misiones se realiza mediante la colocación manual de waypoints (puntos de ruta) sobre un mapa interactivo.
* Ventajas: Curva de aprendizaje baja, excelente representación espacial y telemetría visual inmediata.
* Limitaciones para el proyecto:

1. * Rigidez: Las misiones son estáticas; una vez cargado el plan de vuelo, es difícil alterar la ruta de forma automatizada basándose en variables externas.
1. * Intervención Manual: Requiere que un operador interactúe con la interfaz para cada vuelo.
1. * Aislamiento de Datos: Dificulta la ingesta de telemetría en tiempo real hacia otros scripts u bases de datos personalizadas para su posterior análisis.
## 3. Justificación del Enfoque Programático: Python
La implementación de scripts en Python mediante la API del simulador (como AirSim/Mavlink) transforma al dron de un simple vehículo teledirigido a un nodo de un sistema informático complejo.

* Automatización Total: Permite la ejecución de misiones de principio a fin (armado, despegue, recorrido y aterrizaje) ejecutando un solo script, garantizando una repetibilidad milimétrica en las simulaciones.
* Lógica Condicional Dinámica: A diferencia de los waypoints estáticos, Python permite insertar bucles y condicionales. El dron puede tomar decisiones en tiempo real (por ejemplo, cambiar de altitud o abortar la misión) si los sensores reportan anomalías.
* Integración y Escalabilidad: El uso de Python facilita la conexión directa de los datos de vuelo con otras bibliotecas de análisis, bases de datos o algoritmos de inteligencia artificial dentro del mismo flujo de trabajo.
## 4. Códigos y Scripts Implementados
Para lograr un sistema integral y desacoplado, la arquitectura del proyecto se dividió en dos capas principales: un entorno de control lógico (Backend) manejado mediante scripts en Python, y una interfaz de visualización (Frontend) estructurada en HTML. A continuación, se detalla la justificación y función de cada uno.
### 4.1. Capa de Visualización y Dashboard (Código .html)
¿Por qué utilizamos HTML? El uso de un archivo .html responde a la necesidad de construir una Interfaz de Usuario (UI) remota y accesible. Separar la visualización gráfica de la lógica de vuelo permite que cualquier usuario o supervisor pueda monitorear la misión desde un navegador web sin necesidad de interactuar con la terminal de comandos o tener el simulador instalado en su equipo. Es el estándar para la construcción de Dashboards de telemetría.

Función y qué hace el código: Este archivo se encarga de definir la estructura visual de la página (el DOM - Document Object Model). Su función principal es crear los contenedores (como tablas, paneles y espacios para gráficos) donde se inyectarán los datos en tiempo real. Actúa como un cliente pasivo que "escucha" los datos que provienen del script principal, mostrando parámetros críticos como altitud, velocidad, coordenadas GPS y estado de la conexión de una manera limpia e interpretable por humanos.

(El código fuente íntegro del archivo HTML se encuentra en el repositorio bajo el archivo index.html)
### 4.2. Capa de Control Lógico y API (Código Python Antiguo - AirSim API)
¿Por qué utilizamos Python? Python es el núcleo operativo del sistema. Se eligió debido a su robustez, su amplia compatibilidad con bibliotecas de análisis de datos y, principalmente, por su integración nativa con la API del simulador (AirSim). Al utilizar Python, pasamos de un control manual a un control programático, donde las decisiones de vuelo y la extracción de telemetría ocurren en milisegundos y de manera totalmente automatizada.

Función y qué hace el código: El script .py cumple un doble propósito fundamental (Control y Comunicación):

* Lógica de Vuelo: Se conecta directamente al simulador, arma los motores del dron, ejecuta el despegue autónomo (takeoff) y envía los comandos matemáticos de posición o velocidad para completar la ruta planificada.
* Extracción y Puente de Datos: Extrae constantemente la telemetría del entorno tridimensional, procesa estos valores y los empaqueta (generalmente en formato JSON) para enviarlos dinámicamente hacia la interfaz gráfica (.html), manteniendo el Dashboard actualizado en tiempo real.
## 5. Evolución de la Arquitectura (Integración de MAVLink y PX4)
Para elevar el rigor técnico del proyecto y acercarlo a los estándares de la industria aeroespacial, se tomó la decisión arquitectónica de abandonar el uso de la API nativa y cerrada del simulador. En su lugar, se implementó una arquitectura de Gemelo Digital (Digital Twin) utilizando el protocolo universal de telecomunicaciones para vehículos no tripulados: MAVLink, en conjunto con el controlador de vuelo de código abierto PX4 en su modalidad SITL (Software-In-The-Loop).

Esta transición se justifica por los siguientes pilares de la ingeniería de software:
* Desacoplamiento Estructural (Separación de Responsabilidades): El sistema ahora divide claramente el "cerebro" lógico del "cuerpo" virtual. El entorno 3D (AirSim) ya no toma decisiones de vuelo; su única función es renderizar el entorno, simular la física pura (gravedad, viento, colisiones) y alimentar los sensores virtuales.
* Fidelidad Física y Control PID Real: Al delegar el control de vuelo a PX4, el dron dejó de moverse como un objeto de videojuego con paradas instantáneas. Ahora, PX4 procesa la inercia, la masa del vehículo y aplica algoritmos de control PID para ajustar dinámicamente las RPM de cada motor virtual, logrando un comportamiento de vuelo hiperrealista (incluyendo fenómenos como el sobreimpulso o overshoot en las curvas).
* Agnosticismo del Hardware (Portabilidad): El uso de MAVLink permite que el equipo de desarrollo programe las misiones en un lenguaje universal. El script de Python actual ignora por completo si está controlando un modelo 3D en Unreal Engine o un dron físico real. Si la placa controladora se traslada a un vehículo físico, el código de la estación terrena no requiere modificación alguna.
### 5.1. Capa de Control Lógico (Código MAVLink) ACTUALIZADO
¿Por qué utilizamos Python con MAVLink? Python actúa como la Estación de Control Terrestre (GCS - Ground Control Station) del sistema. Se eliminó la dependencia directa con el motor gráfico, transformando el script en un nodo de telecomunicaciones independiente. Python ya no le da órdenes al simulador, sino que empaqueta instrucciones de alto nivel (como armar motores, cambiar a modo autónomo o despegar a coordenadas específicas) y las transmite al controlador de vuelo (PX4) mediante puertos UDP locales.

Función y qué hace el código en la nueva arquitectura: El script cumple ahora un rol de orquestación y monitoreo a través de dos flujos de trabajo concurrentes:
* Planificación y Ejecución de Misiones (Modo Offboard): A través del puerto de red, Python establece comunicación con PX4. Realiza el bypass de las comprobaciones de hardware físico (como sensores de batería), inyecta el flujo constante de coordenadas (Setpoints) requerido por el protocolo de seguridad, fuerza el modo de vuelo autónomo (OFFBOARD) y guía al dron punto por punto calculando la distancia vectorial en 3D para transicionar entre waypoints.
* Extracción de Telemetría (Sensor Fusión): En un hilo paralelo, el script escucha pasivamente los paquetes de datos MAVLink del tipo LOCAL_POSITION_NED emitidos por PX4. Estos paquetes contienen la posición geoespacial y cinemática ya filtrada y procesada por el controlador de vuelo. El script extrae estos valores en milisegundos, los formatea y los expone a través de una API REST (Flask) para alimentar la interfaz gráfica dinámica, logrando un ciclo de retroalimentación en tiempo real.
### 5.2. Complicaciones Técnicas Resueltas durante la Implementación
Durante el desarrollo del script final para PX4, se resolvieron problemas críticos de integración:

1. Enrutamiento de Puertos UDP: La conexión por defecto udpin:127.0.0.1:14550 solía entrar en conflicto con otras estaciones terrenas. Se migró a la conexión directa de PX4 utilizando udp:127.0.0.1:14540.
1. Tipado Estricto de C (Float vs Int): La librería pymavlink posee validadores muy estrictos heredados de C. Al intentar enviar comandos de armado (MAV_CMD_COMPONENT_ARM_DISARM) y cambio de modo con números enteros (0, 1), el script colapsaba con el error struct.error: required argument is not a float. Se solucionó forzando todos los argumentos a decimales exactos (0.0, 1.0, etc.).
1. Lógica NED (Aterrizaje Prematuro): El sistema coordenado NED (North-East-Down) invierte el eje Z (negativo hacia el cielo). El bucle de aterrizaje evaluaba erróneamente z > -1.0, provocando que el script finalizara prematuramente mientras el dron seguía a 150 metros. Se corrigió invirtiendo el operador lógico a z < -1.0.
1. Condición de Carrera en Hilos: Se aislaron las lecturas del socket MAVLink al hilo de telemetría de forma exclusiva. El hilo de comando de vuelo ahora asume el éxito de los envíos mediante time.sleep() en lugar de utilizar comandos bloqueantes de lectura, evitando congelamientos de red.

### 5.3 Código Final (PyMavlink robusto para PX4)
```
import time
import csv
import threading
import logging
import math
import traceback
from pymavlink import mavutil
from flask import Flask, render_template, jsonify

log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

app = Flask(__name__)
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0
app.config['TEMPLATES_AUTO_RELOAD'] = True

ALTURA_SEGURA = -150.0  
ARCHIVO_LOG = "mision_mapeo_final.csv"

grabando_telemetria = True
telemetria_actual = { "tiempo": 0, "x": 0.0, "y": 0.0, "z": 0.0, "vel_x": 0.0, "vel_y": 0.0 }
target_actual = { "x": 0.0, "y": 0.0, "z": 0.0 }

print("[SISTEMA] Conectando por UDP a PX4 (Puerto 14540)...")
master = mavutil.mavlink_connection('udp:127.0.0.1:14540')
master.wait_heartbeat()

master.target_system = 1
master.target_component = 1
print(f"[SISTEMA] ¡Conexión establecida con PX4! Dron (ID: {master.target_system}).")

@app.route('/')
def home():
    return render_template('index.html')

@app.route('/api/datos')
def obtener_datos():
    return jsonify(telemetria_actual)

# --- 1. EL COPILOTO: TELEMETRÍA Y FLUJO CONSTANTE ---
def registrar_datos():
    global grabando_telemetria, telemetria_actual
    print("[Copiloto] Bucle de control activo. Manteniendo flujo constante con PX4.")
    start_time = time.time()
    
    while grabando_telemetria:
        try:
            with open(ARCHIVO_LOG, mode='w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(["Tiempo(s)", "X", "Y", "Z", "Vel_X", "Vel_Y"])
                
                while grabando_telemetria:
                    # OFFBOARD Mode en PX4 exige Setpoints constantes
                    master.mav.set_position_target_local_ned_send(
                        0, master.target_system, master.target_component,
                        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                        int(0b110111111000), 
                        target_actual["x"], target_actual["y"], target_actual["z"],
                        0, 0, 0, 0, 0, 0, 0, 0
                    )

                    msg = master.recv_match(type='LOCAL_POSITION_NED', blocking=False)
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
            time.sleep(3)

def navegar_a_punto(target_x, target_y, target_z, tolerancia=2.0):
    print(f"\n[Piloto] Asignando nuevo rumbo a X:{target_x}, Y:{target_y}, Z:{target_z}")
    target_actual["x"] = float(target_x)
    target_actual["y"] = float(target_y)
    target_actual["z"] = float(target_z)
    
    while grabando_telemetria:
        dist_x = target_actual["x"] - telemetria_actual["x"]
        dist_y = target_actual["y"] - telemetria_actual["y"]
        dist_z = target_actual["z"] - telemetria_actual["z"]
        distancia = math.sqrt(dist_x**2 + dist_y**2 + dist_z**2)
        
        if distancia <= tolerancia:
            print(f"📍 Zona alcanzada. Cambiando de objetivo.")
            break
            
        time.sleep(0.5)

# --- 2. EL PILOTO AUTOMÁTICO (SECUENCIA PRINCIPAL) ---
def ejecutar_vuelo():
    global grabando_telemetria
    time.sleep(2) 
    
    try:
        target_actual["x"] = 0.0
        target_actual["y"] = 0.0
        target_actual["z"] = 0.0
        
        print("\n[Piloto] Dando tiempo al Copiloto para inyectar coordenadas (Requisito PX4 Offboard)...")
        time.sleep(3)

        print("[Piloto] Cambiando a modo de vuelo autónomo (OFFBOARD) en PX4...")
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0.0, 
            209.0, 6.0, 0.0, 0.0, 0.0, 0.0, 0.0
        )
        time.sleep(1)

        print("[Piloto] Armando Motores (¡Despegue inminente!)...")
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 
            1.0, 21196.0, 0.0, 0.0, 0.0, 0.0, 0.0
        )
        time.sleep(3)
        print("[Piloto] Motores armados exitosamente.")

        print(f"[Piloto] Sincronizando Copiloto y ejecutando despegue a {abs(ALTURA_SEGURA)} metros...")
        target_actual["z"] = ALTURA_SEGURA 

        while telemetria_actual["z"] > (ALTURA_SEGURA + 1.0):
            time.sleep(0.5)

        puntos_ruta = [
            (200, 0, ALTURA_SEGURA),
            (200, 200, ALTURA_SEGURA),
            (0, 200, ALTURA_SEGURA),
            (-200, 200, ALTURA_SEGURA),
            (-200, 0, ALTURA_SEGURA),
            (-200, -200, ALTURA_SEGURA),
            (0, -200, ALTURA_SEGURA),
            (200, -200, ALTURA_SEGURA),
            (200, 0, ALTURA_SEGURA),
            (0, 0, ALTURA_SEGURA)
        ]

        print("\n[Piloto] Altura segura alcanzada. Iniciando ruta de mapeo...")
        for punto in puntos_ruta:
            navegar_a_punto(punto[0], punto[1], punto[2])

        print("\n[Piloto] Misión completada. Iniciando Aterrizaje...")
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND, 
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        )

        print("[Piloto] Descendiendo... manteniendo telemetría activa.")
        # El Z es negativo hacia arriba, así que mientras sea menor a -1.0 significa que sigue en el aire
        while telemetria_actual["z"] < -1.0:
            time.sleep(0.5)
            
        print("[Piloto] Dron en tierra. Finalizando sesión de vuelo...")
        time.sleep(3)

        grabando_telemetria = False
        print(f"\n--- Operación finalizada con éxito ---")
        
    except Exception as e:
        print(f"\n[ERROR DE VUELO] Simulación interrumpida: {e}")
        traceback.print_exc()
        grabando_telemetria = False

if __name__ == '__main__':
    threading.Thread(target=registrar_datos, daemon=True).start()
    threading.Thread(target=ejecutar_vuelo, daemon=True).start()
    
    puerto_actual = 5001
    while puerto_actual < 5020: 
        try:
            print(f"\n" + "="*50)
            print(f"✅ ESTACIÓN TERRENA LISTA EN: http://127.0.0.1:{puerto_actual}")
            print("="*50 + "\n")
            app.run(host='0.0.0.0', port=puerto_actual, use_reloader=False)
            break
        except OSError:
            puerto_actual += 1
```
## 6. Capa de Monitoreo y Verificación todos los entornos + (QGroundControl)
¿Por qué utilizamos QGroundControl en paralelo con Python? QGroundControl (QGC) se integra como una Estación de Control Terrestre (GCS) complementaria enfocada exclusivamente en la telemetría visual y validación geoespacial de la misión. Mientras el script de Python opera como el controlador lógico primario (Companion Computer), QGC actúa como un auditor externo pasivo. Esto permite visualizar el comportamiento del gemelo digital y el estado de los subsistemas sin interferir en el bucle de control principal.

Arquitectura de Red y Resolución de Puertos: Para lograr la coexistencia de ambos sistemas de control sin generar colisiones de sockets (WinError 10013) ni bloqueos por conflictos de identidad en la red MAVLink (System ID), se aprovecha la capacidad de ruteo múltiple del controlador PX4. QGC consume los datos a través del puerto UDP estándar 14550, mientras que el script de Python establece una conexión bidireccional directa y libre de cortafuegos mediante el puerto UDP 14540 (canal Onboard).