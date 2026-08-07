## 1. Contexto y Justificación
El proyecto comenzó con la adopción de PX4 como el controlador de vuelo autónomo primario y fundacional. Su elección se basó en su altísimo prestigio dentro del entorno académico, de investigación de robótica aérea y su adopción estandarizada en la industria aeronáutica comercial (Auterion, Yuneec, entre otros). Toda la arquitectura de simulación original del proyecto (AirSim + Unreal Engine + scripts Python) se estructuró y diseñó para interactuar nativamente con las exigencias de red y seguridad propias de PX4, permitiendo validar la viabilidad del concepto de Digital Twin (Gemelo Digital) y vuelos sin intervención humana en modalidad OFFBOARD.

## 2. ¿Qué es PX4 y por qué es el estándar del proyecto?
PX4 es un software de control de vuelo de código abierto enfocado fuertemente en desarrolladores de sistemas robóticos y flotas de drones autónomos. Sus características técnicas dictaron la forma en que se construyó nuestra estación terrena.
### 2.1 Estandarización MAVLink y API Orientada a Desarrolladores
PX4 basa todas sus telecomunicaciones externas en el protocolo MAVLink. Sin embargo, su mayor fortaleza radica en el Modo OFFBOARD. Este modo de vuelo está específicamente diseñado desde su base para ceder el control total del vehículo a un computador externo (Companion Computer). En lugar de seguir una ruta pregrabada de forma estática, PX4 delega las decisiones a nuestro código en Python, quien le inyecta coordenadas, velocidades o trayectorias calculadas en milisegundos basándose en factores externos, haciendo a este firmware ideal para sistemas robóticos complejos.
### 2.2 Estimación de Estado (EKF2)
PX4 emplea filtros Extended Kalman Filter de segunda generación (EKF2) que logran una fusión de sensores de grado investigativo. Procesa y reconcilia datos conflictivos entre la IMU, GPS, Magnetómetros y Odometría Visual con una precisión extrema, lo que se traduce en un vuelo simulado hiperrealista frente a ráfagas de viento y colisiones en Unreal Engine.
## 3. Hardware Compatible (El Ecosistema Pixhawk)
A diferencia de sistemas multipropósito, el despliegue físico de PX4 se recomienda y certifica sobre la familia de hardware Pixhawk FMU (Flight Management Unit). Esta rigidez asegura que el código probado en el simulador se comporte exactamente igual en el mundo real.

* Soluciones de Grado Industrial (Holybro & CUAV): Placas como Pixhawk 6C o Pixhawk 6X son el hardware de referencia global para desplegar PX4.
* Kits de Desarrollo Robótico: La transición de la simulación a un dron físico se realiza generalmente a través de plataformas pre-ensambladas y estandarizadas como el Holybro X500 V2. Estos kits minimizan los problemas eléctricos o de vibración mecánica, permitiendo a los investigadores enfocarse netamente en la programación de inteligencia artificial o visión computacional de alto nivel.
## 4. Integración Práctica con la Arquitectura del Proyecto
La integración de PX4 exige configuraciones estrictas, tanto a nivel de sincronización temporal en la simulación como en la lógica de seguridad programática.
### 4.1 Modificación en el Entorno Virtual (AirSim)
Para que el motor Unreal Engine funcione en simbiosis con PX4, el archivo settings.json debe habilitar el modo LockStep. El LockStep congela virtualmente el tiempo en el simulador hasta que PX4 confirme que ha terminado de procesar los datos de los sensores, asegurando que el simulador y el dron jamás se desincronicen, incluso si el PC sufre caídas de fotogramas por segundo (FPS).

**Configuración settings.json para PX4:**
```
{
  "SettingsVersion": 1.2,
  "SimMode": "Multirotor",
  "ClockType": "SteppableClock",
  "Vehicles": {
    "PX4": {
      "VehicleType": "PX4Multirotor",
      "UseSerial": false,
      "LockStep": true,
      "UseTcp": true,
      "TcpPort": 4560,
      "ControlPort": 14580,
      "LocalHostIp": "127.0.0.1"
    }
  }
}
```
### 4.2 Ejecución del Entorno SITL (Linux / Ubuntu)
La inicialización de PX4 en simulación requiere invocar el compilador nativo desde el directorio raíz del firmware dentro de Ubuntu.

**Comando de inicialización:**
```
cd ~/PX4-Autopilot
export PX4_SIM_HOSTNAME=127.0.0.1
make px4_sitl none_iris
```
Al iniciarse, PX4 buscará automáticamente conectarse a AirSim mediante el puerto TCP 4560 y expondrá el puerto de telemetría y comandos UDP 14540, el cual será consumido por los scripts en Python.
### 4.3 Modificaciones y Lógica Restrictiva de Control (PyMavlink)
Controlar a PX4 programáticamente exige el cumplimiento de medidas de seguridad (failsafes) que no están presentes en otros sistemas de vuelo:

1. Inyección de Setpoints Previa: Para que PX4 acepte el comando de entrar en modo OFFBOARD, es un requisito técnico obligatorio que el script en Python le inyecte coordenadas de destino (Setpoints) al menos durante 1 segundo consecutivo antes de la petición de cambio de modo. Si esto no ocurre, PX4 rechaza la petición por seguridad.
1. Transmisión Ininterrumpida: Una vez en vuelo Offboard, el script debe enviar un setpoint a una tasa mayor a 2 Hz (más de dos veces por segundo). Si Python se congela y deja de enviar coordenadas por más de 500 milisegundos, PX4 activará un failsafe de emergencia y abortará el modo de vuelo autónomo.
1. Comportamiento Espacial Nativo: A diferencia de otros firmwares que exigen un comando literal de "despegue" (TAKEOFF), cuando PX4 está en Offboard simplemente obedece vectores espaciales. Si se le envía una coordenada Z negativa (altitud), el vehículo encenderá rotores y ascenderá de forma fluida hacia ese punto.
1. Tipado Estricto Float: Como PX4 trabaja con matemáticas de alta precisión, la librería pymavlink rechaza enteros (ej. 0). Es forzoso definir comandos con punto decimal (0.0).
1. Sincronización de Armado (Eliminación de Force Arm): En versiones previas del código se utilizaba el parámetro de fuerza (21196.0) para obligar el armado de motores evadiendo chequeos del sistema. Para garantizar operaciones seguras y respetar la máquina de estados de PX4, esta práctica fue sustituida por el comando de armado estándar puro (parámetro 0.0), seguido de una rutina de validación telemétrica (master.motors_armed_wait()). Esto garantiza que el script no intente despegar hasta recibir la confirmación explícita del dron.
### 4.4 Ejemplo Práctico de Orquestación y Seguridad en PX4

```
# 1. Preparación de Seguridad (Inyección de coordenadas falsas)
print("[Piloto] Inyectando coordenadas previas (Requisito PX4 Offboard)...")
for _ in range(15):
    master.mav.set_position_target_local_ned_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        int(0b110111111000), 
        0, 0, ALTURA_SEGURA, 
        0, 0, 0, 0, 0, 0, 0, 0
    )
    time.sleep(0.1)

# 2. Solicitar Modo Offboard (Ya es seguro hacerlo)
print("[Piloto] Cambiando a modo de vuelo autónomo (OFFBOARD) en PX4...")
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0.0, 
    209.0, 6.0, 0.0, 0.0, 0.0, 0.0, 0.0
)
time.sleep(1)

# 3. Armar Motores (Esperando confirmación sin forzar)
print("[FLIGHT_CTRL] Enviando comando de armado (ARM_DISARM)...")
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 
    1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
)
print("[MAVLINK] Esperando confirmación de armado vía telemetría...")
master.motors_armed_wait()
print("[FLIGHT_CTRL] Confirmación recibida. Motores armados exitosamente.")


# 4. Despegue (PX4 sube automáticamente al recibir el Vector Z)
target_actual["z"] = ALTURA_SEGURA 
while telemetria_actual["z"] > (ALTURA_SEGURA + 1.0):
    time.sleep(0.5)
```
## Código final para PX4
```
import time
import csv
import threading
import logging
import math
import traceback
from pymavlink import mavutil
from flask import Flask, render_template, jsonify

# Configuración de logs de Flask (suprimir advertencias menores)
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

app = Flask(__name__)
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0
app.config['TEMPLATES_AUTO_RELOAD'] = True

# --- PARÁMETROS DE VUELO Y TELEMETRÍA ---
ALTURA_SEGURA = -150.0  # Altitud de seguridad en metros (convención NED)
ARCHIVO_LOG = "mision_mapeo_final.csv"

grabando_telemetria = True
telemetria_actual = { 
    "tiempo": 0, "x": 0.0, "y": 0.0, "z": 0.0, 
    "vel_x": 0.0, "vel_y": 0.0 
}
target_actual = { "x": 0.0, "y": 0.0, "z": 0.0 }

# --- CONEXIÓN MAVLINK ---
print("[MAVLINK] Estableciendo conexión UDP con PX4 (Puerto 14540)...")
master = mavutil.mavlink_connection('udp:127.0.0.1:14540')
master.wait_heartbeat()

master.target_system = 1
master.target_component = 1
print(f"[MAVLINK] Conexión establecida. Target system ID: {master.target_system}")

# --- ENDPOINTS API LOCAL ---
@app.route('/')
def home():
    return render_template('index.html')

@app.route('/api/datos')
def obtener_datos():
    return jsonify(telemetria_actual)

# --- PROCESAMIENTO DE TELEMETRÍA Y SETPOINTS CONTINUOS ---
def registrar_datos():
    global grabando_telemetria, telemetria_actual
    print("[SYSTEM] Hilo de telemetría y transmisión de setpoints iniciado.")
    start_time = time.time()
    
    while grabando_telemetria:
        try:
            with open(ARCHIVO_LOG, mode='w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(["Tiempo(s)", "X", "Y", "Z", "Vel_X", "Vel_Y"])
                
                while grabando_telemetria:
                    # Transmisión continua del setpoint actual requerida por el modo OFFBOARD de PX4
                    master.mav.set_position_target_local_ned_send(
                        0, master.target_system, master.target_component,
                        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                        int(0b110111111000), 
                        target_actual["x"], target_actual["y"], target_actual["z"],
                        0, 0, 0, 0, 0, 0, 0, 0
                    )
                    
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
                        
                        print(f"[TELEMETRY] T: {tiempo_actual}s | X: {telemetria_actual['x']} | Y: {telemetria_actual['y']} | Z: {telemetria_actual['z']}")
                        
            break 
        except PermissionError:
            print(f"[ERROR] Permiso denegado al escribir en {ARCHIVO_LOG}. Reintentando...")
            time.sleep(3)

# --- NAVEGACIÓN BASADA EN WAYPOINTS ---
def navegar_a_punto(target_x, target_y, target_z, tolerancia=4.0):
    print(f"[NAV] Asignando nuevo setpoint -> X:{target_x}, Y:{target_y}, Z:{target_z}")
    target_actual["x"] = float(target_x)
    target_actual["y"] = float(target_y)
    target_actual["z"] = float(target_z)
    
    while grabando_telemetria:
        dist_x = target_actual["x"] - telemetria_actual["x"]
        dist_y = target_actual["y"] - telemetria_actual["y"]
        dist_z = target_actual["z"] - telemetria_actual["z"]
        distancia = math.sqrt(dist_x**2 + dist_y**2 + dist_z**2)
        
        if distancia <= tolerancia:
            print("[NAV] Waypoint alcanzado satisfactoriamente.")
            break
            
        time.sleep(0.1)

# --- RUTINA PRINCIPAL DE VUELO ---
def ejecutar_vuelo():
    global grabando_telemetria
    time.sleep(2) 
    
    try:
        target_actual["x"] = 0.0
        target_actual["y"] = 0.0
        target_actual["z"] = 0.0
        
        print("[SYSTEM] Estabilizando parámetros de control iniciales...")
        time.sleep(2)

        print("[FLIGHT_CTRL] Solicitando modo de vuelo: OFFBOARD (PX4)")
        # Transmisión directa de comando MAV_CMD_DO_SET_MODE para modo OFFBOARD
        master.mav.command_long_send(master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 209.0, 6.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        time.sleep(1)

        print("[FLIGHT_CTRL] Enviando comando de armado (ARM_DISARM)...")
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        )
        print("[MAVLINK] Esperando confirmación de armado vía telemetría...")
        master.motors_armed_wait()
        print("[FLIGHT_CTRL] Confirmación recibida. Motores armados exitosamente.")

        print(f"[NAV] Ejecutando despegue autónomo hacia altitud: {abs(ALTURA_SEGURA)}m")
        target_actual["z"] = ALTURA_SEGURA
        
        # Secuencia de espera para alcanzar la altitud de despegue
        navegar_a_punto(0, 0, ALTURA_SEGURA, tolerancia=2.0)

        # Matriz de ruta planificada para mapeo
        puntos_ruta = [
            (200.0, 0.0, ALTURA_SEGURA), (200.0, 200.0, ALTURA_SEGURA),
            (0.0, 200.0, ALTURA_SEGURA), (-200.0, 200.0, ALTURA_SEGURA),
            (-200.0, 0.0, ALTURA_SEGURA), (-200.0, -200.0, ALTURA_SEGURA),
            (0.0, -200.0, ALTURA_SEGURA), (200.0, -200.0, ALTURA_SEGURA),
            (200.0, 0.0, ALTURA_SEGURA), (0.0, 0.0, ALTURA_SEGURA)
        ]

        print("[NAV] Altitud de seguridad alcanzada. Iniciando ruta de mapeo.")
        for punto in puntos_ruta:
            navegar_a_punto(punto[0], punto[1], punto[2])

        print("[FLIGHT_CTRL] Misión completada. Iniciando secuencia de aterrizaje.")
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND, 
            0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        )

        print("[NAV] Descenso en progreso...")
        while telemetria_actual["z"] < -1.0:
            time.sleep(0.5)
            
        print("[FLIGHT_CTRL] Vehículo en tierra. Esperando desarmado automático.")
        time.sleep(3)

        grabando_telemetria = False
        print("[SYSTEM] Rutina de vuelo finalizada correctamente.")
        
    except Exception as e:
        print(f"[ERROR] Excepción detectada durante la secuencia de vuelo: {e}")
        traceback.print_exc()
        grabando_telemetria = False 

# ==============================================================
# BLOQUE PRINCIPAL (ENTRY POINT)
# ==============================================================
if __name__ == '__main__':
    print("[SYSTEM] Iniciando servicios en segundo plano...")
    threading.Thread(target=registrar_datos, daemon=True).start()
    threading.Thread(target=ejecutar_vuelo, daemon=True).start()
    
    # Asignación de puerto estático para evitar colisiones
    puerto_actual = 5001
    while puerto_actual < 5020: 
        try:
            print("-" * 60)
            print(f"[GCS] Estación Terrena activa en: http://127.0.0.1:{puerto_actual}")
            print("-" * 60)
            app.run(host='0.0.0.0', port=puerto_actual, use_reloader=False)
            break
        except OSError:
            puerto_actual += 1
