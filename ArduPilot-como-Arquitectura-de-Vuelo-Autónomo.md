## 1. Contexto y Justificación del Análisis
El presente documento surge como una medida de mitigación frente a las actuales dificultades logísticas y de importación de hardware específico para ecosistemas PX4 en Chile. La alta demanda, los quiebres de stock en proveedores locales y los tiempos de espera prolongados en aduanas representan un riesgo crítico para el avance continuo del proyecto.
Por lo tanto, se plantea la investigación de ArduPilot como sistema de control de vuelo alternativo. El objetivo es asegurar que la arquitectura de software actual (Simulador, Contenedores, Scripts de Control) mantenga su validez tecnológica y pueda desplegarse en una gama mucho más amplia y accesible de controladores de vuelo físicos.

## 2. ¿Qué es ArduPilot y por qué es la alternativa ideal frente a PX4?
ArduPilot es una de las suites de software de código abierto más maduras y utilizadas a nivel mundial para el control de vehículos autónomos. Su arquitectura modular no solo soporta multirrotores (ArduCopter), sino también aviones de ala fija, rovers, submarinos y antenas rastreadoras.
Para el contexto específico de este proyecto, ArduPilot se presenta como la alternativa natural y de menor fricción frente a PX4 por las siguientes razones técnicas.
### 2.1 Estandarización del Protocolo MAVLink
Ambos sistemas (PX4 y ArduPilot) utilizan MAVLink (Micro Air Vehicle Link) como su lenguaje de comunicación principal.
Esto es crítico para la arquitectura del proyecto, ya que significa que las estaciones de tierra (QGroundControl, Mission Planner) y, más importante aún, los scripts desarrollados en Python utilizando la biblioteca pymavlink, no requieren ser reescritos desde cero.
Las estructuras de los mensajes MAVLink, incluyendo el envío de coordenadas, lectura de telemetría y recepción de información del vehículo, mantienen prácticamente la misma estructura, permitiendo reutilizar gran parte del software ya desarrollado.

### 2.2 Filtros de Estimación de Estado (EKF)
ArduPilot utiliza Extended Kalman Filters (EKF3) altamente optimizados para realizar la estimación del estado del vehículo.
El sistema fusiona información proveniente de múltiples sensores, incluyendo:
* 	GPS 
* 	Unidad de Medición Inercial (IMU) 
* 	Barómetro 
* 	Odometría Visual 
Gracias a este proceso de fusión de sensores, el sistema posee una elevada tolerancia a fallos.
Si alguno de los sensores deja de entregar información durante el vuelo, el EKF implementa mecanismos de redundancia que permiten mantener la estabilidad del vehículo y continuar la misión de forma segura.
Esta característica resulta especialmente importante para operaciones completamente autónomas.

### 2.3 Soporte Avanzado para Entornos Simulados (SITL)
El entorno Software In The Loop (SITL) de ArduPilot constituye uno de los sistemas de simulación más completos disponibles para plataformas UAV.
Permite:
* 	Ejecutar el firmware completo del controlador de vuelo. 
* 	Simular condiciones reales de operación. 
* 	Introducir fallos de sensores. 
* 	Modificar parámetros ambientales. 
* 	Simular viento. 
* 	Simular interferencias. 
* 	Ajustar parámetros físicos del vehículo. 
Además, SITL mantiene compatibilidad directa con motores gráficos como Unreal Engine mediante AirSim, permitiendo validar algoritmos de navegación antes de su implementación en hardware físico.
Esta equivalencia entre simulación y operación real reduce considerablemente los riesgos durante las etapas de prueba.

### 2.4 Comunidad y Documentación
ArduPilot posee una de las comunidades de desarrollo más grandes dentro del ecosistema de robótica de código abierto.
Esto proporciona ventajas importantes para el proyecto:
* 	Actualizaciones constantes. 
* 	Corrección rápida de errores. 
* 	Gran cantidad de documentación técnica. 
* 	Compatibilidad con hardware de terceros. 
* 	Foros especializados. 
* 	Amplio soporte comunitario. 
Todo ello facilita la integración de nuevos dispositivos y disminuye los tiempos de resolución de problemas durante el desarrollo.

## 3. Hardware Compatible (Estrategia de mitigación ante problemas de suministro)
La principal vulnerabilidad actual del proyecto es la dependencia de hardware específico, particularmente de kits asociados al ecosistema PX4, cuyos quiebres de stock en Chile afectan directamente el cronograma de desarrollo.
ArduPilot reduce este riesgo gracias a su compatibilidad con un ecosistema de hardware mucho más amplio, descentralizado y disponible internacionalmente.
### 3.1 Controladores de Vuelo (Flight Controllers - FC) Basados en STM32
ArduPilot es independiente del fabricante del controlador de vuelo.
La única condición es que la placa utilice microcontroladores compatibles, principalmente de la familia STM32:
* 	STM32F4 
* 	STM32F7 
* 	STM32H7 
Esto permite disponer de múltiples alternativas de adquisición.

Estándar Pixhawk (Solución Empresarial / Académica)
Fabricantes como Holybro y CUAV producen la familia Pixhawk, incluyendo modelos como:
* 	Pixhawk 6C 
* 	Pixhawk 6X 
Aunque ocasionalmente presentan problemas de disponibilidad, cualquier placa preparada originalmente para PX4 puede ejecutar ArduPilot mediante un proceso de flasheo del firmware, sin requerir modificaciones físicas.

Sistemas CubePilot (Solución de Alta Gama)
El ecosistema CubePilot, compuesto por modelos como:
* 	Cube Orange 
* 	Cube Black 
representa la solución premium para ArduPilot.
Sus principales ventajas incluyen:
* 	Triple redundancia de sensores. 
* 	IMUs aisladas mecánicamente. 
* 	Mayor resistencia a vibraciones. 
* 	Uso industrial. 
* 	Alta disponibilidad internacional. 

Controladoras de la Industria FPV (Solución de Emergencia y Bajo Costo)
Esta constituye una de las principales fortalezas logísticas de ArduPilot.
Fabricantes como:
* 	Matek Systems 
* 	SpeedyBee 
* 	Kakute 
producen millones de placas destinadas originalmente a drones FPV.
Estas placas presentan ventajas importantes:
•	Bajo costo. 
•	Tamaño reducido. 
•	Disponibilidad permanente. 
•	Fácil adquisición en Chile. 
•	Importación rápida mediante AliExpress. 
ArduPilot ha sido adaptado para funcionar completamente sobre estas plataformas, permitiendo convertir hardware económico en sistemas completos de vuelo autónomo.

### 3.2 Integración de Periféricos (Plug & Play)
La migración hacia ArduPilot no requiere reemplazar los sensores previamente adquiridos.

Módulos GPS / RTK
ArduPilot soporta cualquier módulo compatible con el protocolo U-Blox, incluyendo:
* 	Here3 
* 	Here4 
* 	M8N 
* 	M10 

Telemetría
El sistema es compatible con:
* 	Radios SiK de 915 MHz. 
* 	ESP8266. 
* 	Telemetría mediante Wi-Fi. 

## 4. Integración Práctica con la Arquitectura del Proyecto
La migración hacia ArduPilot mantiene intacta la arquitectura principal del proyecto. La infraestructura basada en Docker, AirSim y scripts Python continúa siendo válida, requiriendo únicamente modificaciones puntuales relacionadas con la configuración de red y los modos de vuelo. Además, durante la integración en vivo, se resolvieron complicaciones técnicas críticas de sincronización y armado en los scripts de control.

### 4.1 Modificación en el Entorno Virtual (AirSim)
AirSim soporta ArduPilot de forma nativa. Para establecer el puente de comunicación entre ambos sistemas es necesario modificar el archivo settings.json. El cambio principal consiste en utilizar los puertos UDP correspondientes a ArduPilot, reemplazando los utilizados habitualmente por PX4.

Configuración settings.json para ArduPilot:
```
{
  "SettingsVersion": 1.2,
  "SimMode": "Multirotor",
  "Vehicles": {
    "ArduCopter": {
      "VehicleType": "ArduCopter",
      "UseSerial": false,
      "LocalHostIp": "0.0.0.0",
      "UdpIp": "127.0.0.1",
      "UdpPort": 9003,
      "ControlPortIp": "127.0.0.1",
      "ControlPort": 9002,
      "UseTcp": true
    }
  }
}
```
### NOTE

Es vital establecer LocalHostIp en 0.0.0.0 para garantizar que la red virtual de WSL (Ubuntu) pueda enrutar los paquetes UDP hacia el entorno de Windows donde corre Unreal Engine.
### 4.2 Ejecución del Entorno SITL
La inicialización del entorno de simulación bajo Linux (WSL2) utiliza el script sim_vehicle.py, el cual ejecuta simultáneamente el firmware ArduPilot y la consola MAVProxy. MAVProxy permite distribuir la telemetría hacia múltiples destinos, incluyendo AirSim  y los scripts de la estación terrena

Comando de inicialización:
```
cd ~/ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter -f airsim-copter --console --map
```
### 4.3 Modificaciones en la Lógica de Control (Python/PyMavlink)
El impacto sobre el código fuente resulta mínimo. La diferencia principal entre PX4 y ArduPilot corresponde al modo lógico utilizado para ejecutar misiones autónomas.

* PX4: Utiliza el modo OFFBOARD. Para habilitar este modo, PX4 exige recibir continuamente un flujo de setpoints superior a 2 Hz antes de aceptar el cambio de modo.
* ArduPilot: Utiliza el modo GUIDED. Una vez activado este modo, el controlador permanece esperando pasivamente la llegada de comandos MAVLink, como órdenes de despegue, navegación o movimiento espacial, sin necesidad de transmitir continuamente setpoints antes de iniciar la misión.

### Complicaciones Técnicas Resueltas durante la Implementación:

A. **Condición de Carrera en Hilos de MAVLink (Thread Racing)**

Al utilizar dos hilos simultáneos (uno leyendo telemetría en vivo para el Dashboard y otro orquestando el vuelo), la librería pymavlink sufría bloqueos críticos. Como el socket no es thread-safe para lectura concurrente, los hilos "robaban" los paquetes MAVLink del otro, lo que congelaba la secuencia de despegue o interrumpía el envío de datos.

**Solución**:
Se implementó una estrategia híbrida para la convivencia de los hilos:

1. Retardos controlados para transiciones menores: Para operaciones que no presentan un riesgo crítico inmediato (como la solicitud del modo GUIDED), se eliminaron las esperas bloqueantes y se reemplazaron por retardos controlados (time.sleep()).
1. Filtrado selectivo y Timeouts: Para permitir el uso seguro de funciones críticas bloqueantes en el hilo principal (como master.motors_armed_wait()), el hilo de telemetría fue optimizado. Se configuró su función de lectura (recv_match) para buscar y extraer únicamente los paquetes de posicionamiento (type='LOCAL_POSITION_NED') y se le asignó un timeout (tiempo límite) no bloqueante. Esto evita que el hilo de telemetría acapare el socket de forma indefinida, reduciendo drásticamente las colisiones y permitiendo que la confirmación de armado llegue exitosamente al hilo de control.

B. **Integridad de los Chequeos de Seguridad (Pre-Arm Checks) y Sincronización de Armado**

En las fases tempranas de simulación (SITL), la inicialización de los sensores virtuales y la adquisición de la señal satelital (GPS 3D Lock) por parte del filtro EKF presentaban tiempos de espera prolongados. Si el script enviaba la orden de despegue durante este periodo, ArduPilot la ignoraba por seguridad. Inicialmente, esto se evadió mediante una mala práctica: apagar las comprobaciones del sistema inyectando el parámetro ARMING_CHECK = 0 e instruyendo un "force arm" (parámetro 21196), lo cual obligaba al dron a encender motores sin importar su estado.

**Solución**:
Para cumplir con los estándares de seguridad aeronáutica y garantizar que el código sea directamente escalable a un dron físico sin riesgo de accidentes, se erradicó cualquier evasión de seguridad y se rediseñó la lógica de encendido para respetar la máquina de estados nativa de ArduPilot:

1. **Restauración de los Pre-Arm Checks**: Se eliminó la inyección de ARMING_CHECK = 0. Ahora el script de Python delega la responsabilidad de seguridad a ArduPilot, permitiendo que valide correctamente el estado de la IMU, la brújula y el GPS antes de autorizar cualquier vuelo.
1. **Armado Estándar**: Se removió el parámetro de fuerza (21196) y se reemplazó por el comando de armado estándar puro (MAV_CMD_COMPONENT_ARM_DISARM).
1.** Validación Telemétrica Asíncrona (Event-Driven)**: Al depender nuevamente de los chequeos de seguridad, el armado ya no es instantáneo. Para evitar que el script envíe la orden de despegue (TAKEOFF) prematuramente, se implementó un bloqueo de hilo controlado mediante master.motors_armed_wait(). Esta instrucción pausa la rutina de vuelo y "escucha" el flujo de MAVLink hasta recibir el paquete telemétrico explícito que confirma que los motores entraron en estado ARMED. Solo entonces, el script procede con el despegue.

Ejemplo de Adaptación del Código (PyMavlink robusto para ArduPilot):
```
# 1. Cambiar a Modo Autónomo (Thread-safe, sin bloquear la lectura)
print("[FLIGHT_CTRL] Solicitando modo de vuelo: GUIDED")
master.set_mode('GUIDED')
time.sleep(2)

# 2. Armar Motores (Respetando rigurosamente los Pre-Arm Checks)
print("[FLIGHT_CTRL] Enviando comando de armado estándar (ARM_DISARM)...")
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 
    1, 0, 0, 0, 0, 0, 0  # <--- Comando estándar puro
)
        
# 3. Esperar confirmación basada en eventos de telemetría
print("[MAVLINK] Esperando confirmación de armado vía telemetría...")
master.motors_armed_wait()  # <--- El hilo orquestador pausa a la espera del HEARTBEAT
print("[FLIGHT_CTRL] Confirmación recibida. Motores armados exitosamente.")

# 4. Despegue Seguro
print(f"[NAV] Ejecutando comando de despegue (TAKEOFF) hacia altitud: {abs(ALTURA_SEGURA)}m")
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 
    0, 0, 0, 0, 0, 0, abs(ALTURA_SEGURA)
)

```
## Código final para ArduPilot 
```
import time
import csv
import threading
import logging
import math
from pymavlink import mavutil
from flask import Flask, render_template, jsonify

# Configuración de logs de Flask (suprimir advertencias menores)
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

app = Flask(__name__)
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0
app.config['TEMPLATES_AUTO_RELOAD'] = True

# --- PARÁMETROS DE VUELO Y TELEMETRÍA ---
ALTURA_SEGURA = -150  # Altitud de seguridad en metros (convención NED)
ARCHIVO_LOG = "mision_mapeo_ardupilot.csv"

grabando_telemetria = True
telemetria_actual = { "tiempo": 0, "x": 0.0, "y": 0.0, "z": 0.0, "vel_x": 0.0, "vel_y": 0.0 }
target_actual = { "x": 0.0, "y": 0.0, "z": 0.0 }

# --- CONEXIÓN MAVLINK ---
print("[MAVLINK] Estableciendo conexión TCP con ArduPilot (Puerto 5762)...")
master = mavutil.mavlink_connection('tcp:127.0.0.1:5762', source_system=254)
master.wait_heartbeat()
print(f"[MAVLINK] Conexión establecida. Target system ID: {master.target_system}")

# Solicitud de flujo de telemetría a 10 Hz
master.mav.request_data_stream_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL,
    10,
    1
)

# --- ENDPOINTS API LOCAL ---
@app.route('/')
def home():
    return render_template('index.html')

@app.route('/api/datos')
def obtener_datos():
    return jsonify(telemetria_actual)

# --- PROCESAMIENTO DE TELEMETRÍA ---
def registrar_datos():
    global grabando_telemetria, telemetria_actual
    print("[SYSTEM] Hilo de telemetría iniciado.")
    start_time = time.time()
    
    while grabando_telemetria:
        try:
            with open(ARCHIVO_LOG, mode='w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(["Tiempo(s)", "X", "Y", "Z", "Vel_X", "Vel_Y"])
                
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
                        
                        print(f"[TELEMETRY] T: {tiempo_actual}s | X: {telemetria_actual['x']} | Y: {telemetria_actual['y']} | Z: {telemetria_actual['z']}")
                        
            break 
        except PermissionError:
            print(f"[ERROR] Permiso denegado al escribir en {ARCHIVO_LOG}. Reintentando...")
            time.sleep(3)

# --- NAVEGACIÓN BASADA EN WAYPOINTS ---
def navegar_a_punto(target_x, target_y, target_z, tolerancia=2.0):
    print(f"[NAV] Asignando nuevo setpoint -> X:{target_x}, Y:{target_y}, Z:{target_z}")
    target_actual["x"] = float(target_x)
    target_actual["y"] = float(target_y)
    target_actual["z"] = float(target_z)
    
    while grabando_telemetria:
        master.mav.set_position_target_local_ned_send(
            0, master.target_system, master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            int(0b110111111000), 
            target_actual["x"], target_actual["y"], target_actual["z"],
            0, 0, 0, 0, 0, 0, 0, 0
        )
        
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

        print("[FLIGHT_CTRL] Solicitando modo de vuelo: GUIDED")
        master.set_mode('GUIDED')
        time.sleep(2)

        print("[FLIGHT_CTRL] Enviando comando de armado (ARM_DISARM)...")
        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 
            1, 0, 0, 0, 0, 0, 0
        )
        
        print("[MAVLINK] Esperando confirmación de armado vía telemetría...")
        master.motors_armed_wait()
        print("[FLIGHT_CTRL] Confirmación recibida. Motores armados exitosamente.")

        print(f"[NAV] Ejecutando comando de despegue (TAKEOFF) hacia altitud: {abs(ALTURA_SEGURA)}m")
        target_actual["z"] = ALTURA_SEGURA 

        master.mav.command_long_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 
            0, 0, 0, 0, 0, 0, abs(ALTURA_SEGURA)
        )
        
        while telemetria_actual["z"] > (ALTURA_SEGURA + 1):
            time.sleep(0.5)

        # Matriz de ruta planificada para mapeo
        puntos_ruta = [
            (200, 0, ALTURA_SEGURA), (200, 200, ALTURA_SEGURA),
            (0, 200, ALTURA_SEGURA), (-200, 200, ALTURA_SEGURA),
            (-200, 0, ALTURA_SEGURA), (-200, -200, ALTURA_SEGURA),
            (0, -200, ALTURA_SEGURA), (200, -200, ALTURA_SEGURA),
            (200, 0, ALTURA_SEGURA), (0, 0, ALTURA_SEGURA)
        ]

        print("[NAV] Altitud de seguridad alcanzada. Iniciando ruta de mapeo.")
        for punto in puntos_ruta:
            navegar_a_punto(punto[0], punto[1], punto[2])

        print("[FLIGHT_CTRL] Misión completada. Solicitando modo de vuelo: LAND")
        master.set_mode('LAND')

        print("[NAV] Descenso en progreso...")
        while telemetria_actual["z"] < -0.5:
            time.sleep(0.5)
            
        print("[FLIGHT_CTRL] Vehículo en tierra. Esperando desarmado automático.")
        time.sleep(3)

        grabando_telemetria = False
        print("[SYSTEM] Rutina de vuelo finalizada correctamente.")
        
    except Exception as e:
        print(f"[ERROR] Excepción detectada durante la secuencia de vuelo: {e}")
        grabando_telemetria = False

# ==============================================================
# BLOQUE PRINCIPAL (ENTRY POINT)
# ==============================================================
if __name__ == '__main__':
    print("[SYSTEM] Iniciando servicios en segundo plano...")
    threading.Thread(target=registrar_datos, daemon=True).start()
    threading.Thread(target=ejecutar_vuelo, daemon=True).start()
    
    puerto_actual = 5000
    while puerto_actual < 5020: 
        try:
            print("-" * 60)
            print(f"[GCS] Estación Terrena activa en: http://127.0.0.1:{puerto_actual}")
            print("-" * 60)
            app.run(port=puerto_actual, use_reloader=False)
            break
        except OSError:
            puerto_actual += 1
