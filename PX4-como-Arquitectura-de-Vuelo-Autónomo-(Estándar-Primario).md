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

# 3. Armar Motores (Tipado Estricto de Decimales)
print("[Piloto] Armando Motores...")
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 
    1.0, 21196.0, 0.0, 0.0, 0.0, 0.0, 0.0
)

# 4. Despegue (PX4 sube automáticamente al recibir el Vector Z)
target_actual["z"] = ALTURA_SEGURA 
while telemetria_actual["z"] > (ALTURA_SEGURA + 1.0):
    time.sleep(0.5)
```
