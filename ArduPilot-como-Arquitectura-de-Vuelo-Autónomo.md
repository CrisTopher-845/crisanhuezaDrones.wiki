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
La inicialización del entorno de simulación bajo Linux (WSL2) utiliza el script sim_vehicle.py, el cual ejecuta simultáneamente el firmware ArduPilot y la consola MAVProxy. MAVProxy permite distribuir la telemetría hacia múltiples destinos, incluyendo AirSim y los contenedores Docker del proyecto mediante los puertos locales (TCP 5762 y UDP 14550).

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

A. Condición de Carrera en Hilos de Telemetría (Thread Racing) Al utilizar dos hilos simultáneos (uno leyendo telemetría en vivo para el Dashboard y otro esperando mensajes HEARTBEAT para confirmar el modo GUIDED), la librería pymavlink sufría bloqueos críticos. Como el socket no es thread-safe para lectura concurrente, los hilos "robaban" los mensajes del otro, congelando la secuencia de despegue de forma indefinida.

* Solución: Se eliminaron las funciones bloqueantes (como master.motors_armed_wait()) en el hilo de comandos de vuelo. En su lugar, se asume la recepción de comandos mediante retardos controlados (time.sleep()), dejando la lectura exclusiva del socket al hilo de telemetría.

B. Fallos de Pre-Armado en Simulador (Pre-Arm Checks) ArduPilot ejecuta estrictos chequeos de seguridad antes de permitir encender motores. En entornos SITL, la simulación de la señal de satélites (GPS 3D Lock) puede demorar varios minutos. Si se envía la orden de despegue antes de esto, ArduPilot la ignora silenciosamente.

* Solución: Se implementó una desactivación programática de la seguridad inyectando el parámetro ARMING_CHECK = 0 directamente desde Python antes de armar.

Ejemplo de Adaptación del Código (PyMavlink robusto para ArduPilot):
```
# 1. Cambiar a Modo Autónomo (Thread-safe, sin bloquear la lectura)
master.set_mode('GUIDED')
time.sleep(2)
print("[Piloto] ¡Modo GUIDED solicitado!")

# 2. Desactivar esperas de GPS (SITL Bypassing)
print("[Piloto] Desactivando chequeos de pre-armado (ARMING_CHECK = 0)...")
master.param_set_send("ARMING_CHECK", 0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
time.sleep(1)

# 3. Armar Motores
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 
    1, 21196, 0, 0, 0, 0, 0
)
time.sleep(3)

# 4. Despegue
master.mav.command_long_send(
    master.target_system, master.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 
    0, 0, 0, 0, 0, 0, abs(ALTURA_SEGURA)
)
```
