# Apartado importante respecto al proyecto y Betaflight
Betaflight, por diseño, no sirve para nuestro proyecto de misiones autónomas.

Betaflight está optimizado al milímetro para el vuelo manual (pilotos humanos usando gafas FPV y controles de radio), por lo que carece de navegación por waypoints y no habla MAVLink de forma nativa para recibir órdenes desde un script de Python.

## 1. Contexto y Objetivo del Análisis
Ante la escasez de hardware específico para ecosistemas PX4/ArduPilot (línea Pixhawk, Cube) en los distribuidores nacionales, surge la necesidad de explorar el mercado de componentes para drones de carreras (FPV). Este mercado está dominado por el firmware Betaflight.

El objetivo de este documento es evaluar la viabilidad técnica de integrar Betaflight como controlador de vuelo dentro de la arquitectura de software actual del proyecto (SITL AirSim, Contenedores Docker, scripts de control vía MAVLink en Python) para sortear los problemas de la cadena de suministro.

## 2. Análisis Técnico: Limitaciones de Betaflight para la Autonomía
Betaflight es un firmware de código abierto excepcional, pero su arquitectura de software está diametralmente opuesta a la de PX4. Su objetivo principal es la latencia cero (bucle PID ultrarrápido) para que un piloto humano tenga un control acrobático absoluto.

Al intentar integrarlo en un flujo de trabajo autónomo, presenta las siguientes incompatibilidades críticas:
### 2.1 Ausencia de Navegación Autónoma
A diferencia de PX4, Betaflight no posee un módulo de estimación de posición global avanzado. Aunque soporta la conexión de módulos GPS, los utiliza únicamente para telemetría visual (OSD) o para la función de emergencia GPS Rescue (retorno al punto de despegue básico). No permite cargar misiones de waypoints ni ejecutar rutas automatizadas.

### 2.2 Incompatibilidad con el Protocolo MAVLink y Python
La arquitectura actual del proyecto depende de pymavlink para enviar comandos desde el contenedor Docker al dron. Betaflight utiliza su propio protocolo llamado MSP (MultiWii Serial Protocol). Aunque MSP permite enviar ciertos comandos básicos, no posee la estandarización, madurez ni la biblioteca de comandos espaciales (como MAV_CMD_NAV_TAKEOFF) que ofrece MAVLink. Reescribir el código Python de MAVLink a MSP implicaría rehacer el proyecto desde cero, con resultados inferiores.

### 2.3 Carencia de Soporte SITL para AirSim
Para validar el código antes del vuelo físico, el proyecto utiliza AirSim. Betaflight no cuenta con un sistema Software In The Loop (SITL) compatible con AirSim. Sus simuladores (como Velocidrone o Liftoff) son motores de físicas cerrados diseñados para el entrenamiento manual de pilotos, no para el testeo de algoritmos de navegación en entornos virtuales programables.
## 3. INAV: El "Plan C" del Ecosistema
Dentro del mismo ecosistema de código abierto existe INAV, un fork (derivación) del código original de Betaflight, modificado específicamente para soportar GPS, navegación autónoma y misiones por waypoints.

¿Por qué INAV tampoco es la solución ideal?
Aunque INAV resuelve el problema de la navegación autónoma, su soporte para MAVLink es limitado y unidireccional (enfocado principalmente en enviar telemetría a antenas rastreadoras, no en recibir comandos de control de vuelo desde una Companion Computer o script de Python). Su integración con entornos de simulación complejos como AirSim sigue siendo deficiente comparada con PX4.
## 4. Conclusión y Estrategia de Adopción (El Veredicto)
La investigación concluye que el software Betaflight es inviable para sustituir a PX4 debido a su incompatibilidad con MAVLink, la falta de soporte SITL (AirSim) y su incapacidad para ejecutar misiones programadas en Python.

Sin embargo, el hardware del ecosistema Betaflight es la solución definitiva al problema de suministro.

Las controladoras de vuelo diseñadas para Betaflight (fabricadas por Matek, SpeedyBee, Diatone, etc.) utilizan procesadores STM32 de alta potencia, son extremadamente económicas y su stock es abundante en el país.
