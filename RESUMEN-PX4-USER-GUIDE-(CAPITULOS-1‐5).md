# 1. Introducción
### ¿Qué es exactamente PX4 Autopilot?
* Es un software de control de vuelo de código abierto (Open Source).

* Funciona como el "sistema operativo" de un vehículo no tripulado, encargándose de procesar los datos de los sensores y enviar las órdenes a los motores para mantener la estabilidad y seguir rutas.

* Es de grado industrial: no es solo para aficionados. Es una plataforma robusta utilizada globalmente por investigadores académicos, desarrolladores de robótica y empresas comerciales (respaldado por la Dronecode Foundation).

Una gran ventaja de PX4 es que su código se adapta a casi cualquier chasis desde multirrotores, VTOL (Vertical Takeoff and Landing), hasta rovers (autos/tractores), botes de superficie y submarinos. 

### Para que PX4 funcione, necesita integrarse con otras tecnologías claves
1. El Hardware (Pixhawk): PX4 es el software, pero necesita una "placa madre" donde instalarse. La familia de controladores de vuelo Pixhawk es el hardware estándar y abierto más utilizado para ejecutar PX4.

1. La Estación de Control Terrestre (QGroundControl o QGC): Es la interfaz gráfica (la aplicación para PC, Mac o móvil) que usa el operador. Sirve para configurar el dron antes del vuelo, dibujar rutas autónomas en un mapa y ver la telemetría (batería, altura, velocidad) en tiempo real.

1. El Idioma (MAVLink): Es el protocolo de red. Es el sistema de mensajería ligero que permite que el dron, la antena de radio y la computadora en tierra se comuniquen de forma rápida y sin errores.

# 2. Conceptos Básicos (Basic Concepts)
### Tipos de Drones (Vehicle Types)
PX4 soporta múltiples configuraciones físicas. Las más comunes son los multirrotores (para vuelo estacionario ágil), aviones de ala fija (para cubrir largas distancias de forma eficiente) y los VTOL (híbridos que combinan lo mejor de ambos mundos). También soporta rovers (vehículos terrestres) y submarinos.
### Pilotos Automáticos (Autopilots)
El piloto automático es, en términos sencillos, el "cerebro" del vehículo no tripulado.

* ¿Qué es exactamente? No es solo un programa; es la combinación del software de vuelo (en este caso, PX4) ejecutándose dentro de un hardware físico (una placa electrónica conocida como controlador de vuelo).

* ¿Cuál es su función? Su trabajo principal es leer constantemente los datos de los sensores (para saber dónde está y si está inclinado), procesar esa información y enviar comandos precisos a los motores para mantener el vehículo estable y guiarlo en su ruta.

* El hardware de referencia: Aunque el software PX4 se puede instalar en muchas placas diferentes, la familia de controladores de vuelo Pixhawk es el hardware estándar, de código abierto y el más utilizado para ejecutar este sistema.

### Pila de Vuelo PX4 (PX4 Flight Stack)
En términos sencillos, PX4 es un software de piloto automático de código abierto muy potente, que funciona sobre un sistema operativo diseñado para reaccionar al instante (conocido como RTOS NuttX).

En lugar de ser solo un programa aislado, es el corazón de un sistema más grande y destaca por las siguientes características clave:

* Versatilidad de Vehículos: Puede controlar desde drones de múltiples hélices (multicópteros) y aviones (ala fija), hasta modelos híbridos (VTOL), vehículos terrestres y submarinos.

* Amplia Compatibilidad: Soporta una enorme variedad de componentes físicos, como distintos controladores de vuelo, sensores y cargas útiles (las herramientas o cámaras que lleva el dron).

* Vuelo Seguro: Ofrece modos de vuelo flexibles (desde manual hasta autónomo) acompañados de potentes características de seguridad.

* Integración Avanzada: Está preparado para conectarse con ordenadores complementarios (computadoras extra a bordo) y sistemas de robótica avanzada como ROS 2.

Finalmente, la Pila de Vuelo PX4 es la pieza central de un ecosistema completo que trabaja en conjunto con la estación terrestre QGroundControl, el hardware Pixhawk y utiliza el idioma MAVLink para comunicarse, todo bajo el respaldo del Proyecto Dronecode.

### Estación de Control Terrestre (Ground Control Station - GCS)
La Estación de Control Terrestre (comúnmente abreviada como GCS) es el software que instalas en tu computadora, tablet o teléfono móvil para interactuar con el dron desde tierra firme.
Para el ecosistema de PX4, el programa oficial y estándar que se utiliza es QGroundControl (QGC).

Sus funciones principales se dividen en tres grandes áreas:

1. Configuración y Calibración: Antes de volar por primera vez, usas la GCS para instalar el software en el controlador de vuelo, calibrar los sensores (como la brújula) y ajustar los parámetros de funcionamiento del vehículo.

1. Planificación de Misiones: Te permite usar un mapa interactivo para dibujar rutas automáticas, estableciendo puntos de paso (waypoints) donde el dron debe ir de forma autónoma.

1. Monitoreo y Control en Tiempo Real: Mientras el dron está en el aire, la pantalla de la GCS te muestra un panel de instrumentos con telemetría vital (nivel de batería, altitud, velocidad, posición GPS) y la transmisión de video en vivo si el dron tiene cámara. También te permite enviarle órdenes rápidas, como pedirle que regrese al punto de inicio.

### Partes y Componentes de Drones (Hardware)
Un dron que funciona con PX4 requiere componentes físicos específicos. A continuación un listado del hardware estimado:

* Controlador de Vuelo (Autopiloto): El "cerebro" del sistema (por ejemplo, una placa Pixhawk) donde se ejecuta el software PX4.

* Sensores: Los componentes que le permiten al dron entender su posición y entorno (como el GPS, la brújula y la IMU).

* Salidas (Motores, servos, actuadores): Son los componentes mecánicos que generan el movimiento físico del vehículo. Los motores hacen girar las hélices, y los servos mueven las alas o las ruedas de un rover.

* ESCs (Controladores Electrónicos de Velocidad): Son los intermediarios electrónicos. Toman las órdenes de vuelo del autopiloto y regulan cuánta energía de la batería debe ir a cada motor específico.

* Batería / Alimentación: El sistema de energía. Por lo general, se utilizan baterías de polímero de litio (LiPo) y módulos de alimentación (Power Modules) que distribuyen la corriente de forma segura al cerebro y a los motores.

* Radio Control (RC): El control de mando tradicional en las manos del piloto para volar manualmente o tomar el control si es necesario.

* Interruptor de seguridad / botón (Safety Switch): Un mecanismo de seguridad físico fundamental. Antes de que el vehículo pueda encender sus motores (armarse), el usuario debe presionar este botón para confirmar que es seguro hacerlo, evitando encendidos accidentales.

* Radios de datos / telemetría: Antenas inalámbricas que conectan el dron con la Estación de Control Terrestre (GCS) enviando el estado del vehículo y recibiendo órdenes mediante el protocolo MAVLink.

* Ordenador complementario (Companion Computer): Una computadora adicional a bordo (como una Raspberry Pi) que se encarga de procesos complejos como el reconocimiento de imágenes o la evasión de obstáculos.

* Tarjetas SD: Medio de almacenamiento obligatorio para guardar los registros de vuelo (logs) y mantener el historial detallado de las operaciones y las rutas de las misiones.

### Cargas Útiles (Payloads)
La carga útil es, en palabras sencillas, la herramienta o equipo especializado que el vehículo transporta para cumplir su misión. Sin la carga útil, el dron es solamente un vehículo de transporte vacío volando de un punto a otro.

Tipos: Pueden ser cámaras (fotográficas, LIDAR, multiespectrales) o mecanismos físicos (ganchos de entrega, sistemas de fumigación).

Control: Se operan manualmente desde el Radio Control (RC), de forma autónoma mediante misiones programadas, o a través de un ordenador a bordo.

### Armado y Desarmado (Arming and Disarming)
Armado (Arming): Es la acción que suministra energía a los motores, permitiendo que las hélices giren y el vehículo esté listo para despegar. Por seguridad, suele requerir un paso previo, como presionar el interruptor de seguridad físico del dron.

Desarmado (Disarming): Corta la energía de los motores, deteniéndolos por completo para que sea seguro acercarse al vehículo. El dron siempre debe mantenerse desarmado mientras se manipula en tierra y solo debe armarse justo antes de iniciar el vuelo.

### Modos de Vuelo (Flight Modes)
Los modos de vuelo definen el nivel de asistencia que el piloto automático (PX4) le brinda al usuario para controlar el vehículo. Se pueden cambiar rápidamente durante el vuelo usando los interruptores del Radio Control (RC) o desde la Estación de Control Terrestre (GCS).

Se dividen principalmente en tres categorías:

1. Manuales: El piloto tiene el control directo de los movimientos del dron. En modos puramente manuales (como el modo acrobático), el dron no se estabiliza solo, por lo que requiere mayor habilidad de pilotaje.

1. Asistidos: El piloto sigue guiando el vehículo con los joysticks, pero el software lo ayuda a mantenerse estable. Por ejemplo, puede conservar automáticamente la altitud o frenar y mantener su posición exacta en el aire si el piloto suelta los controles.

1. Autónomos: El vehículo navega por sí solo sin requerir los joysticks. Se utiliza para que el dron ejecute rutas preprogramadas (Modo Misión), vuelva automáticamente al lugar donde despegó (Return Mode) o reciba instrucciones de un ordenador complementario.

Ajustes de Seguridad y Failsafes (Safety and Failsafe)
PX4 cuenta con sistemas de seguridad automáticos llamados Failsafes (sistemas a prueba de fallos) diseñados para proteger el vehículo, a las personas y al entorno en situaciones de riesgo o emergencia.

* Principales activadores de emergencia: El sistema se activa automáticamente si detecta problemas como batería baja, pérdida de señal del Radio Control (RC), pérdida de conexión con la Estación de Tierra (GCS), pérdida de la señal GPS o si el dron cruza una barrera virtual permitida (Geofence).

* Acciones automáticas: Dependiendo de la gravedad del problema y de cómo esté configurado, PX4 puede tomar tres acciones principales: mantener la posición fija en el aire (Hold), aterrizar de inmediato en el lugar donde está (Land), o regresar de forma totalmente automática al punto exacto de despegue (Return to Launch - RTL).

### Dirección e Indicaciones (Heading and Directions)
Para que el piloto automático pueda calcular correctamente los movimientos, es indispensable que el sistema sepa con total precisión hacia dónde está apuntando el vehículo.

Rumbo del Vehículo (Heading): Todos los drones, aviones, barcos o rovers tienen una orientación o "frente" basada en su marcha hacia adelante. El software PX4 necesita conocer este rumbo para alinear sus cálculos de navegación con el vector de movimiento real.

El Frente en Vehículos Simétricos: Aunque un dron multirrotor (como uno de 4 hélices) sea visualmente idéntico por todos sus lados, siempre tiene una parte delantera definida en su diseño.

Identificación Visual: Para ayudar al operador a no perder la orientación en el aire, los fabricantes suelen pintar los brazos delanteros de otro color o usar hélices distintas en el frente. En las ilustraciones y diagramas de PX4, la parte delantera siempre se identifica pintando las hélices frontales de color rojo.

# Capítulo 3: Prueba PX4 (Simulación) / PX4 Simulation QuickStart
Guía práctica para ejecutar una simulación de PX4 en la computadora. Permite experimentar con el control de vuelo en un entorno virtual seguro, sin necesidad de componentes físicos ni riesgo de daños.

### El Requisito Principal: Docker
Para un inicio rápido, se utiliza Docker (herramienta para ejecutar aplicaciones en contenedores aislados). Esto evita tener que instalar manualmente herramientas y dependencias complejas en tu sistema operativo, ya que descarga un paquete cerrado con todo lo necesario para funcionar de inmediato.

### Ejecución por Defecto (Cuadricóptero)
Al instalar Docker, un único comando en la terminal realiza el proceso automáticamente:

* Descarga el entorno de simulación de PX4 (PX4-SITL).
* Arranca emulando un dron de cuatro hélices (quadrotor) por defecto.
* Habilita el puerto de comunicación UDP 14550 para enviar y recibir datos.

### Conexión con el Ecosistema
Con la simulación activa, el dron virtual puede recibir instrucciones de tres formas:
1. QGroundControl (GCS): La aplicación detecta al dron automáticamente, permitiendo operarlo, ver instrumentos y realizar misiones desde la pantalla.
1. MAVSDK: Para interactuar con el dron mediante código y scripts programados.
1. ROS 2: Para proyectos de robótica avanzada que integren otros sistemas o sensores.

### Simulación de Diferentes Vehículos
La simulación es flexible. Modificando una variable en el comando de Docker (usando la bandera -e), el vehículo virtual cambia instantáneamente para probar otros prototipos:
* Avión de Ala Fija: Activando sihsim_airplane.
* Dron Híbrido (VTOL): Activando sihsim_standard_vtol.
* Vehículo Terrestre (Rover): Activando sihsim_rover.

# Capítulo 4: Operaciones (Operations)
La seccion de operaciones abarca todos los temas relacionados con el uso práctico de los vehículos operados con PX4, aplicables de manera general sin importar si es un cuadricóptero, un avión o un rover. 
### Seguridad (Safety)
Abarca las configuraciones críticas para prevenir accidentes. Incluye la programación de "Failsafes" (acciones automáticas de emergencia si el dron pierde señal o batería), la creación de "Geofences" (barreras virtuales que el vehículo no puede cruzar) y las reglas de "Armado/Desarmado", que determinan cuándo los motores reciben energía de forma segura.

### Vuelo (Flying)
Contiene las directrices prácticas para llevar el vehículo al aire de manera exitosa. Detalla cómo realizar los chequeos previos (Pre-flight checks) antes del despegue, las mejores prácticas para el primer vuelo de prueba y cómo usar correctamente el transmisor de Radio Control (RC) durante la operación.

### Misiones (Missions)
Se enfoca en el uso de la Estación de Control Terrestre (QGroundControl) para automatizar el vuelo. Explica cómo diseñar rutas en un mapa utilizando "Waypoints" (puntos de paso) para que el vehículo despegue, navegue por lugares específicos y aterrice de forma completamente autónoma, sin necesidad de pilotaje manual.

### Reporte y Análisis de Vuelo (Flight Reporting & Log Analysis)
Explica cómo PX4 documenta todo lo que ocurre. La tarjeta SD guarda "Logs" (registros detallados) con todos los datos de los sensores y comandos de cada vuelo. Esta sección enseña a descargar estos registros y usar herramientas informáticas para analizarlos gráficamente, lo que es vital para diagnosticar problemas o afinar el rendimiento del vehículo.

### Notificaciones de Estado del Vehículo (Vehicle Status Notifications)
Es el lenguaje visual y sonoro del dron. Detalla cómo interpretar las luces LED (por ejemplo, si parpadean en rojo por un error o en verde si hay buen GPS) y los tonos sonoros (Beeps) que emite el controlador de vuelo para indicar si está listo para volar, si requiere calibración o si hay una falla crítica.

# Capítulo 5: Vuelo (Flying)
Este capítulo es el punto de control final antes del despegue y establece las reglas prácticas para llevar el vehículo al aire, dividiendo las instrucciones según el tipo de dron.

### Prerrequisitos Innegociables
Antes de intentar cualquier vuelo, el operador debe confirmar que el vehículo esté calibrado y que las configuraciones de seguridad (Failsafes y la valla virtual Geofence) estén activadas.

### Directrices del Primer Vuelo
La documentación establece reglas universales para evitar accidentes en las primeras pruebas:

* Entorno: Volar siempre en un área abierta, sin obstáculos ni personas cerca.
* Secuencia de encendido: Se debe encender siempre el transmisor de Radio Control (RC) primero y el dron después. Al terminar, se apaga el dron primero.
* Modo de vuelo: Se recomienda despegar en un modo asistido (como el Modo de Posición, que usa el GPS para frenar el dron en el aire si sueltas los controles) en lugar de probar misiones autónomas complejas de inmediato.

### Principios Básicos de Pilotaje
Dado que la aerodinámica cambia, PX4 separa las instrucciones de control:

* Multirrotores (Cuadricópteros): Tienen la capacidad de mantenerse flotando estáticos (Hover). El piloto usa los joysticks para controlar cuatro movimientos fundamentales: Altitud (acelerador), Rotación sobre su propio eje (Guiñada / Yaw), Inclinación hacia adelante/atrás (Cabeceo / Pitch) e Inclinación lateral (Alabeo / Roll).
* Aviones de Ala Fija: A diferencia de los drones, necesitan velocidad constante hacia adelante para generar sustentación y no caer. Se suelen lanzar con la mano (Throw Launch) o despegar en pista, y requieren calcular giros amplios, ya que no pueden frenar en seco ni flotar en el aire.

### Vuelo Autónomo
El texto aclara que, si el objetivo del usuario no es volar con los joysticks sino hacer que el dron siga una ruta por su cuenta, las instrucciones detalladas se deben buscar en la sección de Misiones.