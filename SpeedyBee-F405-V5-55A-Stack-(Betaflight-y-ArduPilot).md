## 1. El Hardware: ¿Qué hay en la placa?
El término "Stack" significa que vienen dos placas apiladas: la de arriba es el "Cerebro" (Flight Controller o FC) y la de abajo es el "Músculo" (Electronic Speed Controller o ESC).

### 1.1. Controladora de Vuelo (FC)
* Microcontrolador (MCU): Utiliza el procesador STM32F405. Es un chip de 32 bits a 168 MHz. Es muy capaz, pero tiene una limitación de memoria Flash de 1 MB (más sobre esto en la sección de ArduPilot).

* Giroscopio (IMU): Generalmente equipa el ICM42688P. Es el encargado de medir la inclinación y rotación.

* Barómetro: Incluye un barómetro interno (usualmente un SPL06). Esto es vital para misiones autónomas. Betaflight casi no usa el barómetro, pero para ArduPilot es obligatorio para mantener la altitud (ALT_HOLD) de forma automática.

* Puertos UART: Cuenta con 6 puertos UART físicos. Esto te permite conectar múltiples periféricos simultáneamente (GPS, Telemetría MAVLink hacia tu Companion Computer/Raspberry, receptor de radio, etc.).

### 1.2. Variadores de Velocidad (ESC 55A)
* Potencia: Maneja 55 Amperios continuos (y picos de más de 60A) por cada motor. Esto es potencia de sobra para un dron de 5 a 7 pulgadas que cargue una batería pesada y una computadora a bordo.

* Protocolo: Utiliza el protocolo BLHeli_S (o Bluejay), que permite comandos digitales ultrarrápidos (DShot300/600) y telemetría de RPM bidireccional.

## 2. Compatibilidad de Software: Betaflight vs. ArduPilot
### 2.1. Uso con Betaflight (Nativo)
Si lo usas con Betaflight, el SpeedyBee F405 V5 despliega su máximo potencial acrobático. La configuración se puede hacer desde el celular por Bluetooth (gracias al chip WiFi/Bluetooth integrado en la placa). Sin embargo, como determinamos anteriormente, con Betaflight no podrás ejecutar misiones por waypoints ni recibir comandos MAVLink complejos desde tu script de Python.

### 2.2. Uso con ArduPilot (La solución para misiones autónomas)
La comunidad de ArduPilot ha desarrollado un Target (una versión del firmware) específico para las placas SpeedyBee F405.

Ventajas de instalar ArduPilot en esta placa:

* Convierte hardware FPV en un dron industrial: Al flashear ArduCopter, el dron gana soporte total para MAVLink, navegación GPS, modos GUIDED y AUTO, y compatibilidad perfecta con tus scripts de pymavlink y tu simulación en AirSim.

* Conexiones I2C: La placa tiene pines I2C (SDA y SCL) para conectar una brújula externa (Compass), la cual es obligatoria para la navegación autónoma en ArduPilot.

Limitaciones de usar ArduPilot en un F405 (Importante):

* El límite de 1MB de Flash: ArduPilot es un sistema operativo muy pesado. El procesador F405 solo tiene 1 Megabyte de almacenamiento interno. Para que ArduPilot quepa en esta placa, los desarrolladores tienen que recortar funciones secundarias.

* ¿Qué se pierde? En un F405 con ArduPilot, normalmente se desactiva el soporte para pantallas OLED, soporte para algunos sensores inusuales o sistemas de rovers/barcos, pero la navegación básica por GPS y multirrotores (ArduCopter) funciona perfectamente.

## 3. ¿Cómo se integra a un Proyecto Autónomo?
Si decides utilizar este stack, el flujo de trabajo físico sería el siguiente:

1. **Reemplazo de Sistema Operativo**: Conectas la placa por USB, abres Mission Planner (o QGroundControl) en lugar de Betaflight Configurator, e instalas el firmware de ArduCopter específico para "SpeedyBeeF405V4/V5".

1. **Cableado Estratégico**:

* UART 1: Para el receptor de radio de seguridad (Crossfire/ELRS).

* UART 2 o 3: Para conectar el módulo GPS (TX/RX).

* I2C (SDA/SCL): Para la brújula (Compass) que viene integrada en el módulo GPS.

* UART 4 o 6: Para conectar un módulo de telemetría (SiK Radio) o un cable directo hacia la computadora que ejecuta tu código en Docker, configurando este puerto para que hable MAVLink.