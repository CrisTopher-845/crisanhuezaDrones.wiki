Este documento detalla los procedimientos para conectar un entorno de simulación SITL (Software In The Loop). Se asume que las instalaciones previas (Unreal Engine, entorno de Blocks, WSL2 con Ubuntu, toolchain de PX4 y QGroundControl) ya han sido ejecutadas correctamente según la documentación oficial (guia_PX4_Unreal5_uavlab.docx).

En esta arquitectura, tenemos tres piezas fundamentales que deben hablar entre sí:

*  El Cuerpo (AirSim en Unreal Engine): Simula la física, la gravedad, el viento y los motores en un entorno 3D. Funciona en Windows.

*  El Cerebro (PX4 Autopilot): Es el código de vuelo real que toma decisiones. Funciona en una máquina virtual de Linux (WSL2 / Ubuntu).

*  El Control Remoto (QGroundControl): La estación de tierra gráfica para enviar misiones y monitorear telemetría.

El reto principal es lograr que el "Cerebro" en Linux se comunique con el "Cuerpo" en Windows a través de la red virtual de tu computadora, esquivando posibles bloqueos de firewalls o antivirus. En algunas ocasiones entornos universitarios o empresariales usan estos bloqueos sin poder desactivarlos, para ello también se detallara la solución y procedimientos.

## Escenario A: Configuración Estándar (Redes sin restricciones)
Utilizar este método en equipos personales donde no existan bloqueos estrictos de red y se tenga control sobre el Firewall de Windows Defende.
### 1. Configuración del archivo settings.json (AirSim)
AirSim necesita saber cómo comportarse al arrancar. Para ello, lee un archivo de configuración para abrir sus puertas de red y esperar al cerebro (PX4).

El archivo deberia encontrarse en la sigueinte ruta, en caso de no existir cree el archivo con el nombre (settings.json) y elimine el .txt del final, la Ruta es: Usuario,NameUsuario/Documentos\AirSim\settings.json

El problema del archivo oculto (Error muy común): En Windows, por defecto, las extensiones de los archivos están ocultas. Si creas un Bloc de notas y lo llamas settings.json, Windows internamente lo llamará settings.json.txt y AirSim lo ignorará. Solución: Ve a la pestaña "Vista" del explorador de archivos, marca "Extensiones de nombre de archivo" y asegúrate de borrar el .txt final.

El archivo debe contener lo siguiente: 
```
{
  "SettingsVersion": 1.2,
  "SimMode": "Multirotor",
  "ClockSpeed": 1,
  "Vehicles": {
    "PX4": {
      "VehicleType": "PX4Multirotor",
      "UseSerial": false,
      "UseTcp": true,
      "TcpPort": 4560,
      "LocalHostIp": "0.0.0.0"
    }
  }
}
```
### 2. Comando de Puente de Red (Ubuntu)
Al arrancar PX4 en la terminal, necesitamos indicarle dónde está el simulador, es decir donde están los archivos y carpetas, Al ejecutar comandos en la terminal de Ubuntu, no solo estamos buscando la red, sino que estamos encendiendo el simulador del piloto automático (PX4).

El bloque de código a ejecutar es el siguiente:

```
cd PX4-Autopilot
export PX4_SIM_HOSTNAME=$(cat /etc/resolv.conf | grep nameserver | awk '{print $2}')
make px4_sitl none_iris
```
¿Qué hace exactamente cada línea?
* cd PX4-Autopilot (Ubicación): Entra a la carpeta raíz donde se encuentra el código del dron.

* export PX4_SIM_HOSTNAME=... (El Puente): Busca automáticamente la IP de Windows para conectar la máquina virtual (Linux) con el simulador.

* make px4_sitl none_iris (El Encendido): Arranca el software de vuelo PX4 simulando un dron tipo 'Iris' y comienza a transmitir datos por el puente recién creado.

## Escenario B: Entorno Restringido (Bypass de SentinelOne / Antivirus Universitarios)
En este escenario hay que identificar cual es el problema real.
En los computadores de la universidad por ejemplo, los sistemas de seguridad de nivel corporativo (como SentinelOne) son extremadamente estrictos.
Por defecto, tu Windows y tu máquina virtual de Ubuntu (WSL) viven en dos "redes" distintas.

Cuando el cerebro en Ubuntu intenta hablar con el simulador en Windows, el antivirus lo detecta como "tráfico sospechoso entre dos subredes" y bloquea la puerta de golpe. Por eso la terminal se queda congelada diciendo: Waiting for simulator to accept connection....

**La Solución:** Tomando en consideración que no tenemos los permisos para pausar, desactivar o desinstalar dichos antivirus como SentinelOne, Vamos a engañar al firewall haciendo que Windows y Linux se "fusionen" y compartan exactamente la misma dirección IP local (127.0.0.1). Para el antivirus, esto ya no será tráfico externo, sino un programa hablando consigo mismo dentro del mismo computador (algo que los antivirus siempre permiten).

### Paso 1: Fusión de Red (El archivo .wslconfig)
Primero, debemos forzar a la máquina virtual (Ubuntu) a que abandone su red privada y se mude a la red principal de Windows.

1. Abre tu explorador de archivos en Windows y ve a tu carpeta de usuario (usualmente C:\Users\tu_nombre_de_usuario).

1. En un espacio en blanco, haz clic derecho -> Nuevo -> Documento de texto.

1. Cámbrale el nombre para que sea exactamente .wslconfig (sin nada antes del punto y borrando la extensión .txt).

1. Ábrelo con el Bloc de notas y pega exactamente esto:
```
[wsl2]
networkingMode=mirrored
```

**¿Por qué hacemos esto?** La palabra mirrored (espejo) destruye la barrera virtual. A partir de ahora, si Windows tiene la IP "X", Ubuntu también tendrá la IP "X". Comparten el mismo espacio.
Acción Crítica: Para que este cambio haga efecto, debes reiniciar Linux. Abre la terminal de PowerShell en Windows, escribe wsl --shutdown y presiona Enter.

### Paso 2: Ajuste estricto en el "Cuerpo" (settings.json de AirSim)
Ahora que las redes están fusionadas, debemos decirle al simulador en Windows que se prepare para recibir conexiones de su propia casa, no de afuera.
1. Ve a Documentos\AirSim\ y abre tu archivo settings.json, al igual que en el escenario A, en caso de no existir cree el archivo con el nombre (settings.json) y elimine el .txt del final, la Ruta es: Usuario,NameUsuario/Documentos\AirSim\settings.json
  
1. Modifícalo para que quede idéntico a este código:
```
{
  "SettingsVersion": 1.2,
  "SimMode": "Multirotor",
  "ClockSpeed": 1,
  "Vehicles": {
    "PX4": {
      "VehicleType": "PX4Multirotor",
      "UseSerial": false,
      "LockStep": true,
      "UseTcp": true,
      "TcpPort": 4560,
      "LocalHostIp": "127.0.0.1"
    }
  }
}
```
**¿Qué cambió y por qué?**
* Cambiamos la IP a 127.0.0.1: Esta es la dirección universal en informática para decir "yo mismo" (localhost). Le decimos a AirSim que solo escuche a quien esté dentro de su propio PC.
* Agregamos LockStep: true: Este es un seguro de vida. Sincroniza el reloj de Unreal Engine con el reloj del código en Ubuntu. Si tu PC se pone lento, el dron no se estrellará por lag; el simulador se pausará milisegundos para esperar a que el cerebro procese la información.
### Paso 3: Encendido del "Cerebro" (Terminal de Ubuntu)
Finalmente, con todos los arreglos listos, arrancamos el código de vuelo. Recuerda que este paso siempre se hace después de haberle dado "Play" a Unreal Engine, para aclarar el orden es el siguiente: 
1. abre tu archivo Blocks.uproject del escenario modelado y dale a play 
2. Abre tu terminal de Ubuntu y lanza estos comandos en orden:
 ```
cd PX4-Autopilot
export PX4_SIM_HOSTNAME=127.0.0.1
make px4_sitl none_iris
```
3. Abre QGroundControl y espera la conexión automática, debería demorar como máximo 10 segundos.

### Solución de Problemas Frecuentes (Troubleshooting)
Si seguiste los pasos y el sistema no conecta, revisa estos puntos críticos antes de reiniciar tu equipo:

Error: bind failed: Address already in use en la terminal de Ubuntu.

* Causa: Olvidaste presionar Ctrl + C en una simulación anterior y el puerto de red quedó bloqueado (proceso zombie).

* Solución: Cierra la pestaña de la terminal de Ubuntu y abre una nueva para forzar el cierre de los procesos en segundo plano.

La terminal de Ubuntu se queda pegada en Waiting for simulator to accept connection...

* Causa: El bypass de red no se aplicó correctamente o Unreal Engine no está en modo "Play".

* Solución: Verifica que le diste Play a Unreal Engine antes de lanzar los comandos. Si el orden fue correcto, asegúrate de haber ejecutado wsl --shutdown en PowerShell después de crear el archivo .wslconfig para reiniciar la máquina virtual.

Unreal Engine y Ubuntu conectan, pero QGroundControl sigue diciendo "Disconnected".

* Causa: QGroundControl no está leyendo el flujo de datos UDP local.

* Solución: Ve a Application Settings > Comm Links, elimina cualquier enlace guardado, crea uno nuevo de tipo UDP en el puerto 14540 (dejando la IP en blanco) y presiona "Connect" manualmente.