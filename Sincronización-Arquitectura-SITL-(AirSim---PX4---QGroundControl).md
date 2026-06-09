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

el archivo debe contener lo siguiente: 
``{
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
}``


