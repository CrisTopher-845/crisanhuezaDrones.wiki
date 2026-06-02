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
