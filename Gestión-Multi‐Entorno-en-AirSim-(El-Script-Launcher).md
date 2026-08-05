Uno de los desafíos logísticos de operar múltiples arquitecturas de vuelo (PX4 y ArduPilot) sobre el mismo simulador (Unreal Engine + AirSim) es la gestión del archivo de configuración settings.json.

AirSim lee obligatoriamente este archivo desde la ruta de Windows (Documentos/AirSim/settings.json) en el instante exacto en que se inicia el motor gráfico. Modificar este archivo a mano cada vez que se cambia de firmware es propenso a errores y poco escalable.

Para solucionar esto, desarrollamos un Lanzador Gráfico (Launcher) en Python que actúa como administrador de perfiles.

### 1. Arquitectura del Launcher
El sistema se compone de tres archivos ubicados en la raíz del proyecto:

* settings_px4.json: Plantilla base con los puertos (UDP 14540, TCP 4560) y modo LockStep requeridos por PX4.
* settings_ardupilot.json: Plantilla base con el LocalHostIp: 0.0.0.0 y puertos (UDP 9003/9002) requeridos por el SITL de ArduPilot.
* launcher.py: Script con interfaz gráfica (Tkinter) que automatiza el proceso.

### 2. Funcionamiento
Al ejecutar el script en la terminal (python launcher.py), se despliega una interfaz gráfica con dos opciones. Al hacer clic en un simulador:

* El script localiza automáticamente el directorio de documentos del usuario (independientemente del PC donde se ejecute).
* Toma la plantilla .json correspondiente.
* Sobreescribe el archivo settings.json oficial de AirSim.

Este flujo profesional asegura que cuando el usuario hace clic en "Play" en Unreal Engine, el entorno 3D ya está preconfigurado para escuchar los puertos correctos del firmware seleccionado, evitando colisiones de red o simuladores congelados.

### 3. Código Fuente del Launcher (launcher.py)
```
import os
import sys
import shutil
import platform

# Detectar si estamos en Windows o en Ubuntu (WSL)
if os.name == 'nt':
    # Estamos en Windows
    USER_HOME = os.environ.get("USERPROFILE", os.path.expanduser("~"))
else:
    # Asumimos que estamos en Ubuntu / WSL
    # Extraemos el usuario de Windows basándonos en la ruta actual del script
    # Ejemplo de ruta en WSL: /mnt/c/Users/matias.hinrichsen/Desktop/...
    ruta_actual = os.path.abspath(__file__)
    if "/mnt/c/Users/" in ruta_actual:
        partes = ruta_actual.split("/")
        usuario_windows = partes[4] # matias.hinrichsen
        USER_HOME = f"/mnt/c/Users/{usuario_windows}"
    else:
        # Fallback en caso raro
        USER_HOME = "/mnt/c/Users/matias.hinrichsen"

AIRSIM_PATH = os.path.join(USER_HOME, "Documents", "AirSim")
SETTINGS_DESTINO = os.path.join(AIRSIM_PATH, "settings.json")

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
TEMPLATE_PX4 = os.path.join(CURRENT_DIR, "settings_px4.json")
TEMPLATE_ARDUPILOT = os.path.join(CURRENT_DIR, "settings_ardupilot.json")

def aplicar_configuracion(entorno):
    origen = TEMPLATE_PX4 if entorno == "PX4" else TEMPLATE_ARDUPILOT
    
    if not os.path.exists(origen):
        print(f"\n[ERROR] No se encontró la plantilla: {origen}")
        return

    if not os.path.exists(AIRSIM_PATH):
        os.makedirs(AIRSIM_PATH)

    try:
        shutil.copy2(origen, SETTINGS_DESTINO)
        print("\n" + "="*50)
        print(f"✅ ¡ÉXITO! Configuración de {entorno} aplicada.")
        print(f"Archivo actualizado en: {SETTINGS_DESTINO}")
        print("="*50)
        print("👉 Ya puedes darle 'Play' a Unreal Engine.\n")
    except Exception as e:
        print(f"\n[ERROR] Ocurrió un error al copiar el archivo: {e}")

def mostrar_menu():
    while True:
        print("\n🚁 SELECTOR DE SIMULADOR - AIRSIM 🚁")
        print("Elige el entorno antes de iniciar Unreal Engine:")
        print("1. Configurar para PX4")
        print("2. Configurar para ArduPilot")
        print("3. Salir")
        
        opcion = input("\nIngresa el número de tu opción (1, 2 o 3): ")
        
        if opcion == '1':
            aplicar_configuracion("PX4")
            break
        elif opcion == '2':
            aplicar_configuracion("ArduPilot")
            break
        elif opcion == '3':
            print("Saliendo sin hacer cambios...")
            break
        else:
            print("⚠️ Opción inválida, por favor intenta de nuevo.")

if __name__ == '__main__':
    mostrar_menu()

```