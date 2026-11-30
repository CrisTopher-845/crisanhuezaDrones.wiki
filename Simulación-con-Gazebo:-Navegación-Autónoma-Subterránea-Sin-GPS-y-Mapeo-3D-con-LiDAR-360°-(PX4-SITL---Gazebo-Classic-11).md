# Simulación con Gazebo: Navegación Autónoma Subterránea Sin GPS y Mapeo 3D con LiDAR 360° (PX4 SITL + Gazebo Classic 11)

Documentación técnica integral y evolutiva de la **Versión 4 (`version-4-gazebo`)** del proyecto de exploración autónoma de vehículos aéreos no tripulados (UAV) en entornos subterráneos confinados, oscuros y denegados de señal GPS (*GPS-Denied*). El sistema integra **PX4 Autopilot v1.14.3 (SITL)**, **Gazebo Classic 11**, control en tiempo real por **MAVLink (`OFFBOARD` a 20 Hz)**, estimación de estado sin GPS mediante **Flujo Óptico (`PX4Flow / MTF-01`) + Foco LED + LiDAR 1D Inferior**, exploración reactiva y planificación autónoma `Punto A → Punto B` sin mapa previo (**Grilla de Ocupación Online + `A*` Dinámico**) con **RPLIDAR 2D de 360°**, **Visor 3D de Descubrimiento en Tiempo Real (Open3D)**, reconstrucción volumétrica para **MeshLab**, aterrizaje controlado y desarme autónomo de motores.

> [!IMPORTANT]
> **Propósito de este documento (Fusión Evolutiva Completa):** Esta documentación conserva íntegramente los fundamentos arquitectónicos de la iteración inicial en Gazebo y documenta cronológicamente toda la ingeniería posterior: el rediseño de entornos herméticos (`M1` y `M2`), el diagnóstico matemático de colisiones con el LiDAR, la configuración realista de sensores sin GPS y anatomía del `Camera Frustum`, el visor interactivo de mapeo 3D en vivo, y la versión final **`Simulador Dron V4 Gazebo Waypoints`** capaz de descubrir rutas autónomamente ante derrumbes imprevistos, aterrizar en esquina y desarmar motores.

---

## Tabla de Contenidos

1. [Arquitectura General Consolidada del Sistema](#1-arquitectura-general-consolidada-del-sistema)
2. [Estructura Completa de Archivos, Scripts y Modelos](#2-estructura-completa-de-archivos-scripts-y-modelos)
3. [Hito 1 — Rediseño del Entorno Virtual: De `cave_world.world` a Escenarios Herméticos (`M1` y `M2`)](#3-hito-1--rediseño-del-entorno-virtual-de-cave_worldworld-a-escenarios-herméticos-m1-y-m2)
4. [Hito 2 — Evolución del Algoritmo de Vuelo y Resolución de Colisiones con el LiDAR 360°](#4-hito-2--evolución-del-algoritmo-de-vuelo-y-resolución-de-colisiones-con-el-lidar-360)
   - [4.1. Fase Base (Iteración 0): Navegación Guiada por Waypoints y Escudo Básico](#41-fase-base-iteración-0-navegación-guiada-por-waypoints-y-escudo-básico)
   - [4.2. Iteración Reactiva `v0 → v1`: Diagnóstico de los 7 Fallos que Causaban Choques Continuos](#42-iteración-reactiva-v0--v1-diagnóstico-de-los-7-fallos-que-causaban-choques-continuos)
   - [4.3. Iteración `v1 → v2`: Fracaso de la Máscara de Chasis y Ecos en las Hélices en Vuelo](#43-iteración-v1--v2-fracaso-de-la-máscara-de-chasis-y-ecos-en-las-hélices-en-vuelo)
   - [4.4. Iteración `v2 → v3` (Vigente): Velocidad Adaptativa (`0.85 m/s`), Memoria Local y Escudo 360°](#44-iteración-v2--v3-vigente-velocidad-adaptativa-085-ms-memoria-local-y-escudo-360)
5. [Hito 3 — Configuración Hardware-Realista de Sensores y Estimación `EKF2` 100 % Sin GPS](#5-hito-3--configuración-hardware-realista-de-sensores-y-estimación-ekf2-100--sin-gps)
   - [5.4. Anatomía Operativa de la Cámara `PX4Flow (MTF-01)` y el `Camera Frustum` Verde en Gazebo](#54-anatomía-operativa-de-la-cámara-px4flow-mtf-01-y-el-camera-frustum-verde-en-gazebo)
6. [Hito 4 — Pipeline de Mapeo 3D en Tiempo Real (Open3D) y Reconstrucción Volumétrica para MeshLab](#6-hito-4--pipeline-de-mapeo-3d-en-tiempo-real-open3d-y-reconstrucción-volumétrica-para-meshlab)
   - [6.1. Captura Sincronizada 6-DOF y Reconstrucción Volumétrica Post-Vuelo](#61-captura-sincronizada-6-dof-y-reconstrucción-volumétrica-post-vuelo)
   - [6.2. Interfaz Gráfica 3D de Descubrimiento en Tiempo Real (`visor_mapeo_tiempo_real.py`)](#62-interfaz-gráfica-3d-de-descubrimiento-en-tiempo-real-visor_mapeo_tiempo_realpy)
7. [Hito 5 — `Simulador Dron V4 Gazebo Waypoints`: Planificación Autónoma `Punto A → Punto B` (`Online A*`), Bloqueo del Túnel Central, Aterrizaje y Desarme](#7-hito-5--simulador-dron-v4-gazebo-waypoints-planificación-autónoma-punto-a--punto-b-online-a-bloqueo-del-túnel-central-aterrizaje-y-desarme)
   - [7.1. De Puntos de Paso Fijos a Autonomía Pura con Mapa Inicial 100 % en Blanco](#71-de-puntos-de-paso-fijos-a-autonomía-pura-con-mapa-inicial-100--en-blanco)
   - [7.2. Grilla de Ocupación Online, Inflado *C-Space* y Funcionamiento de la Línea Verde (`A*` Octil)](#72-grilla-de-ocupación-online-inflado-c-space-y-funcionamiento-de-la-línea-verde-a-octil)
   - [7.3. Prueba de Fuego con Derrumbe de Rocas en el Túnel Central y Replanificación de `180°`](#73-prueba-de-fuego-con-derrumbe-de-rocas-en-el-túnel-central-y-replanificación-de-180)
   - [7.4. Desafíos Técnicos Resueltos durante la Integración del Planificador Dinámico](#74-desafíos-técnicos-resueltos-durante-la-integración-del-planificador-dinámico)
   - [7.5. Calibración Fina en Esquina con LiDAR 360°, Aterrizaje Controlado y Desarme de Motores](#75-calibración-fina-en-esquina-con-lidar-360-aterrizaje-controlado-y-desarme-de-motores)
8. [Guía de Ejecución en Linux (Ubuntu 24.04 + Contenedor `airsim22`)](#8-guía-de-ejecución-en-linux-ubuntu-2404--contenedor-airsim22)
9. [Códigos Fuente y Archivos de Configuración Vigentes](#9-códigos-fuente-y-archivos-de-configuración-vigentes)
   - [9.1. `navegacion_autonoma_lidar.py` (Versión Final Reactiva v3)](#91-navegacion_autonoma_lidarpy-versión-final-reactiva-v3)
   - [9.2. `start_gazebo_px4.sh` y `volar_autonomo.sh`](#92-start_gazebo_px4sh-y-volar_autonomosh)
   - [9.3. `etapa2_sin_gps.params` y `cargar_params_px4.py`](#93-etapa2_sin_gpsparams-y-cargar_params_px4py)
   - [9.4. Modelo de Flujo Óptico + LED (`flow_cam/model.sdf`)](#94-modelo-de-flujo-óptico--led-flow_cammodelsdf)
   - [9.5. `scripts/apply_px4_patches.py`](#95-scriptsapply_px4_patchespy)
   - [9.6. Planificador Online `A*`, Aterrizaje y Desarme (`navegacion_waypoints_m2.py`)](#96-planificador-online-a-aterrizaje-y-desarme-navegacion_waypoints_m2py)
   - [9.7. Visor 3D Interactivo en Tiempo Real (`visor_mapeo_tiempo_real.py`)](#97-visor-3d-interactivo-en-tiempo-real-visor_mapeo_tiempo_realpy)
10. [Matriz Maestra de Desafíos Técnicos, Causas Raíz y Soluciones de Ingeniería](#10-matriz-maestra-de-desafíos-técnicos-causas-raíz-y-soluciones-de-ingeniería)

---

## 1. Arquitectura General Consolidada del Sistema

```mermaid
flowchart LR
    subgraph Host["Host Ubuntu 24.04 LTS + GPU Hibrida (Intel X11 + NVIDIA RTX 4060)"]
        subgraph Contenedor["Contenedor Distrobox (airsim22 - Ubuntu 22.04)"]
            GZ["Gazebo Classic 11 (Mundos M1, M2 y M2 Waypoints)"]
            SENS["Sensores a Bordo: RPLIDAR 360 + PX4Flow LED + LiDAR 1D"]
            PX4["PX4 SITL v1.14.3 (EKF2 Sin GPS)"]
            NAV["Piloto Reactivo v3 / Planificador Online A* (navegacion_waypoints_m2.py)"]
            CAP["Captura 6-DOF (capturar_lidar_continuo.py)"]
        end
        VIS["Visor 3D en Tiempo Real Open3D (visor_mapeo_tiempo_real.py)"]
        O3D["Reconstruccion Final 3D (ensamblar_mapa.py + MeshLab)"]
        QGC["QGroundControl / Logs ULog"]
    end

    GZ --> SENS
    SENS -- " Barrido 360 a 10 Hz (gz topic -e) " --> NAV
    SENS -- " Barrido + Pose 6-DOF " --> CAP
    SENS -- " Flujo Optico 20 Hz + Rango 1D + IMU " --> PX4
    NAV <-- " MAVLink OFFBOARD 20 Hz + Land/Disarm (UDP :14540) " --> PX4
    NAV -- " Ruta activa A* y Punto B (ruta_astar_viva.csv) " --> VIS
    PX4 -- " Fuerzas de Motores (ODE Quick) " --> GZ
    CAP -- " Fotogramas frame_XXXX.ply en vivo " --> VIS
    CAP -- " Consolidacion post-vuelo " --> O3D
    PX4 <-- " Telemetria UDP :14550 y Logs .ulg " --> QGC
```

El subsistema de navegación autónoma opera de forma concurrente en **tres hilos sincronizados**:
- **Hilo 1 (`hilo_lector_lidar`):** Se suscribe directamente al bus interno de Gazebo (`/gazebo/default/iris_rplidar/rplidar/link/laser/scan`) a **10 Hz**, distinguiendo impactos finitos reales en roca frente a lecturas abiertas (`inf`) y registrando un contador secuencial libre de latencia de puentes externos.
- **Hilo 2 (`hilo_control_offboard`):** Mantiene el lazo de control en tiempo real a **20 Hz** enviando simultáneamente posición local y *feedforward* de velocidad (`SET_POSITION_TARGET_LOCAL_NED`, `type_mask = 480`), además de monitorear `EXTENDED_SYS_STATE` (`landed_state`) para secuencias autónomas de aterrizaje y desarme.
- **Hilo Principal (Exploración Reactiva `v3` o Planificación Dinámica `A*`):** Ejecuta el pre-armado y despegue suave a $1.20\text{ m}$ de altura, el filtro espacial anti-hélices, el escudo perimetral repulsivo de $360^\circ$ y —en la versión `Waypoints`— la integración en vivo de una **Grilla de Ocupación 2D inicialmente en blanco** con replanificación `A*` octil hacia el `Punto B`, seguida de calibración láser en esquina, descenso controlado y desarme confirmado de motores.

---

## 2. Estructura Completa de Archivos, Scripts y Modelos

| Archivo / Directorio | Rol Técnico en la Versión 4 |
| :--- | :--- |
| `navegacion_autonoma_lidar.py` | Cerebro de exploración libre 100 % reactiva con RPLIDAR 360° (v3): alta velocidad adaptativa (`0.85 m/s`), escudo perimetral 360°, memoria local de corto plazo y control `OFFBOARD` (`type_mask = 480`). |
| `navegacion_waypoints_m2.py` | Cerebro de misión autónoma `Punto A → Punto B` sin mapa previo: construye en línea una Grilla de Ocupación (`0.50 m`), planifica y replanifica rutas con `A*` octil ante bloqueos, exporta `ruta_astar_viva.csv`, calibra en esquina, aterriza suavemente y desarma motores. |
| `visor_mapeo_tiempo_real.py` | Ventana gráfica interactiva en **Open3D (`30 FPS`)** que lee en vivo cada nuevo `frame_XXXX.ply` para mostrar cómo se descubre el mapa subterráneo, la posición del dron, la estela recorrida y el trazado verde vivo de `A*`. |
| `start_gazebo_px4.sh` / `start_gazebo_px4_m2.sh` / `start_gazebo_px4_waypoints.sh` | Arrancadores independientes para `M1` (`tunel_subterraneo.world`), `M2` (`subt_red_tuneles_m2.world`) y `M2 Waypoints` (`subt_red_tuneles_m2_waypoints.world`), con limpieza de puertos, contenedor `airsim22` y aceleración NVIDIA RTX 4060. |
| `iniciar_v4.sh` / `iniciar_v4_m2.sh` / `iniciar_v4_waypoints.sh` | Lanzadores de escritorio (`.desktop`) que abren **3 consolas coordinadas** (Consola 1: Gazebo+PX4, Consola 2: Vuelo Autónomo o Misión A→B, Consola 3: Visor 3D en Tiempo Real + MeshLab). |
| `volar_autonomo.sh` / `volar_waypoints_m2.sh` | Ejecutan el piloto correspondiente dentro de `airsim22`, guardan el registro de consola en `logs_vuelo/` y extraen automáticamente el último log `.ulg` de PX4. |
| `consola_mapeo_lista.sh` / `consola_vuelo_waypoints_lista.sh` | Scripts asistentes de consola interactiva que dejan pre-cargados los comandos de captura + visor 3D en vivo, ensamblado `.ply` + MeshLab y despegue de misión. |
| `etapa1_flujo_lidar_con_gps.params` | Parámetros de validación intermedia (Etapa 1): flujo óptico, telémetro láser inferior como referencia primaria de altura (`EKF2_HGT_REF = 2`), ganancia `MPC_XY_P = 0.5` y offsets al centro de gravedad. |
| `etapa2_sin_gps.params` | Parámetros definitivos GPS-Denied (Etapa 2): desactiva por completo el GPS (`EKF2_GPS_CTRL = 0`) y habilita armado subterráneo sin GPS (`COM_ARM_WO_GPS = 1`). |
| `cargar_params_px4.py` | Inyector MAVLink de archivos `.params` con empaquetado IEEE-754 exacto para enteros `INT32` y flotantes `REAL32`, verificando `PARAM_VALUE` parámetro por parámetro. |
| `capturar_lidar_continuo.py` | Grabador asíncrono de barridos LiDAR 360° sincronizados con la pose 6-DOF del sensor, exportando nubes individuales `dataset_lidar/frame_XXXX.ply` y `trayectoria_dron.csv`. |
| `ensamblar_mapa.py` | Reconstructor volumétrico 3D post-vuelo con Open3D y *ray-casting* de ocupación que genera el gemelo punteado completo (`mapa_global_perfecto.ply`) para **MeshLab**. |
| `gazebo_cave_world/worlds/tunel_subterraneo.world` | Escenario 1 (`M1`): red hermética de galerías de $4.0\text{ m}$ de ancho, curva en L y Gran Cámara de $16 \times 16\text{ m}$ con pilares sobre suelo `Cave/SueloRoca` (incluye `.modo_oscuro`). |
| `subt_m2_models/subt_red_tuneles_m2.world` | Escenario 2 (`M2`): red subterránea ($\sim 85 \times 55\text{ m}$) *DARPA SubT* con túneles abovedados, cruce de 4 vías, curvas de $90^\circ$ y sala techada de $22 \times 50\text{ m}$ con 9 pilares en damero. |
| `subt_m2_models/subt_red_tuneles_m2_waypoints.world` | Variante dedicada del Escenario `M2` para la misión `Waypoints` que incorpora un derrumbe macizo de rocas (`derrumbe_tunel_central`) bloqueando el pasillo central para exigir replanificación autónoma en vivo. |
| `scripts/apply_px4_patches.py` | Parches automatizados sobre `PX4-Autopilot` para *spawn* configurable (`PX4_SITL_X/Y/Z/PSI`), supresión de `poll timeout` y compatibilidad del plugin láser. |

---

## 3. Hito 1 — Rediseño del Entorno Virtual: De `cave_world.world` a Escenarios Herméticos (`M1` y `M2`)

### 3.1. Por qué falló el mapa inicial (`cave_world.world`)
En el arranque de la Versión 4 se probó el escenario modular externo `cave_world.world`, ensamblado a partir de bloques orgánicos de caverna (*DARPA SubT Cave Tiles*). En las pruebas de vuelo aparecieron **cuatro fallos estructurales severos**:
1. **Escenario suspendido en el aire sin suelo continuo:** El mapa carecía de un plano físico base (`ground_plane`) debajo de los módulos.
2. **Grietas, vacíos y secciones fantasma entre bloques:** Las costuras entre piezas dejaban aberturas invisibles y tramos sin malla de colisión efectiva; cuando el dron sobrevolaba una grieta, la referencia vertical caía abruptamente al vacío infinito ($Z \to -\infty$) o el vehículo atravesaba geometría fantasma.
3. **Sobrecarga poligonal y bloqueo gráfico (`.dae`):** Las mallas orgánicas de decenas de miles de triángulos por bloque y texturas pesadas degradaban el *Real Time Factor* (RTF) y congelaban el cliente gráfico de Gazebo Classic.
4. **Imposibilidad de medición geométrica exacta:** Las paredes irregulares impedían cuantificar con rigor la precisión del centrado en el eje del túnel y la deriva real del estimador.

### 3.2. Construcción del banco de pruebas hermético `tunel_subterraneo.world` (`M1`)
Para contar con un entorno físicamente estanco, reproducible y de alto rendimiento (`60 FPS`, `RTF = 1.00`), se construyó desde cero `tunel_subterraneo.world` con motor físico optimizado **ODE Quick** (`max_step_size = 0.004 s`, `real_time_update_rate = 250 Hz`):
- **Suelo universal continuo (`300 × 300 m` en $Z = 0.0\text{ m}$):** Elimina de raíz cualquier caída al vacío y aplica el material OGRE de alto contraste `Cave/SueloRoca` (`RockPile_Albedo.png` con `scale 0.006 0.006`, equivalente a un grano repetido cada $1.8\text{ m}$) indispensable para el flujo óptico.
- **Topología controlada sin huecos:** Galería 1 recta ($17\text{ m} \times 4.0\text{ m}$), intersección obligatoria en **L** de $90^\circ$, Galería 2 ($14\text{ m} \times 4.0\text{ m}$) y **Gran Cámara Subterránea ($16 \times 16\text{ m}$)** con pilares mineros de roca ($1.5 \times 1.5 \times 3.5\text{ m}$) y arcos superiores de entibación.
- **Iluminación dual intercambiable (Modo Claro de Inspección vs. Modo Oscuro Total):**
  - En `.modo_oscuro`, se eliminan todas las luces ambientales (`ambient = 0.002`) para validar el vuelo subterráneo real iluminado únicamente por el LED inferior del propio dron.
  - En modo iluminado de inspección visual, se utilizan luces direccionales rasantes hacia los muros (`direction = ±0.7 ±0.7 -0.05`, `<cast_shadows>0</cast_shadows>`), evitando encandilar y saturar a blanco (`255`) el parche de suelo de $4.2\text{ cm}$ bajo el LED cuando el dron está posado en tierra previo al armado.

### 3.3. Escalamiento al Escenario `M2` (`subt_red_tuneles_m2.world` — `~85 × 55 m`)
Una vez dominada la navegación en `M1`, se diseñó un segundo ejecutable independiente de escritorio (**`Simulador Dron V4 (Gazebo) M2`**) sobre una red multicamino más de cuatro veces mayor ($\sim 85 \times 55\text{ m}$):
- Incorpora túneles abovedados texturizados con activos oficiales de *DARPA SubT* (`tunnel_tile_1` cruce de 4 vías, `tunnel_tile_2` curvas abovedadas de $90^\circ$, `tunnel_tile_5` galerías rectas con arcos de madera y `tunnel_tile_blocker`), conectados a una **Gran Sala Subterránea Techada de $22 \times 50\text{ m}$ con 9 pilares mineros escalonados en damero**.
- **Lección crítica aplicada en `M2`:** Al importar inicialmente las mallas `.dae` crudas de *Gazebo Fuel* (`91,536` triángulos de colisión, `23` URLs remotas obsoletas incrustadas en XML y un sub-malla `GroundMesh` de barro liso con desviación estándar `std = 7.9` que tapaba `Cave/SueloRoca`), el simulador caía a `1.7–5 FPS` y el flujo óptico reportaba `Number of good matches: 1, desired: 20` (`quality = 0`, impidiendo el armado). Convertir la geometría de los módulos a primitivas abovedadas nativas de Gazebo con texturas locales `512×512` y dejar expuesto el suelo `Cave/SueloRoca` en $Z = 0.0\text{ m}$ devolvió de inmediato el **`RTF = 1.00` a 60 FPS** y el armado instantáneo sin GPS.

---

## 4. Hito 2 — Evolución del Algoritmo de Vuelo y Resolución de Colisiones con el LiDAR 360°

```mermaid
flowchart TD
    I0["Iteracion 0: Ruta por 8 Waypoints Fijos (0.10 m/s, con GPS)"] -->|"Limitacion: depende de mapa previo y deriva sin GPS"| I1["Iteracion Reactiva v0: Centrado y Giro Puro con RPLIDAR"]
    I1 -->|"Fallos 1-7: signo invertido, falsos bloqueos a 60 deg y cabeceo"| I2["Iteracion v1: Desplazamiento Lateral vy + Pasillo Frontal + Histeresis"]
    I2 -->|"Fallos 8-10: mascara en tierra (0 angulos) cortaba helices en vuelo"| I3["Iteracion v2: Umbral 0.35 m + Confirmacion en 2 Barridos (0.16 m/s)"]
    I3 -->|"Reto de velocidad: rayos inf en Gazebo y roces diagonales a 0.50 m/s"| I4["Iteracion Final v3: Crucero 0.85 m/s + Memoria 4s + Escudo 360 + Feedforward"]
```

### 4.1. Fase Base (Iteración 0): Navegación Guiada por Waypoints y Escudo Básico
En la primera puesta en marcha sobre `tunel_subterraneo.world`, se validó el enlace `MAVLink OFFBOARD` (`type_mask = 2552`) mediante una máquina de estados de **3 fases** hacia una lista predefinida de 8 coordenadas a $1.20\text{ m}$ de altura (`MPC_XY_CRUISE = 0.15 m/s`, `MPC_ACC_HOR = 0.10 m/s²`):
1. **Fase 1 (Giro puro en el sitio):** Orientación de proa a $6^\circ/\text{s}$ hasta alinear $|\psi_d - \psi| \le 2^\circ$ antes de trasladarse, evitando inclinar bruscamente el plano del LiDAR 2D.
2. **Fase 2 (Interpolación lineal progresiva con pausa frontal):** Avance del setpoint a $0.10\text{ m/s}$ ($x_{\text{ref}} = x_0 + u_x s$, $y_{\text{ref}} = y_0 + u_y s$), deteniendo $s$ si el cono frontal (`160°–200°`) bajaba de `0.90 m`.
3. **Fase 3 (Convergencia):** Espera en bucle cerrado hasta cumplir un error $\le 0.40\text{ m}$ y escaneo panorámico final de $360^\circ$ en la cámara `(12.0, 24.0)`.

> [!NOTE]
> **Por qué se superó la Fase Base:** Aunque demostró estabilidad mecánica, un dron subterráneo real **no conoce de antemano las coordenadas del túnel** y, al apagar el GPS (`EKF2_GPS_CTRL = 0`), la posición local $(x, y)$ acumula deriva con el tiempo, haciendo inviable seguir waypoints absolutos. Era imprescindible diseñar un **cerebro 100 % reactivo guiado únicamente por el RPLIDAR 360°**.

---

### 4.2. Iteración Reactiva `v0 → v1`: Diagnóstico de los 7 Fallos que Causaban Choques Continuos
En los primeros ensayos de navegación puramente reactiva (`navegacion_reactiva_lidar_puro.py`), el dron **colisionaba repetidamente contra las murallas, quedaba atrapado girando frente a paredes laterales o se precipitaba al inclinarse**. La auditoría matemática del código y los logs reveló **7 errores raíz**:

1. **Centrado con el signo matemático invertido (el más destructivo):**
   - *Causa:* Ante un bloqueo frontal el algoritmo giraba correctamente hacia el lado más abierto, pero en avance recto calculaba `correccion = -(der - izq) * kp`, girando la proa **hacia el muro más cercano**. Ambos modos se contradecían y empujaban al dron directo contra la pared.
   - *Solución:* Se reemplazó el giro de proa por un **desplazamiento traslacional lateral puro** (sin desalinear el rumbo del túnel) hacia el flanco con mayor holgura:

     $$v_y = \mathrm{clip}\left(K_{\text{centrado}} \cdot \frac{d_{\text{der}} - d_{\text{izq}}}{2},\ -v_{y,\max},\ +v_{y,\max}\right)$$
2. **Falsos bloqueos frontales al acercarse a muros laterales:**
   - *Causa:* El freno frontal tomaba el mínimo de un cono ancho de $\pm 60^\circ$. Si el dron estaba a $d = 0.95\text{ m}$ de un muro lateral paralelo, el rayo a $60^\circ$ lo impactaba a $d / \sin(60^\circ) = 1.10\text{ m}$, disparando un **bloqueo frontal falso** aunque el túnel adelante estuviera totalmente despejado. Combinado con el error 1, el dron iba hacia el muro, se bloqueaba y quedaba rotando indefinidamente.
   - *Solución:* Cálculo geométrico del **pasillo frontal rectangular**: solo frenan los rayos cuya proyección lateral cae dentro del ancho físico del vehículo con margen ($x = r\cos\theta > 0$ y $|r\sin\theta| < W_{\text{pasillo}}$).
3. **Indecisión y oscilación en esquinas (falta de histéresis):**
   - *Causa:* En cada ciclo de $50\text{ ms}$ se recalculaba si girar a izquierda o derecha; en esquinas simétricas las aperturas se igualaban y la orden alternaba de signo sin completar jamás los $90^\circ$.
   - *Solución:* Memoria de bloqueo (`sentido_giro` enclavado en $-1$ o $+1$) que solo se libera cuando el pasillo frontal supera con holgura `DIST_LIBERAR_GIRO`.
4. **Despegue a ciegas y congelamiento silencioso del tópico LiDAR:**
   - *Causa:* Si `gz topic` demoraba o se interrumpía en vuelo, el vector quedaba lleno de `10.0 m` ("camino libre") y el dron avanzaba a ciegas contra la roca.
   - *Solución:* Prohibición de despegar sin barridos frescos, paso automático a *hover* si la edad del barrido supera `0.5 s` (`LIDAR_MAX_EDAD_S`) y aterrizaje autónomo de emergencia si supera `3.0 s`.
5. **Paredes muy cercanas interpretadas como espacio libre (`10.0 m`):**
   - *Causa:* Convertir toda lectura $\le 0.32\text{ m}$ en `10.0 m` hacía que, si el dron llegaba a $30\text{ cm}$ de una muralla, el muro "desapareciera" y el dron acelerara contra él.
6. **Captura accidental del `HEARTBEAT` de QGroundControl y salida de `OFFBOARD`:**
   - *Causa:* `wait_heartbeat()` sin filtro podía enlazar con QGroundControl (`sysid = 255`) en vez del dron (`sysid = 1`), fallando el armado o peleando contra el *failsafe*.
   - *Solución:* Filtro estricto `HEARTBEAT.autopilot != MAV_AUTOPILOT_INVALID` y verificación secuencial temporizada de `OFFBOARD` y `ARM`.
7. **Inclinación del plano láser 2D contra el suelo (`pitch` / `roll` excesivos):**
   - *Causa:* Al estar el RPLIDAR 2D solidarizado al chasis, un cabeceo fuerte inclina el haz láser hacia el piso o el techo, viendo un muro fantasma delante del dron.
   - *Solución:* Si $|\phi|$ o $|\theta|$ superan `INCLINACION_MAX_DEG`, se congela el avance hasta recuperar la horizontalidad.

---

### 4.3. Iteración `v1 → v2`: Fracaso de la Máscara de Chasis y Ecos en las Hélices en Vuelo
Para resolver el punto 5 en `v1`, se intentó calibrar en tierra una "máscara angular de chasis" descartando los ángulos que dieran lecturas cortas antes de despegar. El análisis del log `18_34_37.ulg` demostró por qué falló en vuelo:
- Con el dron posado y nivelado en tierra, el plano del RPLIDAR ($z = +0.10\text{ m}$) pasa limpio por encima de los cuatro rotores ($z = +0.023\text{ m}$), por lo que la máscara **aprendió 0 ángulos obstruidos**.
- En vuelo, al inclinarse ligeramente para maniobrar o con la vibración dinámica en ODE, algunos rayos rozaban las puntas de los discos de las hélices (radio total $0.256 + 0.128 = 0.384\text{ m}$), inyectando lecturas espurias de `0.0–0.2 m` que provocaron **21 bloqueos falsos en plena recta** y órdenes contradictorias justo antes de chocar en la esquina.
- **Correcciones introducidas en `v2`:**
  1. Descarte limpio de lecturas menores a `RANGO_MIN_VALIDO` (no se convierten en `10 m` ni en obstáculo: simplemente se excluyen del conjunto de puntos).
  2. Confirmación de bloqueo frontal solo tras **`BARRIDOS_CONFIRMAR_BLOQUEO = 2` barridos nuevos consecutivos** ($0.2\text{ s}$ a $10\text{ Hz}$).
  3. **Corte inmediato de inercia del setpoint** (`vel_filtrada = 0.0`) al confirmarse un bloqueo, eliminando los $\sim 2\text{ s}$ que seguía empujando la rampa lenta anterior.

---

### 4.4. Iteración `v2 → v3` (Vigente): Velocidad Adaptativa (`0.85 m/s`), Memoria Local y Escudo 360°
Con `v2` el dron completaba todo el túnel sin GPS, pero a una velocidad conservadora de `0.16 m/s` ($\sim 508\text{ s}$ por recorrido). Al escalar primero a `0.50 m/s` (log `19_15_43.ulg`), el dron completó la ruta mucho más rápido, pero **rozó un par de veces las murallas en entradas diagonales** y mostró micro-frenazos ocasionales en recta.

La inspección cruzada de los archivos `.ulg`, logs de consola y nubes `.ply` destapó **dos fenómenos físicos clave del simulador** y permitió diseñar la arquitectura definitiva **v3 (`0.85 m/s` con cero roces)**:

1. **Pérdida temporal de rayos (`inf`) en el motor CPU de Gazebo en movimiento:**
   - En Gazebo Classic 11, el sensor `type="ray"` (`ODEMultiRayShape`) ejecuta colisiones en un hilo paralelo a `ODEPhysics::UpdatePhysics()`. Al desplazarse el dron por encima de $\sim 0.30\text{ m/s}$, algunos barridos devolvían `inf` temporalmente en los 12 rayos centrales del pasillo frontal, haciendo que un muro ya detectado a $4.1\text{ m}$ saltara a `10.0 m`, reiniciara el contador de confirmación y retrasara la frenada.
   - **Solución (`memoria_lidar` de $4.0\text{ s}$):** Los impactos finitos reales ($d < 17.5\text{ m}$) validados espacialmente se almacenan durante $4.0\text{ s}$ y se reproyectan al marco actual del dron usando únicamente el desplazamiento relativo $(\Delta x, \Delta y, \Delta \psi)$ del flujo óptico + IMU:

     $$p_x = x_{\text{act}} + d\cos(\psi_{\text{act}} - \alpha), \qquad p_y = y_{\text{act}} + d\sin(\psi_{\text{act}} - \alpha)$$

     Los rayos finitos frescos mandan siempre (cero deriva acumulada), mientras que cualquier caída puntual a `inf` queda cubierta sin retardo al girar.
2. **Filtro espacial de vecindad angular anti-hélices (`RANGO_MIN_VALIDO = 0.48 m` + 2 vecinos):**
   - Además de elevar el radio mínimo a `0.48 m` (cubriendo con holgura los $0.384\text{ m}$ de las puntas de hélice a mayor *pitch*), cada impacto finito exige al menos **2 rayos vecinos** dentro de $\pm 2^\circ$ a distancia coherente ($\le \max(0.32,\ 0.22\,d)$), suprimiendo el **100 % de los micro-frenazos falsos** en galería recta.
3. **Pasillo predictivo alineado al vector real de velocidad + bigotes diagonales (`pasillo_efectivo`):**
   - Cuando el dron avanza y se centra lateralmente a la vez $(v_x, v_y)$, su trayectoria real va sesgada respecto a la nariz. Ahora se evalúa el mínimo entre el tubo de proa, el tubo proyectado sobre el vector unitario de velocidad real $\hat{u}_v = (v_x, v_y)/\|v\|$ y dos bigotes diagonales ($\pm 22^\circ\text{ a }48^\circ$).
4. **Escudo repulsivo perimetral de $360^\circ$ (`DIST_ESCUDO_PARED = 1.15 m`) y centrado acotado en cámaras:**
   - Evalúa 12 sectores de $30^\circ$ alrededor de todo el dron; si cualquier muro o pilar entra dentro de $1.15\text{ m}$, suma un vector repulsivo suave alejándose del obstáculo (incluso mientras rota en esquina). Además, acota la asimetría de centrado a `TOPE_CENTRADO_M = 3.50 m` para que en cámaras anchas ($16\text{ m}$ o $22\text{ m}$) el dron vuele recto sin derivar de costado hacia los pilares.
5. **Velocidad progresiva continua (`0.26 → 0.50 → 0.85 m/s`), rampa asimétrica y *feedforward* (`type_mask = 480`):**
   - Interpola suavemente la velocidad según la distancia frontal libre y la holgura lateral, frena casi al doble de tasa (`0.85 m/s²`) que acelera (`0.45 m/s²`), limita la cuerda elástica del setpoint a `0.45 m` e inyecta velocidad directa `(vx, vy)` y `yaw_rate` a PX4 mediante `type_mask = 480`.

```mermaid
stateDiagram-v2
    [*] --> Crucero_Adaptativo: Frente >= 4.30 m
    Crucero_Adaptativo --> Perfilado_Curva: 1.55 m <= Frente < 4.30 m
    Perfilado_Curva --> Crucero_Adaptativo: Frente >= 4.30 m
    Perfilado_Curva --> Confirmando_Freno: Frente < 1.55 m (1er barrido)
    Crucero_Adaptativo --> Confirmando_Freno: Frente < 1.55 m (1er barrido)
    Confirmando_Freno --> Bloqueo_Rotacion: 2 barridos seguidos < 1.55 m
    Confirmando_Freno --> Perfilado_Curva: Frente >= 1.55 m
    Bloqueo_Rotacion --> Perfilado_Curva: Frente > 2.25 m (libera histeresis)
```

---

## 5. Hito 3 — Configuración Hardware-Realista de Sensores y Estimación `EKF2` 100 % Sin GPS

Para garantizar que la simulación represente fielmente un prototipo real de exploración subterránea equipado con un módulo óptico-láser **MicoAir MTF-01** y un **SLAMTEC RPLIDAR S2L**, se ejecutó una actualización integral de sensores y del estimador `EKF2` en dos etapas auditadas mediante logs `.ulg`.

### 5.1. Modificaciones físicas en los modelos SDF de Gazebo (`iris_rplidar`)

| Cambio | Archivo Modificado | Ajuste Aplicado y Justificación de Hardware Real |
| :---: | :--- | :--- |
| **A** | `iris_rplidar.sdf` y `lidar/model.sdf` | **Reorientación del LiDAR 1D hacia el suelo:** El modelo `iris_rplidar` original traía el telémetro `lidar` invertido apuntando al techo (`pitch = 3.1415 rad`). Se corrigió su pose a `-0.12 0 0 0 0 0` (apuntando a $-Z$) y se acotó su rango a `min_distance = 0.06 m`, `max_distance = 8.0 m` (rango real del telémetro integrado en el MTF-01). |
| **B** | `flow_cam/model.sdf` e `iris_rplidar.sdf` | **Cámara de flujo óptico realista (`px4flow`):** Campo de visión ajustado de `0.25 rad` a `horizontal_fov = 0.73 rad` ($42^\circ$, lente real del MTF-01), plano de recorte cercano reducido de `0.10 m` a **`near = 0.02 m`** (crítico: posado en tierra la lente queda a $5.4\text{ cm}$ del suelo; con `near = 0.10 m` atravesaba el plano del piso dando `quality = 0` e impidiendo armar sin GPS) y **`hasGyro = false`** para que PX4 compense la rotación con su propia IMU principal. |
| **C1–C3** | `suelo_roca.material`, `tunel_subterraneo.world` y `flow_cam/model.sdf` | **Suelo de roca + Oscuridad subterránea + Foco LED coaxial:** Se creó el material `Cave/SueloRoca` y se integró un foco `<light name="led_flujo" type="spot">` coaxial bajo la cámara de flujo óptico (`range = 6.0 m`, `outer_angle = 1.35 rad`, `constant = 0.2`). Validado en 3 pruebas: calidad de flujo `177.6` con luz → `0.0` a oscuras sin LED → **`179.6` en oscuridad total con el LED activo**. |
| **D** | `rplidar/model.sdf` | **Alcance real de 18 m:** Rango máximo del RPLIDAR 2D ampliado de `6 m` a `<max>18</max>` (`min = 0.2 m`), equivalente al **SLAMTEC RPLIDAR S2L** real. |

### 5.2. Parametrización del Estimador `EKF2` (Etapas 1 y 2)

> [!WARNING]
> **Nota sobre firmware PX4 v1.14.3:** El parámetro `SENS_FLOW_ROT` no existe en este firmware (fue reemplazado por la rotación interna del puente MAVLink/uORB de flujo óptico), por lo que se excluyó de los archivos `.params` para mantener configuraciones 100 % limpias y verificables en el log. Asimismo, `EKF2_HGT_REF` requiere reiniciar el autopiloto tras su primera carga para surtir efecto en `parameters.bson`.

| Parámetro | Etapa 1 (Con GPS) | Etapa 2 (Sin GPS) | Función en el Estimador y Lazo de Control |
| :--- | :---: | :---: | :--- |
| `EKF2_OF_CTRL` | `1` | `1` | Habilita la fusión de velocidad horizontal del sensor de flujo óptico. |
| `EKF2_RNG_CTRL` | `2` | `2` | Habilita la fusión continua (sin condiciones restrictivas) del telémetro láser 1D inferior. |
| `EKF2_HGT_REF` | `2` | `2` | Establece el **telémetro láser (Range Sensor)** como referencia primaria de altura sobre el suelo. |
| `MPC_XY_P` | `0.5` | `0.5` | Suaviza la ganancia proporcional de posición horizontal para evitar cabeceos bruscos. |
| `EKF2_OF_POS_X/Y/Z` | `-0.119 / -0.050 / 0.012` | `-0.119 / -0.050 / 0.012` | Brazo de palanca exacto (en metros FRD) desde el centro de gravedad (CG) a la cámara `px4flow`. |
| `EKF2_RNG_POS_X/Y/Z` | `-0.119 / 0.000 / 0.012` | `-0.119 / 0.000 / 0.012` | Brazo de palanca exacto (en metros FRD) desde el CG al LiDAR 1D inferior. |
| `EKF2_GPS_CTRL` | *(por defecto `7`)* | **`0`** | **Desactiva al 100 % la fusión de posición y velocidad GPS en `EKF2`.** |
| `COM_ARM_WO_GPS` | *(por defecto)* | **`1`** | Permite pre-armado y despegue autónomo sin solución GPS. |

### 5.3. Resultados Cuantitativos Validados en Vuelo Completo a Oscuras (`etapa2_sin_gps_recorrido_completo.ulg`)

| Métrica Evaluada en ULog | Resultado Medido (Etapa 2 — Sin GPS, Túnel Oscuro con LED) |
| :--- | :--- |
| **Banderas `estimator_status_flags`** | `cs_gps = False`, `cs_opt_flow = True`, `cs_rng_hgt = True` durante el 100 % del vuelo |
| **Calidad del Flujo Óptico (`quality`)** | Media **`179.6 / 255`** (correlación velocidad flujo vs. EKF = **`0.98`**, error RMS $\sim 2.4\text{ cm/s}$) |
| **Rechazos de innovación (`reject_optflow`)** | **`0` rechazos** en todo el recorrido subterráneo |
| **Regulación de Altura Real sobre el Suelo** | **`1.193 ± 0.018 m`** (referencia comandada: `1.200 m`, error medio $< 7\text{ mm}$) |
| **Deriva Acumulada sin GPS (EKF vs. Pose Real Gazebo)** | **`0.44 m`** netos tras **`81.3 m`** recorridos (**`0.54 %`** de la distancia viajada) |

### 5.4. Anatomía Operativa de la Cámara `PX4Flow (MTF-01)` y el `Camera Frustum` Verde en Gazebo

La microcámara óptica inferior (`px4flow` en `iris_rplidar.sdf`, definida en `flow_cam/model.sdf`) no es un elemento visual pasivo: con el GPS deshabilitado (`EKF2_GPS_CTRL = 0`), constituye **el sensor crítico de odometría horizontal del autopiloto**. Si el suelo carece de textura o de iluminación (`quality = 0`), PX4 bloquea el estado de posición local y ni siquiera emite `Ready for takeoff!`.

| Sensor a Bordo | Rol Principal en Vuelo Subterráneo Sin GPS |
| :--- | :--- |
| **Cámara `PX4Flow (MTF-01)` + Foco LED + LiDAR 1D Inferior** | **Odometría y Estabilidad Local (*Saber cómo se mueve y dónde está el dron*):** Mide la velocidad real sobre el suelo $(v_x, v_y)$ y la altura $h$, evitando que el dron derive contra los muros en *hover* y manteniendo el marco `LOCAL_POSITION_NED` con el que navega `A*` y se ensamblan las nubes `.ply`. |
| **`RPLIDAR 360°` Superior** | **Percepción Geométrica, Evasión y Mapeo (*Ver el entorno*):** Escanea horizontalmente hasta `18 m` para detectar murallas y pilares, alimentar el escudo perimetral $360^\circ$, registrar los fotogramas `.ply` y actualizar la grilla de ocupación del planificador `A*`. |

#### Funcionamiento físico en tiempo real (4 etapas)
1. **Iluminación coaxial propia (`led_flujo`):** Un foco `<light type="spot">` solidario a la lente proyecta un cono de luz blanca hacia el suelo (`-Z`), asegurando textura visible en la roca incluso en oscuridad subterránea absoluta.
2. **Captura de alta frecuencia (`100 Hz`):** El sensor captura `100` imágenes por segundo de **`64 × 64` píxeles** en escala de grises (`L8`), con recorte cercano `near = 0.02 m` para enfocar con nitidez incluso posado a `5.4 cm` del suelo antes de armar.
3. **Seguimiento óptico (*Optical Flow*):** El plugin `libgazebo_opticalflow_plugin.so` rastrea mediante OpenCV micro-bordes y granos de `Cave/SueloRoca` (reportados en consola como `Number of good matches`) y calcula el desplazamiento angular aparente de la imagen ($\omega_{\text{flow}}$ en $\text{rad/s}$), publicándolo a `20 Hz` hacia PX4.
4. **Compensación rotacional y escalado métrico en `EKF2`:** Como al cabecear o alabear (*pitch/roll*) la imagen también se desplaza aunque el dron no traslade su centro de masa, el estimador `EKF2` descuenta la velocidad angular medida por el giroscopio de la IMU ($\omega_{\text{imu}}$) y multiplica el resultado por la altura exacta al suelo $h$ medida por el **LiDAR 1D inferior**:

$$v_{\text{horizontal}} = h \cdot \left(\omega_{\text{flow}} - \omega_{\text{imu}}\right)$$

Al integrar $v_{\text{horizontal}}$ en el tiempo, PX4 obtiene la posición local $(X, Y)$ continua sin requerir satélites GPS.

#### ¿Qué representa la estructura geométrica cuadrada en alambre verde (`Camera Frustum`)?
Al observar de cerca el dron en Gazebo se aprecia una estructura piramidal de líneas verdes conectada a la caja gris trasera-inferior (`px4flow`). Esa figura corresponde al **`Camera Frustum` (pirámide truncada del campo de visión o `FOV`)**, generada automáticamente por Gazebo Classic al tener activa la etiqueta `<visualize>true</visualize>` en `flow_cam/model.sdf`:
- **¿Por qué su sección transversal es cuadrada?** Porque el sensor óptico captura una matriz exactamente cuadrada de **`64 × 64` píxeles** en escala de grises (`L8`) con un ángulo de apertura simétrico de **`42°` (`0.73 rad`)**.
- **¿Por qué parte del alambre verde se observa proyectado hacia el costado?** En **Gazebo Classic 11** existe un conocido desfase visual exclusivo del renderizador de guías de depuración (`CameraVisual`) cuando un sensor de cámara se monta con una rotación combinada de `90°` en cabeceo y `90°` en guiñada (`pose = -0.12 0.05 0 0 1.5708 1.5708`), haciendo que el alambre verde se dibuje desplazado lateralmente; sin embargo, **la lente física real del sensor apunta verticalmente hacia abajo (`-Z`)**, directamente sobre el círculo iluminado por el foco LED coaxial.

---

## 6. Hito 4 — Pipeline de Mapeo 3D en Tiempo Real (Open3D) y Reconstrucción Volumétrica para MeshLab

De forma paralela y no intrusiva respecto al puerto MAVLink `14540`, la Consola 3 integra tanto la reconstrucción volumétrica de alta densidad para **MeshLab** como una **ventana interactiva 3D en tiempo real (`Open3D`)** que muestra cómo el dron va revelando el entorno subterráneo segundo a segundo.

### 6.1. Captura Sincronizada 6-DOF y Reconstrucción Volumétrica Post-Vuelo

1. **Captura sincronizada 6-DOF (`capturar_lidar_continuo.py`):**
   - Lee en tiempo real cada barrido de `gz topic -e /gazebo/default/iris_rplidar/rplidar/link/laser/scan` junto con el bloque `world_pose` exacto del sensor (posición + cuaternión unitario $(q_x, q_y, q_z, q_w)$ sin desfase temporal).
   - Descarta ecos internos ($< 0.35\text{ m}$) y rayos abiertos en el límite de alcance, rota cada vector local por cuaternión al marco global 3D ($Z$-Up) y almacena fotogramas `dataset_lidar/frame_XXXX.ply` más la curva `trayectoria_dron.csv`.
2. **Ensamblado y Reconstrucción Volumétrica (`ensamblar_mapa.py`):**
   - Salto transparente al entorno anfitrión (`distrobox-host-exec`) para aprovechar **Open3D**.
   - Une todos los fotogramas con *voxel downsampling* de $2\text{ cm}$ y guarda el corte puro en `mapa_lidar_corte_2d.ply`.
   - Ejecuta una dilatación morfológica $3 \times 3$ (`PASO_GRILLA_OCC = 0.08 m`) para sellar poros entre impactos y lanza un **trazado vectorizado de 720 rayos por pose** desde la ruta de vuelo para identificar exactamente el interior libre escaneado sin desbordar jamás fuera de las murallas ni penetrar los pilares.
   - Genera `mapa_global_perfecto.ply` (respaldado también en `mapeado_cueva_completo.ply` / proyecto `mapeado cueva.mlp`) con gradiente celeste en muros y pilares, punteado turquesa/celeste en suelo y techo, y la **trayectoria 3D recorrida por el dron en naranja intenso**, lista para inspeccionar en **MeshLab** (superando `1.29M` de vértices en el recorrido completo de `M2`).

### 6.2. Interfaz Gráfica 3D de Descubrimiento en Tiempo Real (`visor_mapeo_tiempo_real.py`)

Para visualizar el descubrimiento del complejo subterráneo mientras ocurre el vuelo (sin esperar al cierre de la sesión), se diseñó `visor_mapeo_tiempo_real.py` integrado directamente en `consola_mapeo_lista.sh`:

1. **Ingesta incremental segura de archivos `.ply` y grillas hash espaciales (`30 FPS`):**
   - Con la bandera `--iniciar-captura`, limpia residuos previos, lanza `capturar_lidar_continuo.py` en segundo plano y vigila la aparición de cada nuevo `frame_XXXX.ply`, verificando su cabecera `element vertex N` antes de leerlo para jamás consumir un archivo a medio escribir en disco.
   - Indexa los impactos mediante tablas hash espaciales (`CELDA_MURO_M = 0.07 m` extruido en 18 niveles verticales de $Z = 0.0\text{ a }3.5\text{ m}$, y `CELDA_SUELO_M = 0.28 m` para el piso despejado), evitando duplicar geometría en zonas ya visitadas y manteniendo una fluidez constante a `30 FPS`.
2. **Semántica visual de las capas en vivo (el "lienzo" celeste no es previo; el dron lo va pintando):**
   - **Bordes celestes brillantes (`pcd_muros`) y "lienzo" punteado celeste de piso (`pcd_suelo`):** Al observar la ventana, todo el mapa desconocido inicia en **negro absoluto**. Conforme el dron avanza, los rayos reales del RPLIDAR 360° iluminan el suelo libre alrededor suyo (hasta `5.8 m`) y las paredes (hasta `17.5 m`), dejando detrás esa estela o "alfombra" celeste de terreno descubierto junto al abanico vivo de haces láser (`ls_rayos`).
   - **Línea naranja (`ls_ruta`):** Registro histórico del camino real **ya volado** por el dron.
   - **Esfera dorada (`esfera_dron`):** Posición 3D instantánea del vehículo en el presente.
   - **Controles interactivos en ventana:** Rotación orbital, zoom, paneo y atajos en vivo: **`[S]`** seguir automáticamente al dron, **`[I]`** cámara 3D isométrica, **`[C]`** vista cenital 2D tipo plano minero, **`[T]`** mostrar/ocultar techo, **`[A]`** mostrar/ocultar ruta `A*` y **`[Q / Esc]`** cerrar y ensamblar el mapa final para MeshLab.
3. **Resolución de ventana partida/congelada en sistema gráfico X11 con GPU híbrida (Intel + NVIDIA):**
   - *Problema detectado:* En la primera prueba en vivo, la ventana Open3D abría partida y congelada mostrando píxeles de las consolas traseras. La causa raíz fue que en un portátil Linux X11 con gráficos híbridos (`iGPU Intel` manejando el escritorio Xorg `:1` + `dGPU NVIDIA RTX 4060`), mientras Gazebo Classic **exige** `__NV_PRIME_RENDER_OFFLOAD=1` y `__GLX_VENDOR_LIBRARY_NAME=nvidia`, forzar esas mismas variables sobre el contexto `GLFW` de Open3D 0.20 impedía que `glXSwapBuffers` volcara el *framebuffer* a la ventana X11.
   - *Solución definitiva:* Al inicio de `visor_mapeo_tiempo_real.py` (antes de `import open3d`), el script detecta y purga `__NV_PRIME_RENDER_OFFLOAD`, `__GLX_VENDOR_LIBRARY_NAME` y `__VK_LAYER_NV_optimus` relanzándose limpiamente mediante `os.execve`, logrando renderizado OpenGL nativo impecable sobre X11 sin interferir con la aceleración NVIDIA de Gazebo.

---

## 7. Hito 5 — `Simulador Dron V4 Gazebo Waypoints`: Planificación Autónoma `Punto A → Punto B` (`Online A*`), Bloqueo del Túnel Central, Aterrizaje y Desarme

Como culminación del proyecto se diseñó un tercer ejecutable independiente de escritorio (**`Simulador Dron V4 Gazebo Waypoints`**, con ícono circular negro y plateado `icono_v4_waypoints.png`), capaz de cumplir una misión completa de punto a punto dentro de la red subterránea `M2` **sin mapa previo, sin GPS y sin intervención humana hasta el apagado total de motores**.

```mermaid
flowchart TD
    A["Despegue en Punto A (0,0) con Grilla 240x180 100% en Blanco"] --> B["Barrido RPLIDAR 360 a 10 Hz + Pose EKF2 Sin GPS"]
    B --> C["Actualizacion de MapaOcupacionOnline (0.50 m/celda, Inflado 1.05 m, Costo Suave 2.10 m)"]
    C --> D{"Distancia a Punto B <= 1.10 m?"}
    D -- "No" --> E["Planificador A* Octil (cada 0.40 s o inmediato si nuevo muro bloquea la ruta)"]
    E --> F["Publicacion Atomica de Linea Verde (ruta_astar_viva.csv) hacia Visor 3D"]
    F --> G["Seguimiento Pure Pursuit (2.20 m) + Escudo Repulsivo 360 + Control OFFBOARD 20 Hz"]
    G --> B
    D -- "Si" --> H["Fase 3: Calibracion Fina en Esquina con LiDAR 360 (Muro Este 3.10 m / Sur 2.60 m)"]
    H --> I["Hover Estable (1.8 s) + Descenso Vertical Controlado (0.24 m/s)"]
    I --> J["Toque Suave MAV_CMD_NAV_LAND + Confirmacion Tierra + Desarme Total (armado = False)"]
```

### 7.1. De Puntos de Paso Fijos a Autonomía Pura con Mapa Inicial 100 % en Blanco

En una primera prueba funcional se verificó la mecánica de vuelo hacia la esquina objetivo mediante puntos de paso sobre los cruces principales. Sin embargo, para que el vehículo sea verdaderamente autónomo e independiente, se rediseñó por completo `navegacion_waypoints_m2.py` bajo una premisa estricta:
- **Cero puntos intermedios y cero conocimiento previo del escenario:** El dron despega en el **Punto A `(0.0, 0.0)`** con toda su memoria espacial vacía (`0` muros registrados) y recibe como **único dato de misión** la coordenada relativa final (`PUNTO_B_META`):

  $$P_B = (68.8,\ -22.5)\text{ m}$$

  correspondiente a la esquina inferior derecha (sureste) de la Sala de Pilares.
- **Acoplamiento geométrico exacto `Gazebo ENU ↔ PX4 LOCAL_POSITION_NED`:** Al despegar en `(X_gz = 0, Y_gz = 0, PSI_gz = 0)`, PX4 inicializa su marco NED con guiñada $\psi_0 \approx +90.6^\circ$ ($+X_{\text{gz}}$ apunta al Este $+y_{\text{ned}}$ y $+Y_{\text{gz}}$ al Norte $+x_{\text{ned}}$). El piloto captura $(x_0, y_0, \psi_0)$ en el instante de activación y aplica una rotación ortogonal exacta (`local_a_ned` y `ned_a_local`, con $\psi_{\text{local,gz}} = \psi_0 - \psi_{\text{ned}}$), suprimiendo cualquier sesgo magnético inicial.

### 7.2. Grilla de Ocupación Online, Inflado *C-Space* y Funcionamiento de la Línea Verde (`A*` Octil)

El cerebro de planificación (`MapaOcupacionOnline`) construye y consulta el mapa mental del dron en pleno vuelo:
1. **Grilla de Ocupación Dinámica (`0.50 m/celda`):** Cubre un dominio de $120 \times 90\text{ m}$ (`240 × 180` celdas). Cuando una celda acumula $\ge 2$ impactos consistentes del RPLIDAR 360°, se confirma como roca sólida y propaga automáticamente dos anillos concéntricos:
   - **Zona prohibida dura (`RADIO_INFLADO_M = 1.05 m`):** Impide que el planificador trace rutas donde las hélices (radio $0.384\text{ m}$) puedan acercarse a paredes o pilares.
   - **Anillo de costo gradual (`RADIO_COSTO_SUAVE_M = 2.10 m`):** Añade una penalización suave cerca de las paredes que empuja las trayectorias hacia el eje central de los túneles.
2. **¿Qué representa exactamente la línea verde en el Visor 3D y cómo funciona?**
   - Mientras la **línea naranja** muestra el pasado (ruta ya volada) y la **esfera dorada** el presente, **la línea verde (`ls_astar`) representa el "pensamiento futuro" del dron en ese instante** hacia la esfera verde esmeralda del `Punto B`.
   - Bajo el principio estándar de navegación sin mapa previo (*Freespace Assumption*), toda celda negra aún no escaneada se asume libre hasta que el LiDAR demuestre lo contrario. En cada ciclo (`0.40 s`, o al instante si un obstáculo recién descubierto corta los próximos `5.5 m`), `planificar_astar` busca en $< 4\text{ ms}$ el camino óptimo de 8 direcciones minimizando:

$$f(n) = g(n) + h(n)$$

   donde $g(n)$ acumula la distancia recorrida ponderada por el costo de cercanía a muros y $h(n) = (\Delta x + \Delta y) + (\sqrt{2} - 2)\min(\Delta x, \Delta y)$ es la **heurística octil admisible** hacia el `Punto B`.
   - A continuación, `_suavizar_ruta` aplica *String-Pulling* (tensado de polilínea con verificación de margen libre) para eliminar escalones de cuadrícula, publica atómicamente los vértices en `dataset_lidar/ruta_astar_viva.csv` para el Visor 3D, y guía al dron mediante un punto *Pure Pursuit* (`LOOKAHEAD_PURSUIT_M = 2.20 m`) fusionado con el escudo perimetral repulsivo de $360^\circ$.

### 7.3. Prueba de Fuego con Derrumbe de Rocas en el Túnel Central y Replanificación de `180°`

Al volar sobre el escenario `M2` original (donde el túnel central está abierto de extremo a extremo), la heurística de `A*` elige naturalmente probar primero el túnel central por ser la vía geométricamente más corta hacia `(68.8, -22.5)` ($\sim 77\text{ m}$ frente a $\sim 91\text{ m}$ por el Sur), ajustando en vivo su línea verde a medida que descubre la longitud real de las paredes y esquivando los pilares interiores al entrar a la sala.

Para demostrar de forma inequívoca la capacidad de **descubrimiento y replanificación ante caminos cerrados** (sin alterar el mundo de la versión `M2` previa), se creó el escenario dedicado `subt_red_tuneles_m2_waypoints.world` incorporando un **derrumbe macizo de rocas (`derrumbe_tunel_central`) en `X ≈ 42.5–45.5 m, Y = 0.0 m`**:
- Como el derrumbe se encuentra a más de $22\text{ m}$ del cruce de 4 vías (`X = 20 m`) —**fuera del alcance máximo de `18 m` del RPLIDAR S2L**—, cuando el dron pasa por la intersección aún desconoce que el pasillo está bloqueado.
- **Comportamiento autónomo verificado en simulación real SITL:**
  1. El dron ingresa confiado $5.5\text{ m}$ dentro del túnel central hasta `(+25.5, -0.2) m` siguiendo su hipótesis inicial.
  2. En ese punto, los haces frontales del RPLIDAR impactan contra el frente irregular del derrumbe (`MurosDescubiertos` salta de `385` a `464`), pintando la barrera de roca en celeste en el Visor 3D.
  3. El camino central queda sellado en la grilla ($\infty$) y **la línea verde de `A*` se invierte instantáneamente `180°` hacia atrás**, trazando una nueva ruta hacia el cruce `(20, 0)` y bajando por la galería Sur.
  4. El dron frena suavemente a `0.02 m/s` (`MuroMin = 2.55 m`, cero riesgo de colisión), rota `180°` dentro de la galería, retrocede autónomamente hasta el cruce, dobla `90°` al Sur (`Y = -20 m`), ingresa por el portal inferior de la Sala de Pilares y alcanza el `Punto B` manteniendo una holgura mínima a muros y pilares $\ge 1.41\text{ m}$ durante toda la misión.

### 7.4. Desafíos Técnicos Resueltos durante la Integración del Planificador Dinámico

Durante las pruebas de estrés con múltiples galerías bloqueadas (incluyendo bloqueo simultáneo de los túneles Central y Sur para forzar exploración completa por el Norte) se identificaron y resolvieron **tres fenómenos sutiles de planificación en línea**:
1. **Erosión accidental de paredes confirmadas por rayos láser rasantes:**
   - *Problema:* En túneles largos donde el muro corre en $Y = -2.75\text{ m}$ (justo al centro de una fila de celdas de $0.50\text{ m}$), un rayo láser casi paralelo que impactaba $12\text{ m}$ más adelante rozaba geométricamente las celdas anteriores del mismo muro; al "tallar espacio libre" hasta $9\text{ m}$, restaba evidencia a roca ya confirmada y abría **poros fantasma** en paredes laterales, haciendo que `A*` intentara volver a meterse al callejón cerrado.
   - *Solución:* Acotar el tallado de limpieza cercano a `dist_libre = min(d - 0.95, 3.2 m)` (casi dos celdas antes del impacto y solo a corta distancia perpendicular) y elevar la saturación de roca a `TOPE_EVIDENCIA_MURO = 30` (`+2` por impacto frente a `-1` de limpieza).
2. **Oscilación de guiñada (`chattering` en `±180°`) al girar en callejones sin salida:**
   - *Problema:* Al invertirse `180°` la ruta frente a un derrumbe, pequeñas variaciones de centímetros en cada replanificación hacían saltar `err_yaw` entre $+179^\circ$ y $-179^\circ$, invirtiendo el signo de giro cada `0.40 s` sin completar la media vuelta.
   - *Solución:* Histéresis direccional en retornos pronunciados: si $|e_{\psi}| > 125^\circ$ (`err_yaw`) y el dron ya inició rotación ($|\dot{\psi}| > 0.12\text{ rad/s}$), conserva el mismo sentido de giro hasta superar el umbral.
3. **Equilibrio estático en esquinas de `90°` entre freno frontal y escudo repulsivo:**
   - *Problema:* Un umbral frontal excesivo (`1.25 m`) combinado con reducción severa de avance en giros podía igualarse en magnitud y sentido opuesto al empuje del escudo perimetral al rodear esquinas de intersección.
   - *Solución:* Ajuste de `DIST_FRENO_FRONTAL = 0.85 m` como guarda reactiva pura (respaldada por el inflado duro de `1.05 m` de `A*`) y factor mínimo de avance `0.22` en giros.

### 7.5. Calibración Fina en Esquina con LiDAR 360°, Aterrizaje Controlado y Desarme de Motores

Al ingresar dentro de `RADIO_LLEGADA_META = 1.10 m` del `Punto B`, el piloto conmuta automáticamente a la **Fase 3 (`posicionamiento_esquina_aterrizaje_y_desarme`)**:
1. **Encaje láser en la esquina:** Alinea suavemente la proa al Este ($\psi_0$) y regula su posición usando lecturas directas del RPLIDAR 360° frente al muro Este (`DIST_META_MURO_ESTE = 3.10 m`) y al muro Sur (`DIST_META_MURO_SUR = 2.60 m`), corrigiendo cualquier pequeña deriva acumulada por el flujo óptico durante el viaje.
2. **Estabilización y descenso vertical suave:** Mantiene *hover* estacionario durante `1.8 s` sobre la coordenada calibrada y ejecuta una rampa de descenso vertical controlada a **`0.24 m/s`** hasta $15\text{ cm}$ del suelo.
3. **Toque de tierra y desarme verificado:** Cede el control final mediante `MAV_CMD_NAV_LAND` (`21`), aguarda la confirmación física de contacto en tierra (`MAV_LANDED_STATE_ON_GROUND` en `EXTENDED_SYS_STATE` y velocidad vertical nula) y envía `MAV_CMD_COMPONENT_ARM_DISARM` (`param1 = 0.0`), verificando por `HEARTBEAT` que **`armado == False`** antes de concluir la misión.

---

## 8. Guía de Ejecución en Linux (Ubuntu 24.04 + Contenedor `airsim22`)

### Opción A — Ejecución con un clic desde el Escritorio (Recomendada)
El proyecto dispone de **tres lanzadores ejecutables independientes** en el Escritorio de Ubuntu, cada uno desplegando automáticamente sus **3 consolas coordinadas**:
- **`Simulador Dron V4 (Gazebo)`** *(ícono verde y plateado)*: Exploración reactiva libre sobre el **Escenario 1 (`tunel_subterraneo.world`)**.
- **`Simulador Dron V4 (Gazebo) M2`** *(ícono dorado)*: Exploración reactiva libre sobre el **Escenario 2 (`subt_red_tuneles_m2.world`)**.
- **`Simulador Dron V4 Gazebo Waypoints`** *(ícono negro y plateado)*: **Misión autónoma `Punto A → Punto B` sin mapa previo (`Online A*`)** sobre `subt_red_tuneles_m2_waypoints.world` (con derrumbe en el túnel central), calibración en esquina, aterrizaje suave y desarme de motores.

Flujo en pantalla tras abrir cualquiera de los tres accesos directos:
1. **Consola 1:** Inicia automáticamente Gazebo Classic 11 con aceleración NVIDIA RTX 4060 y PX4 SITL. Espera el mensaje `Ready for takeoff!`.
2. **Consola 2:** Ya tiene pre-escrito el comando de vuelo (`./volar_autonomo.sh` en `M1`/`M2`, o `./volar_waypoints_m2.sh` en `Waypoints`); solo presiona **`[Enter]`** para despegar.
3. **Consola 3 (Visor 3D en Tiempo Real + MeshLab):** Presiona **`[Enter]`** al iniciar el vuelo para abrir la ventana interactiva **Open3D en tiempo real** (`visor_mapeo_tiempo_real.py --iniciar-captura`). Al finalizar la misión y cerrar el visor (`Q` o `Esc`), presiona nuevamente **`[Enter]`** para consolidar `mapa_global_perfecto.ply` y abrirlo en **MeshLab**.

### Opción B — Ejecución Manual por Terminal y Cambio de Modo de Luz

```bash
# Terminal 1: Simulador Gazebo + PX4 (elegir uno de los 3 escenarios)
cd ~/proyecto-airsim-datos
./start_gazebo_px4.sh             # Escenario 1 (M1)
# ./start_gazebo_px4_m2.sh        # Escenario 2 (M2 abierto)
# ./start_gazebo_px4_waypoints.sh # Escenario M2 Waypoints (con derrumbe en túnel central)

# Terminal 2: Piloto Autónomo (Exploración libre v3 o Misión A->B con A* online)
cd ~/proyecto-airsim-datos
./volar_autonomo.sh               # o ./volar_waypoints_m2.sh para ir a Punto B, aterrizar y desarmar

# Terminal 3: Visor 3D de descubrimiento en tiempo real + reconstrucción final para MeshLab
cd ~/proyecto-airsim-datos
python3 visor_mapeo_tiempo_real.py --iniciar-captura
# (Al cerrar la ventana 3D al final del vuelo):
python3 ensamblar_mapa.py && ~/MeshLab.AppImage mapa_global_perfecto.ply
```

Para conmutar cualquiera de los mundos entre **modo iluminado de observación** y **modo oscuro subterráneo total** (con foco LED del dron):

```bash
# Activar oscuridad total en Escenario 1 (M1):
cp ~/proyecto-airsim-datos/gazebo_cave_world/worlds/tunel_subterraneo.world.modo_oscuro \
   ~/proyecto-airsim-datos/gazebo_cave_world/worlds/tunel_subterraneo.world

# Activar oscuridad total en Escenario 2 (M2):
cp ~/proyecto-airsim-datos/subt_m2_models/subt_red_tuneles_m2.world.modo_oscuro \
   ~/proyecto-airsim-datos/subt_m2_models/subt_red_tuneles_m2.world

# Activar oscuridad total en Escenario M2 Waypoints:
cp ~/proyecto-airsim-datos/subt_m2_models/subt_red_tuneles_m2_waypoints.world.modo_oscuro \
   ~/proyecto-airsim-datos/subt_m2_models/subt_red_tuneles_m2_waypoints.world
```

---

## 9. Códigos Fuente y Archivos de Configuración Vigentes

### 9.1. `navegacion_autonoma_lidar.py` (Versión Final Reactiva v3)

```python
#!/usr/bin/env python3
"""
================================================================================
PROYECTO: NAVEGACIÓN Y EXPLORACIÓN AUTÓNOMA EN CAVERNAS SUBTERRÁNEAS
Plataforma: PX4 SITL + Gazebo Classic 11 + MAVLink OFFBOARD + RPLIDAR 360°
Archivo:   navegacion_autonoma_lidar.py

Navegación 100 % reactiva con LiDAR 360° (sin waypoints ni GPS): centrado entre
muros, anticipación progresiva de curvas, escudo perimetral 360° anti-roces y
memoria local de corto plazo frente a pérdidas puntuales de rayos en Gazebo.
================================================================================
"""

from collections import deque
import math
import re
import signal
import subprocess
import sys
import threading
import time

from pymavlink import mavutil

# --- Conexión ---
PUERTO_MAVLINK = 'udpin:0.0.0.0:14540'
TOPIC_LIDAR_GAZEBO = '/gazebo/default/iris_rplidar/rplidar/link/laser/scan'

# --- Vuelo (alta velocidad progresiva + control preciso sin roces) ---
ALTURA_VUELO_NED = -1.20              # 1,20 m sobre el suelo
VELOCIDAD_CRUCERO = 0.85              # m/s en tramo despejado y centrado
VELOCIDAD_MEDIA = 0.50                # m/s al aproximarse a zona de transición
VELOCIDAD_CURVA = 0.26                # m/s al trazar curvas cerradas
ACEL_MAX_LINEAL = 0.45                # m/s² aceleración progresiva (~2,6° de pitch)
ACEL_MAX_FRENADO = 0.85               # m/s² desaceleración ágil y controlada (< 5° de pitch)
TASA_GIRO_MAX = math.radians(38.0)    # rad/s rotación rápida ante bloqueo (~2,4 s por 90°)
TASA_GIRO_SUAVE = math.radians(24.0)  # rad/s perfilado continuo al anticipar curvas
ACEL_MAX_ANGULAR = math.radians(38.0) # rad/s² respuesta ágil de proa

# --- Centrado lateral y escudo perimetral 360° ---
K_CENTRADO = 0.42                     # (m/s) por metro de asimetría lateral
TOPE_CENTRADO_M = 3.50                # m: en cámaras anchas (>3,5 m a ambos lados) evita derivar de lado
VEL_LATERAL_MAX = 0.34                # m/s capacidad lateral para corregir diagonales
ACEL_MAX_LATERAL = 0.45               # m/s² respuesta lateral ágil
DIST_ESCUDO_PARED = 1.15              # m: burbuja perimetral 360° contra muros y pilares
DIST_CRITICA_PARED = 0.55             # m: radio interior de máxima repulsión del escudo
VEL_MAX_ESCUDO = 0.34                 # m/s empuje repulsivo máximo lejos del obstáculo

# --- LiDAR y memoria espacial de corto plazo ---
ALCANCE_MAX_LIDAR = 12.0              # m: alcance efectivo de trabajo para decisiones
RANGO_FINITO_MAX = 17.5               # m: menor al tope de 18 m del RPLIDAR = impacto real en roca
RANGO_MIN_VALIDO = 0.48               # m: descarta chasis y puntas de hélices (radio 0,384 m)
MEMORIA_OBSTACULOS_S = 4.0            # s: persistencia local ante rayos 'inf' perdidos por Gazebo
BARRIDOS_CONFIRMAR_BLOQUEO = 2        # barridos consecutivos para confirmar bloqueo
SEMIANCHO_PASILLO = 0.54              # m: medio ancho del dron (0,24 m) + margen de seguridad
DIST_OBSTACULO_FRONTAL = 1.55         # m: umbral de frenado y rotación segura
DIST_LIBERAR_GIRO = 2.25              # m: histéresis para soltar el sentido de rotación
DIST_ANTICIPACION_CURVA = 4.30        # m: distancia a la que empieza a perfilar y moderar velocidad
DIST_VELOCIDAD_PLENA = 7.50           # m: frente despejado para alcanzar VELOCIDAD_CRUCERO (0,85 m/s)
LIDAR_MAX_EDAD_S = 0.5                # s: barrido viejo -> hover
LIDAR_ATERRIZAR_S = 3.0               # s: sin LiDAR -> aterrizar
INCLINACION_MAX_DEG = 9.5             # grados máximos para considerar válido el plano láser

# --- Estado compartido ---
ejecutando = True
master = None

telemetria = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "roll": 0.0, "pitch": 0.0,
              "armado": False, "offboard": False, "pos_recibida": False}

lidar_lock = threading.Lock()
lidar = {"ranges_raw": None, "angle_min": None, "angle_step": None, "t": 0.0, "seq": 0}
memoria_lidar = deque(maxlen=40)
ultimo_seq_integrado = -1
bloqueo = {"t_ultimo_barrido": 0.0, "seguidos": 0}

target_actual = {"x": 0.0, "y": 0.0, "z": 0.0, "vx": 0.0, "vy": 0.0, "yaw": 0.0, "yaw_rate": 0.0}
vel_filtrada = 0.0
vel_lat_filtrada = 0.0
giro_filtrado = 0.0
sentido_giro = 0
sentido_curva = 0

PX4_MODO_OFFBOARD = 6


def normalizar_angulo(ang):
    while ang > math.pi:
        ang -= 2.0 * math.pi
    while ang < -math.pi:
        ang += 2.0 * math.pi
    return ang


def hilo_lector_lidar():
    global ejecutando
    print(f"[LIDAR] Conectando receptor a: {TOPIC_LIDAR_GAZEBO}")
    try:
        proceso = subprocess.Popen(["gz", "topic", "-e", TOPIC_LIDAR_GAZEBO],
                                   stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                   text=True, bufsize=1)
    except Exception as e:
        print(f"[LIDAR][ERROR] No se pudo ejecutar gz topic: {e}")
        return

    re_num = lambda campo: re.compile(r"^\s*" + campo + r":\s*(\S+)")
    re_min, re_step, re_count, re_range = (re_num("angle_min"), re_num("angle_step"),
                                           re_num("count"), re_num("ranges"))
    angle_min = angle_step = None
    count = 0
    buf = []

    while ejecutando and proceso.poll() is None:
        linea = proceso.stdout.readline()
        if not linea:
            break
        m = re_range.match(linea)
        if m:
            v = m.group(1).lower()
            if "inf" in v or "nan" in v:
                d_raw = float("inf")
            else:
                try:
                    d_raw = float(v)
                except ValueError:
                    d_raw = float("inf")
                if math.isnan(d_raw) or math.isinf(d_raw):
                    d_raw = float("inf")
            buf.append(d_raw)
            if count and len(buf) == count and angle_min is not None:
                with lidar_lock:
                    lidar["ranges_raw"] = list(buf)
                    lidar["angle_min"] = angle_min
                    lidar["angle_step"] = angle_step
                    lidar["t"] = time.time()
                    lidar["seq"] += 1
            continue
        m = re_min.match(linea)
        if m:
            angle_min = float(m.group(1))
            continue
        m = re_step.match(linea)
        if m:
            angle_step = float(m.group(1))
            continue
        m = re_count.match(linea)
        if m:
            count = int(float(m.group(1)))
            buf = []
    proceso.terminate()


def filtrar_impactos_validos(ranges_raw, a0, da):
    n = len(ranges_raw)
    if n == 0:
        return []
    finitos = [(RANGO_MIN_VALIDO <= d < RANGO_FINITO_MAX) for d in ranges_raw]
    validos = []
    for i, d in enumerate(ranges_raw):
        if not finitos[i]:
            continue
        tol = max(0.32, 0.22 * d)
        vecinos = 0
        for k in (-2, -1, 1, 2):
            j = (i + k) % n
            if finitos[j] and abs(ranges_raw[j] - d) <= tol:
                vecinos += 1
        if vecinos >= 2:
            ang = normalizar_angulo(a0 + i * da)
            validos.append((ang, d))
    return validos


def barrido_actual():
    global ultimo_seq_integrado

    with lidar_lock:
        r_raw = lidar["ranges_raw"]
        a0 = lidar["angle_min"]
        da = lidar["angle_step"]
        t_scan = lidar["t"]
        seq = lidar["seq"]

    if r_raw is None:
        return [], float("inf"), 0.0

    ahora = time.time()
    edad = ahora - t_scan
    if not da:
        da = 2.0 * math.pi / len(r_raw)

    impactos_frescos = filtrar_impactos_validos(r_raw, a0, da)

    x_act = telemetria["x"]
    y_act = telemetria["y"]
    yaw_act = telemetria["yaw"]
    inclinacion = math.degrees(max(abs(telemetria["roll"]), abs(telemetria["pitch"])))

    if seq != ultimo_seq_integrado:
        ultimo_seq_integrado = seq
        if telemetria["pos_recibida"] and inclinacion <= INCLINACION_MAX_DEG and impactos_frescos:
            pts_locales = []
            for ang, d in impactos_frescos:
                rumbo_ned = yaw_act - ang
                px = x_act + d * math.cos(rumbo_ned)
                py = y_act + d * math.sin(rumbo_ned)
                pts_locales.append((px, py))
            memoria_lidar.append((t_scan, pts_locales))

    while memoria_lidar and (t_scan - memoria_lidar[0][0]) > MEMORIA_OBSTACULOS_S:
        memoria_lidar.popleft()

    fresco_bin = [None] * 360
    for ang, d in impactos_frescos:
        b = int(round(math.degrees(ang) + 180.0)) % 360
        if fresco_bin[b] is None or d < fresco_bin[b]:
            fresco_bin[b] = d

    mem_bin = [None] * 360
    if telemetria["pos_recibida"]:
        for t_mem, pts_locales in memoria_lidar:
            if t_mem == t_scan:
                continue
            for px, py in pts_locales:
                dx = px - x_act
                dy = py - y_act
                d_now = math.hypot(dx, dy)
                if d_now < RANGO_MIN_VALIDO or d_now > ALCANCE_MAX_LIDAR:
                    continue
                ang_now = normalizar_angulo(yaw_act - math.atan2(dy, dx))
                b0 = int(round(math.degrees(ang_now) + 180.0)) % 360
                vecindad = (b0 - 1, b0, b0 + 1) if d_now < 4.5 else (b0,)
                for b in vecindad:
                    idx = b % 360
                    if mem_bin[idx] is None or d_now < mem_bin[idx]:
                        mem_bin[idx] = d_now

    puntos = []
    for b in range(360):
        ang = math.radians(b - 180.0)
        if fresco_bin[b] is not None:
            d_val = min(fresco_bin[b], ALCANCE_MAX_LIDAR)
        elif mem_bin[b] is not None:
            d_val = min(mem_bin[b], ALCANCE_MAX_LIDAR)
        else:
            d_val = ALCANCE_MAX_LIDAR
        puntos.append((ang, d_val))

    return puntos, edad, t_scan


def sector_min(puntos, desde_deg, hasta_deg):
    a, b = math.radians(desde_deg), math.radians(hasta_deg)
    vals = [d for ang, d in puntos if a <= ang <= b]
    return min(vals) if vals else ALCANCE_MAX_LIDAR


def sector_prom(puntos, desde_deg, hasta_deg):
    a, b = math.radians(desde_deg), math.radians(hasta_deg)
    vals = [d for ang, d in puntos if a <= ang <= b]
    return sum(vals) / len(vals) if vals else 0.0


def pasillo_efectivo(puntos, vx_cuerpo=0.0, vy_cuerpo=0.0):
    libre_proa = ALCANCE_MAX_LIDAR
    libre_vel = ALCANCE_MAX_LIDAR
    rapidez = math.hypot(vx_cuerpo, vy_cuerpo)
    usar_vel = (rapidez > 0.12 and vx_cuerpo > -0.05)
    if usar_vel:
        ux, uy = vx_cuerpo / rapidez, vy_cuerpo / rapidez

    for ang, d in puntos:
        x_frd = d * math.cos(ang)
        y_frd = -d * math.sin(ang)

        if x_frd > 0.0 and abs(y_frd) < SEMIANCHO_PASILLO:
            if x_frd < libre_proa:
                libre_proa = x_frd

        if usar_vel:
            avance_v = x_frd * ux + y_frd * uy
            lat_v = abs(-x_frd * uy + y_frd * ux)
            if avance_v > 0.0 and lat_v < SEMIANCHO_PASILLO:
                if avance_v < libre_vel:
                    libre_vel = avance_v

    diag_izq = sector_min(puntos, 22, 48)
    diag_der = sector_min(puntos, -48, -22)
    diag_min = min(diag_izq, diag_der)
    libre_diag = diag_min * 1.18 if diag_min < 2.10 else ALCANCE_MAX_LIDAR

    return min(libre_proa, libre_vel, libre_diag)


def escudo_perimetral_360(puntos):
    d_min_global = ALCANCE_MAX_LIDAR
    rx, ry = 0.0, 0.0
    rango_act = DIST_ESCUDO_PARED - DIST_CRITICA_PARED

    for centro_deg in range(-165, 180, 30):
        ds = sector_min(puntos, centro_deg - 15, centro_deg + 15)
        if ds < d_min_global:
            d_min_global = ds
        if ds < DIST_ESCUDO_PARED:
            penetracion = min(1.35, max(0.0, (DIST_ESCUDO_PARED - ds) / rango_act))
            fuerza = penetracion ** 1.25
            ang_rad = math.radians(centro_deg)
            rx += -math.cos(ang_rad) * fuerza
            ry += +math.sin(ang_rad) * fuerza

    mag = math.hypot(rx, ry)
    if mag > 1.0:
        rx /= mag
        ry /= mag

    return rx * VEL_MAX_ESCUDO, ry * VEL_MAX_ESCUDO, d_min_global


def hilo_control_offboard():
    type_mask = 480
    while ejecutando:
        try:
            master.mav.set_position_target_local_ned_send(
                0, master.target_system, master.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED, type_mask,
                target_actual["x"], target_actual["y"], target_actual["z"],
                target_actual["vx"], target_actual["vy"], 0,
                0, 0, 0, target_actual["yaw"], target_actual["yaw_rate"])
            while True:
                msg = master.recv_match(blocking=False)
                if not msg:
                    break
                if msg.get_srcSystem() != master.target_system:
                    continue
                t = msg.get_type()
                if t == 'LOCAL_POSITION_NED':
                    telemetria.update(x=msg.x, y=msg.y, z=msg.z, pos_recibida=True)
                elif t == 'ATTITUDE':
                    telemetria.update(yaw=msg.yaw, roll=msg.roll, pitch=msg.pitch)
                elif t == 'HEARTBEAT' and msg.get_srcComponent() == master.target_component:
                    telemetria["armado"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    telemetria["offboard"] = ((msg.custom_mode >> 16) & 0xFF) == PX4_MODO_OFFBOARD
        except Exception as e:
            print(f"[CONTROL][WARN] {e}")
        time.sleep(0.05)


def calcular_navegacion(puntos, t_barrido=None):
    global sentido_giro, sentido_curva

    frente = pasillo_efectivo(puntos, vel_filtrada, vel_lat_filtrada)
    esc_vx, esc_vy, d_min_360 = escudo_perimetral_360(puntos)

    if t_barrido is None or t_barrido != bloqueo["t_ultimo_barrido"]:
        bloqueo["t_ultimo_barrido"] = t_barrido
        bloqueo["seguidos"] = bloqueo["seguidos"] + 1 if frente < DIST_OBSTACULO_FRONTAL else 0
    bloqueo_confirmado = (bloqueo["seguidos"] >= BARRIDOS_CONFIRMAR_BLOQUEO
                          or (t_barrido is None and frente < DIST_OBSTACULO_FRONTAL))

    dist_izq = sector_min(puntos, 55, 120)
    dist_der = sector_min(puntos, -120, -55)
    apertura_izq = sector_prom(puntos, 15, 85)
    apertura_der = sector_prom(puntos, -85, -15)

    izq_c = min(dist_izq, TOPE_CENTRADO_M)
    der_c = min(dist_der, TOPE_CENTRADO_M)
    vel_lat_centrado = K_CENTRADO * (der_c - izq_c) / 2.0
    vel_lat = max(-VEL_LATERAL_MAX, min(VEL_LATERAL_MAX, vel_lat_centrado + esc_vy))

    if sentido_giro and frente > DIST_LIBERAR_GIRO:
        sentido_giro = 0
    if sentido_curva and frente > DIST_ANTICIPACION_CURVA + 0.40:
        sentido_curva = 0

    def elegir_sentido_bloqueo():
        global sentido_giro
        if sentido_giro == 0:
            if sentido_curva != 0:
                sentido_giro = sentido_curva
            else:
                sentido_giro = -1 if apertura_izq >= apertura_der else +1
        return sentido_giro

    def elegir_sentido_curva():
        global sentido_curva
        dif = apertura_izq - apertura_der
        if sentido_curva == 0 or abs(dif) > 1.20:
            sentido_curva = -1 if dif >= 0.0 else +1
        return sentido_curva

    factor_estrechez = max(0.38, min(1.0, (d_min_360 - 0.70) / 0.85))

    freno = False
    if bloqueo_confirmado or sentido_giro:
        s = elegir_sentido_bloqueo()
        vel = min(0.0, esc_vx)
        vel_lat = max(-VEL_LATERAL_MAX, min(VEL_LATERAL_MAX, esc_vy))
        giro = s * TASA_GIRO_MAX
        freno = True
        estado = f"BLOQUEO ({frente:.1f} m) -> ROTANDO A {'IZQ' if s < 0 else 'DER'}"
    elif frente < DIST_OBSTACULO_FRONTAL:
        vel = max(0.0, min(vel_filtrada, VELOCIDAD_CURVA) + min(0.0, esc_vx))
        giro = 0.0
        estado = f"CONFIRMANDO FRENO ({frente:.1f} m)"
    elif frente < DIST_ANTICIPACION_CURVA:
        s = elegir_sentido_curva()
        progreso = (DIST_ANTICIPACION_CURVA - frente) / (DIST_ANTICIPACION_CURVA - DIST_OBSTACULO_FRONTAL)
        progreso = max(0.0, min(1.0, progreso))
        vel_objetivo = VELOCIDAD_MEDIA - progreso * (VELOCIDAD_MEDIA - VELOCIDAD_CURVA)
        vel = max(0.10, vel_objetivo * factor_estrechez + min(0.0, esc_vx))
        giro = s * (TASA_GIRO_SUAVE + progreso * (TASA_GIRO_MAX * 0.85 - TASA_GIRO_SUAVE))
        estado = f"CURVA ({frente:.1f} m) -> PERFILANDO {'IZQ' if s < 0 else 'DER'}"
    else:
        tramo = (frente - DIST_ANTICIPACION_CURVA) / (DIST_VELOCIDAD_PLENA - DIST_ANTICIPACION_CURVA)
        tramo = max(0.0, min(1.0, tramo))
        vel_objetivo = VELOCIDAD_MEDIA + tramo * (VELOCIDAD_CRUCERO - VELOCIDAD_MEDIA)
        vel = max(0.15, vel_objetivo * factor_estrechez + min(0.0, esc_vx))
        asim_apertura = max(-1.0, min(1.0, (apertura_der - apertura_izq) / 8.0))
        giro = asim_apertura * math.radians(8.0) if abs(apertura_der - apertura_izq) > 1.2 else 0.0
        if d_min_360 < DIST_ESCUDO_PARED:
            estado = f"ESCUDO PARED ({d_min_360:.2f} m) -> CORRIGIENDO"
        elif abs(vel_lat) < 0.02:
            estado = "CRUCERO CENTRADO"
        else:
            estado = f"CRUCERO -> CENTRANDO {'DER' if vel_lat > 0 else 'IZQ'}"

    return {"vel": vel, "vel_lat": vel_lat, "giro": giro, "frente": frente,
            "izq": dist_izq, "der": dist_der, "d_min": d_min_360,
            "estado": estado, "freno": freno}


def rampa(actual, meta, max_tasa, dt):
    paso = max_tasa * dt
    return actual + max(-paso, min(paso, meta - actual))


def esperar(condicion, timeout_s):
    t0 = time.time()
    while ejecutando and time.time() - t0 < timeout_s:
        if condicion():
            return True
        time.sleep(0.1)
    return condicion()


def despegue_autonomo():
    print("\n[VUELO] Esperando posición local de PX4...")
    if not esperar(lambda: telemetria["pos_recibida"], 10):
        sys.exit("[VUELO][ERROR] PX4 no entrega LOCAL_POSITION_NED. No se despega.")

    target_actual.update(x=telemetria["x"], y=telemetria["y"], z=telemetria["z"],
                         vx=0.0, vy=0.0, yaw=telemetria["yaw"], yaw_rate=0.0)
    print("[VUELO] Enviando setpoints iniciales (1,5 s)...")
    time.sleep(1.5)

    print("[VUELO] Pidiendo modo OFFBOARD...")
    for _ in range(10):
        master.mav.command_long_send(master.target_system, master.target_component,
                                     mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                                     mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                     PX4_MODO_OFFBOARD, 0, 0, 0, 0, 0)
        if esperar(lambda: telemetria["offboard"], 0.5):
            break
    if not telemetria["offboard"]:
        sys.exit("[VUELO][ERROR] PX4 no aceptó OFFBOARD. Revise la consola de PX4. No se despega.")

    print("[VUELO] OFFBOARD activo. Armando motores...")
    for _ in range(10):
        master.mav.command_long_send(master.target_system, master.target_component,
                                     mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                     1, 0, 0, 0, 0, 0, 0)
        if esperar(lambda: telemetria["armado"], 0.5):
            break
    if not telemetria["armado"]:
        sys.exit("[VUELO][ERROR] PX4 rechazó el armado (ver 'commander status' en PX4).")

    print(f"[VUELO] Armado. Ascendiendo a {abs(ALTURA_VUELO_NED):.2f} m...")
    while ejecutando and target_actual["z"] > ALTURA_VUELO_NED:
        target_actual["z"] = max(ALTURA_VUELO_NED, target_actual["z"] - 0.025)
        time.sleep(0.05)
    esperar(lambda: abs(telemetria["z"] - ALTURA_VUELO_NED) <= 0.15, 4)
    print(f"[VUELO] Altura {abs(telemetria['z']):.2f} m. Iniciando exploración reactiva de alta precisión.\n")


def aterrizar(motivo):
    global ejecutando
    print(f"\n[VUELO] {motivo} -> ATERRIZANDO")
    master.mav.command_long_send(master.target_system, master.target_component,
                                 mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)
    ejecutando = False


def bucle_navegacion_autonoma():
    global vel_filtrada, vel_lat_filtrada, giro_filtrado
    dt = 0.05
    ultimo_log = 0.0
    nav = None
    freno_previo = False

    while ejecutando:
        if not telemetria["offboard"]:
            print("\n[VUELO] PX4 salió de OFFBOARD: se deja el mando al piloto / failsafe.")
            return

        puntos, edad, t_barrido = barrido_actual()
        inclinacion = math.degrees(max(abs(telemetria["roll"]), abs(telemetria["pitch"])))

        if edad > LIDAR_ATERRIZAR_S:
            aterrizar(f"Sin datos del LiDAR por {edad:.1f} s")
            return
        if edad > LIDAR_MAX_EDAD_S or inclinacion > INCLINACION_MAX_DEG:
            meta_v, meta_lat, meta_g = 0.0, 0.0, 0.0
            estado = (f"LIDAR SIN DATOS ({edad:.1f} s) -> HOVER" if edad > LIDAR_MAX_EDAD_S
                      else f"INCLINADO {inclinacion:.0f}° -> ESPERANDO NIVELAR")
        else:
            nav = calcular_navegacion(puntos, t_barrido)
            meta_v, meta_lat, meta_g, estado = nav["vel"], nav["vel_lat"], nav["giro"], nav["estado"]
            if nav["freno"]:
                if vel_filtrada > 0.0:
                    vel_filtrada = 0.0
                if not freno_previo:
                    vel_lat_filtrada = meta_lat
                    target_actual["x"], target_actual["y"] = telemetria["x"], telemetria["y"]
            freno_previo = nav["freno"]

        tasa_lin = ACEL_MAX_FRENADO if meta_v < vel_filtrada else ACEL_MAX_LINEAL
        vel_filtrada = rampa(vel_filtrada, meta_v, tasa_lin, dt)
        vel_lat_filtrada = rampa(vel_lat_filtrada, meta_lat, ACEL_MAX_LATERAL, dt)
        giro_filtrado = rampa(giro_filtrado, meta_g, ACEL_MAX_ANGULAR, dt)

        yaw = normalizar_angulo(target_actual["yaw"] + giro_filtrado * dt)
        vx_ned = vel_filtrada * math.cos(yaw) - vel_lat_filtrada * math.sin(yaw)
        vy_ned = vel_filtrada * math.sin(yaw) + vel_lat_filtrada * math.cos(yaw)

        nx = target_actual["x"] + vx_ned * dt
        ny = target_actual["y"] + vy_ned * dt
        dx = nx - telemetria["x"]
        dy = ny - telemetria["y"]
        dist_err = math.hypot(dx, dy)
        if dist_err > 0.45:
            escala = 0.45 / dist_err
            nx = telemetria["x"] + dx * escala
            ny = telemetria["y"] + dy * escala

        target_actual.update(x=nx, y=ny, z=ALTURA_VUELO_NED,
                             vx=vx_ned, vy=vy_ned, yaw=yaw, yaw_rate=giro_filtrado)

        ahora = time.time()
        if ahora - ultimo_log >= 0.35:
            extra = (f"| Frente: {nav['frente']:4.1f} m | Izq: {nav['izq']:4.1f} m | Der: {nav['der']:4.1f} m"
                     if nav else "")
            print(f"[CEREBRO] {estado:<42} {extra} | Vel: {vel_filtrada:+.2f} | Lat: {vel_lat_filtrada:+.2f} m/s")
            ultimo_log = ahora
        time.sleep(dt)


def abortar_mision(sig, frame):
    if master is not None and telemetria["armado"]:
        aterrizar("Ctrl+C recibido")
        time.sleep(1.0)
    sys.exit(0)


def main():
    global master
    signal.signal(signal.SIGINT, abortar_mision)

    print(f"[MAVLINK] Conectando con PX4 SITL en {PUERTO_MAVLINK}...")
    master = mavutil.mavlink_connection(PUERTO_MAVLINK, source_system=254)
    hb = master.recv_match(type='HEARTBEAT', blocking=True, timeout=30,
                           condition='HEARTBEAT.autopilot != %d' % mavutil.mavlink.MAV_AUTOPILOT_INVALID)
    if hb is None:
        sys.exit("[MAVLINK][ERROR] No llegó el heartbeat de PX4 en 30 s.")
    master.target_system, master.target_component = hb.get_srcSystem(), hb.get_srcComponent()
    print(f"[MAVLINK] Conectado a PX4 (sistema {master.target_system}, componente {master.target_component})")

    threading.Thread(target=hilo_lector_lidar, daemon=True).start()
    print("[LIDAR] Esperando barridos de Gazebo...")
    t0 = time.time()
    while barrido_actual()[1] > LIDAR_MAX_EDAD_S:
        if time.time() - t0 > 10:
            sys.exit("[LIDAR][ERROR] No llegan barridos del LiDAR. No se despega.")
        time.sleep(0.2)
    with lidar_lock:
        print(f"[LIDAR] OK: {len(lidar['ranges_raw'])} rayos, angle_min = {math.degrees(lidar['angle_min']):.1f}°")
    print(f"[LIDAR] Filtro anti-hélices >= {RANGO_MIN_VALIDO:.2f} m + memoria local {MEMORIA_OBSTACULOS_S:.1f} s activa.")

    threading.Thread(target=hilo_control_offboard, daemon=True).start()
    despegue_autonomo()
    bucle_navegacion_autonoma()
    while ejecutando:
        time.sleep(1.0)


if __name__ == "__main__":
    main()
```

---

### 9.2. `start_gazebo_px4.sh` y `volar_autonomo.sh`

**`start_gazebo_px4.sh`** *(limpieza automática de puertos, ingreso a `airsim22` y aceleración NVIDIA RTX 4060)*:
```bash
#!/bin/bash
if [ -z "$CONTAINER_ID" ] && command -v distrobox >/dev/null 2>&1; then
    echo "[SYSTEM] Entrando al contenedor Ubuntu 22.04 (airsim22) para iniciar Gazebo Classic + PX4..."
    exec distrobox enter airsim22 -- bash "$0" "$@"
fi

export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v "venv" | tr '\n' ':' | sed 's/:$//')
unset VIRTUAL_ENV

echo "[SYSTEM] Iniciando Gazebo y PX4 SITL con LiDAR..."

# Limpiar cualquier proceso previo de Gazebo o PX4 para evitar bloqueo del puerto 11345
pkill -9 -x px4 2>/dev/null || true
pkill -9 -x gzserver 2>/dev/null || true
pkill -9 -x gzclient 2>/dev/null || true
pkill -9 -x gz 2>/dev/null || true
sleep 0.5

unset ROS_VERSION
unset ROS_DISTRO
unset AMENT_PREFIX_PATH
export CMAKE_PREFIX_PATH=""

export LC_ALL=C
export LANG=C
export PX4_SIM_HOSTNAME=127.0.0.1
export GAZEBO_IP=127.0.0.1
export PX4_LOCKSTEP=0

if [ -z "$DISPLAY" ]; then
    export DISPLAY=:0
fi

export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export __VK_LAYER_NV_optimus=NVIDIA_only

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="${SCRIPT_DIR}"
CUSTOM_MODELS_DIR="${PROJECT_DIR}/custom_models"
CAVE_MODELS_DIR="${PROJECT_DIR}/gazebo_cave_world/worlds/models"
CAVE_WORLD="${PROJECT_DIR}/gazebo_cave_world/worlds/tunel_subterraneo.world"

PX4_DIR="${HOME}/PX4-Autopilot"
cd "${PX4_DIR}" || exit 1

export GAZEBO_MODEL_PATH="${CUSTOM_MODELS_DIR}:${CAVE_MODELS_DIR}:${GAZEBO_MODEL_PATH}"
export PX4_SIMULATOR_TIMEOUT=300
export PX4_SITL_WORLD="${CAVE_WORLD}"

export PX4_SITL_X=0.0
export PX4_SITL_Y=0.0
export PX4_SITL_Z=0.15
export PX4_SITL_PSI=0.0

make px4_sitl gazebo-classic_iris_rplidar
```

**`volar_autonomo.sh`** *(ejecución con registro automático de consola y extracción de `.ulg`)*:
```bash
#!/bin/bash
if [ -z "$CONTAINER_ID" ] && command -v distrobox >/dev/null 2>&1; then
    echo "[SISTEMA] Entrando al contenedor Ubuntu 22.04 (airsim22) para conectar con Gazebo (gz topic)..."
    exec distrobox enter airsim22 -- bash "$0" "$@"
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

mkdir -p "${SCRIPT_DIR}/logs_vuelo"
FECHA_LOG="$(date +%Y%m%d_%H%M%S)"
ARCHIVO_LOG="${SCRIPT_DIR}/logs_vuelo/log_consola_lidar_${FECHA_LOG}.txt"

if [ -n "$CONTAINER_ID" ]; then
    export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v "venv" | tr '\n' ':' | sed 's/:$//')
    unset VIRTUAL_ENV
    /usr/bin/python3 -u navegacion_autonoma_lidar.py "$@" 2>&1 | tee "${ARCHIVO_LOG}"
else
    python3 -u navegacion_autonoma_lidar.py "$@" 2>&1 | tee "${ARCHIVO_LOG}"
fi

ULTIMO_ULG=$(ls -t "${HOME}"/PX4-Autopilot/build/px4_sitl_default/rootfs/log/*/*.ulg 2>/dev/null | head -n 1)
if [ -n "$ULTIMO_ULG" ]; then
    DESTINO_ULG="${SCRIPT_DIR}/logs_vuelo/$(basename "$ULTIMO_ULG")"
    cp -p "$ULTIMO_ULG" "$DESTINO_ULG"
    python3 "${SCRIPT_DIR}/ver_log_vuelo.py" "$DESTINO_ULG" --no-open 2>/dev/null || true
fi
```

---

### 9.3. `etapa2_sin_gps.params` y `cargar_params_px4.py`

**`etapa2_sin_gps.params`**:
```text
# Parámetros PX4 v1.14.3 — Etapa 2: Navegación 100 % sin GPS (Flujo Óptico + LiDAR 1D de Suelo + RPLIDAR)
# Nota: EKF2_HGT_REF requiere reiniciar el autopiloto después de cargar estos parámetros.
#
# Vehicle-Id Component-Id Name Value Type
1	1	EKF2_OF_CTRL	1	6
1	1	EKF2_RNG_CTRL	2	6
1	1	EKF2_HGT_REF	2	6
1	1	MPC_XY_P	0.5	9
1	1	EKF2_OF_POS_X	-0.119	9
1	1	EKF2_OF_POS_Y	-0.050	9
1	1	EKF2_OF_POS_Z	0.012	9
1	1	EKF2_RNG_POS_X	-0.119	9
1	1	EKF2_RNG_POS_Y	0.000	9
1	1	EKF2_RNG_POS_Z	0.012	9
1	1	EKF2_GPS_CTRL	0	6
1	1	COM_ARM_WO_GPS	1	6
```

**`cargar_params_px4.py`**:
```python
#!/usr/bin/env python3
import os, shutil, struct, sys, time

if not os.environ.get("CONTAINER_ID") and not os.path.exists("/run/.containerenv"):
    if shutil.which("distrobox"):
        os.execvp("distrobox", ["distrobox", "enter", "airsim22", "--", "/usr/bin/python3", "-u", os.path.abspath(__file__)] + sys.argv[1:])

from pymavlink import mavutil

def main():
    if len(sys.argv) < 2:
        sys.exit("Uso: python3 cargar_params_px4.py <archivo.params>")
    m = mavutil.mavlink_connection("udpin:0.0.0.0:14540", source_system=253)
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=20, condition="HEARTBEAT.autopilot != 8")
    if hb is None:
        sys.exit("[ERROR] No se recibió heartbeat de PX4 en 14540.")
    m.target_system, m.target_component = hb.get_srcSystem(), hb.get_srcComponent()

    for ln in open(sys.argv[1], "r", encoding="utf-8"):
        ln = ln.strip()
        if not ln or ln.startswith("#"):
            continue
        parts = ln.split("\t") if "\t" in ln else ln.split()
        _, _, name, val_s, ptype_s = parts[:5]
        ptype = int(ptype_s)
        if ptype == 6:
            fval = struct.unpack("<f", struct.pack("<i", int(val_s)))[0]
            mtype = mavutil.mavlink.MAV_PARAM_TYPE_INT32
        else:
            fval = float(val_s)
            mtype = mavutil.mavlink.MAV_PARAM_TYPE_REAL32

        for _ in range(8):
            m.mav.param_set_send(m.target_system, m.target_component, name.encode("utf-8"), fval, mtype)
            ack = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1.0)
            if ack and ack.param_id.strip("\x00") == name:
                got = struct.unpack("<i", struct.pack("<f", ack.param_value))[0] if ptype == 6 else round(ack.param_value, 4)
                print(f"  [PARAM OK] {name:16s} = {got}")
                break

if __name__ == "__main__":
    main()
```

---

### 9.4. Modelo de Flujo Óptico + LED (`flow_cam/model.sdf`)

```xml
<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="camera">
    <link name="link">
      <visual name="visual">
        <geometry><box><size>0.02 0.05 0.05</size></box></geometry>
      </visual>
      <sensor name="PX4Flow" type="camera">
        <always_on>true</always_on>
        <update_rate>100.0</update_rate>
        <visualize>true</visualize>
        <topic>/px4flow</topic>
        <camera>
          <horizontal_fov>0.73</horizontal_fov>
          <image><width>64</width><height>64</height><format>L8</format></image>
          <clip><near>0.02</near><far>100</far></clip>
        </camera>
        <plugin name="opticalflow_plugin" filename="libgazebo_opticalflow_plugin.so">
          <robotNamespace></robotNamespace>
          <outputRate>20</outputRate>
          <hasGyro>false</hasGyro>
        </plugin>
      </sensor>
      <light name="led_flujo" type="spot">
        <pose>0 0 0 0 0 0</pose>
        <diffuse>1.0 0.98 0.92 1</diffuse>
        <specular>0.2 0.2 0.2 1</specular>
        <direction>1 0 0</direction>
        <attenuation><range>6.0</range><constant>0.2</constant><linear>0.10</linear><quadratic>0.03</quadratic></attenuation>
        <spot><inner_angle>0.80</inner_angle><outer_angle>1.35</outer_angle><falloff>0.8</falloff></spot>
        <cast_shadows>false</cast_shadows>
      </light>
    </link>
  </model>
</sdf>
```

---

### 9.5. `scripts/apply_px4_patches.py`

```python
#!/usr/bin/env python3
import os, re

def patch_file(filepath, search_str, replace_str):
    if not os.path.exists(filepath):
        return
    with open(filepath, 'r', encoding='utf-8') as f:
        content = f.read()
    if replace_str not in content and search_str in content:
        with open(filepath, 'w', encoding='utf-8') as f:
            f.write(content.replace(search_str, replace_str))

def patch_regex(filepath, pattern, replacement):
    if not os.path.exists(filepath):
        return
    with open(filepath, 'r', encoding='utf-8') as f:
        content = f.read()
    if re.search(pattern, content):
        with open(filepath, 'w', encoding='utf-8') as f:
            f.write(re.sub(pattern, replacement, content))

def main():
    px4_dir = os.environ.get("PX4_DIR", os.path.expanduser("~/PX4-Autopilot"))
    patch_file(
        os.path.join(px4_dir, "Tools/simulation/gazebo-classic/sitl_run.sh"),
        "-x ${PX4_SITL_X:-1.01} -y ${PX4_SITL_Y:-0.98} -z ${PX4_SITL_Z:-0.83}",
        "-x ${PX4_SITL_X:-1.01} -y ${PX4_SITL_Y:-0.98} -z ${PX4_SITL_Z:-0.83} -Y ${PX4_SITL_PSI:-3.14159}"
    )
    patch_regex(
        os.path.join(px4_dir, "src/modules/simulation/simulator_mavlink/SimulatorMavlink.cpp"),
        r'(?<!//)PX4_ERR\("poll timeout %d, %d", pret, errno\);',
        r'//PX4_ERR("poll timeout %d, %d", pret, errno);'
    )

if __name__ == "__main__":
    main()
```

---

### 9.6. Planificador Online `A*`, Aterrizaje y Desarme (`navegacion_waypoints_m2.py`)

Extracto central de las clases y fases críticas de `navegacion_waypoints_m2.py` (mapa de ocupación inicialmente 100 % en blanco, búsqueda `A*` octil con inflado *C-Space*, histéresis en retornos de `180°`, encaje láser en esquina, descenso vertical controlado y verificación de desarme):

```python
# --- Único dato de misión entregado al dron (cero puntos intermedios, cero mapa previo) ---
PUNTO_B_META = (68.8, -22.5)          # (X_gz, Y_gz) en metros relativos al Punto A (0.0, 0.0)
RADIO_LLEGADA_META = 1.10             # m: paso automático a calibración fina de esquina y aterrizaje

# --- Grilla de Ocupación Online (en blanco al iniciar) y Planificador A* ---
RES_GRILLA = 0.50                     # m por celda (240 x 180 celdas -> 120 x 90 m)
UMBRAL_EVIDENCIA_MURO = 2             # impactos acumulados para confirmar roca sólida
TOPE_EVIDENCIA_MURO = 30              # saturación de confianza de muro sólido
RADIO_INFLADO_M = 1.05                # m: zona prohibida dura alrededor de paredes y pilares
RADIO_COSTO_SUAVE_M = 2.10            # m: penalización gradual para centrar rutas en túneles
LOOKAHEAD_PURSUIT_M = 2.20            # m: punto guía sobre la curva A* activa
DIST_FRENO_FRONTAL = 0.85             # m: guarda reactiva de emergencia

class MapaOcupacionOnline:
    """Grilla 2D inicialmente 100 % desconocida, alimentada en vivo por el RPLIDAR 360°."""

    def __init__(self):
        self.evidencia = bytearray(NX * NY)
        self.bloqueado = bytearray(NX * NY)
        self.costo_extra = [0.0] * (NX * NY)
        self.celdas_muro_activas = 0

        r_celdas = int(math.ceil(RADIO_COSTO_SUAVE_M / RES_GRILLA))
        self.offsets_inflado = []
        self.offsets_costo = []
        for dy in range(-r_celdas, r_celdas + 1):
            for dx in range(-r_celdas, r_celdas + 1):
                dist = math.hypot(dx * RES_GRILLA, dy * RES_GRILLA)
                if dist <= RADIO_INFLADO_M:
                    self.offsets_inflado.append((dx, dy))
                elif dist <= RADIO_COSTO_SUAVE_M:
                    penal = 2.6 * ((RADIO_COSTO_SUAVE_M - dist) / (RADIO_COSTO_SUAVE_M - RADIO_INFLADO_M)) ** 1.5
                    self.offsets_costo.append((dx, dy, penal))

    def integrar_barrido(self, dron_xg, dron_yg, yaw_local_gz, impactos_finitos):
        celdas_limpiadas = []
        for ang, d in impactos_finitos:
            ang_mundo = yaw_local_gz + ang
            ux, uy = math.cos(ang_mundo), math.sin(ang_mundo)

            # 1) Tallar espacio libre cercano sin erosionar paredes lejanas con rayos rasantes
            paso = RES_GRILLA * 0.85
            dist_libre = min(d - 0.95, 3.2)
            s = 0.60
            while s < dist_libre:
                ix, iy = self.mundo_a_celda(dron_xg + ux * s, dron_yg + uy * s)
                idx = iy * NX + ix
                if self.evidencia[idx] > 0:
                    ant = self.evidencia[idx]
                    self.evidencia[idx] = max(0, ant - 1)
                    if ant >= UMBRAL_EVIDENCIA_MURO and self.evidencia[idx] < UMBRAL_EVIDENCIA_MURO:
                        self.celdas_muro_activas = max(0, self.celdas_muro_activas - 1)
                        celdas_limpiadas.append((ix, iy))
                s += paso

            # 2) Registrar impacto en muralla o pilar
            hx, hy = dron_xg + ux * d, dron_yg + uy * d
            if X_MIN_G < hx < X_MAX_G and Y_MIN_G < hy < Y_MAX_G:
                ix, iy = self.mundo_a_celda(hx, hy)
                idx = iy * NX + ix
                ant = self.evidencia[idx]
                if ant < TOPE_EVIDENCIA_MURO:
                    self.evidencia[idx] = min(TOPE_EVIDENCIA_MURO, ant + 2)
                    if ant < UMBRAL_EVIDENCIA_MURO <= self.evidencia[idx]:
                        self.celdas_muro_activas += 1
                        self._propagar_obstaculo(ix, iy)

        for cx, cy in celdas_limpiadas[:8]:
            self._reconstruir_inflado_local(cx, cy)

    def planificar_astar(self, inicio_xy, meta_xy):
        """Planificador A* octil de 8 direcciones sobre el mapa descubierto hasta el instante actual."""
        sx, sy = self._celda_libre_cercana(*self.mundo_a_celda(*inicio_xy), max_r=6)
        gx, gy = self._celda_libre_cercana(*self.mundo_a_celda(*meta_xy), max_r=9)
        inicio_idx, meta_idx = sy * NX + sx, gy * NX + gx
        if inicio_idx == meta_idx:
            return [meta_xy]

        g_score = [1e12] * (NX * NY)
        padre = [-1] * (NX * NY)
        cerrado = bytearray(NX * NY)
        g_score[inicio_idx] = 0.0
        dx0, dy0 = abs(gx - sx), abs(gy - sy)
        abiertos = [((dx0 + dy0) + (1.41421356 - 2.0) * min(dx0, dy0), inicio_idx)]
        vecinos = (
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.41421356), (1, -1, 1.41421356), (-1, 1, 1.41421356), (-1, -1, 1.41421356),
        )

        encontrado = False
        while abiertos:
            _, actual = heapq.heappop(abiertos)
            if cerrado[actual]:
                continue
            if actual == meta_idx:
                encontrado = True
                break
            cerrado[actual] = 1
            cy, cx = divmod(actual, NX)
            for dx, dy, paso_base in vecinos:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < NX and 0 <= ny < NY):
                    continue
                nidx = ny * NX + nx
                if cerrado[nidx] or self.bloqueado[nidx]:
                    continue
                if dx != 0 and dy != 0 and (self.bloqueado[cy * NX + nx] or self.bloqueado[ny * NX + cx]):
                    continue
                tent_g = g_score[actual] + paso_base * (1.0 + self.costo_extra[nidx])
                if tent_g < g_score[nidx]:
                    g_score[nidx] = tent_g
                    padre[nidx] = actual
                    ddx, ddy = abs(gx - nx), abs(gy - ny)
                    h = (ddx + ddy) + (1.41421356 - 2.0) * min(ddx, ddy)
                    heapq.heappush(abiertos, (tent_g + h, nidx))

        if not encontrado:
            return []
        celdas, cur = [], meta_idx
        while cur != -1:
            iy, ix = divmod(cur, NX)
            celdas.append(self.celda_a_mundo(ix, iy))
            cur = padre[cur]
        celdas.reverse()
        celdas[-1] = meta_xy
        return self._suavizar_ruta(celdas)
```

Secuencia final de calibración láser en esquina, aterrizaje vertical controlado y desarme de motores (`Fase 3`):

```python
def posicionamiento_esquina_aterrizaje_y_desarme():
    global enviar_setpoints_offboard, ejecutando
    dt = 0.05
    yaw_este = origen_spawn["yaw0"]

    # 1) Calibración fina con RPLIDAR 360° respecto al muro Este (3,10 m) y muro Sur (2,60 m)
    t0, estables = time.time(), 0
    while ejecutando and (time.time() - t0 < 8.0):
        _, puntos, edad, _ = obtener_barrido_filtrado()
        err_yaw = normalizar_angulo(yaw_este - target_actual["yaw"])
        giro = max(-math.radians(28.0), min(math.radians(28.0), 1.6 * err_yaw))
        yaw_sp = normalizar_angulo(target_actual["yaw"] + giro * dt)

        vx_f = vy_f = 0.0
        if edad <= LIDAR_MAX_EDAD_S and abs(normalizar_angulo(yaw_este - telemetria["yaw"])) < math.radians(15.0):
            d_este = sector_min(puntos, -12, 12)
            d_sur = sector_min(puntos, -102, -78)
            if d_este < 8.0:
                vx_f = max(-0.22, min(0.22, 0.45 * (d_este - DIST_META_MURO_ESTE)))
            if d_sur < 8.0:
                vy_f = max(-0.22, min(0.22, 0.45 * (d_sur - DIST_META_MURO_SUR)))
            if abs(d_este - DIST_META_MURO_ESTE) < 0.25 and abs(d_sur - DIST_META_MURO_SUR) < 0.25:
                estables += 1
                if estables >= 15:
                    break

        vn = vx_f * math.cos(yaw_sp) - vy_f * math.sin(yaw_sp)
        ve = vx_f * math.sin(yaw_sp) + vy_f * math.cos(yaw_sp)
        target_actual.update(x=telemetria["x"] + vn * 0.4, y=telemetria["y"] + ve * 0.4,
                             z=ALTURA_VUELO_NED, vx=vn, vy=ve, yaw=yaw_sp, yaw_rate=giro)
        time.sleep(dt)

    # 2) Hover estacionario (1,8 s) y rampa de descenso vertical controlado (0,24 m/s)
    x_fijo, y_fijo = telemetria["x"], telemetria["y"]
    target_actual.update(x=x_fijo, y=y_fijo, z=ALTURA_VUELO_NED, vx=0.0, vy=0.0, yaw=yaw_este, yaw_rate=0.0)
    time.sleep(1.8)
    while ejecutando and target_actual["z"] < -0.16:
        target_actual["z"] = min(-0.15, target_actual["z"] + VELOCIDAD_DESCENSO * dt)
        if telemetria["landed_state"] == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND:
            break
        time.sleep(dt)

    # 3) Toque de suelo suave (MAV_CMD_NAV_LAND) y orden verificada de DESARME (armado == False)
    enviar_setpoints_offboard = False
    master.mav.command_long_send(master.target_system, master.target_component,
                                 mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)
    esperar(lambda: telemetria["landed_state"] == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, 10.0)

    if telemetria["armado"]:
        for intento in range(10):
            magic = 21196.0 if (intento >= 6 and telemetria["z"] > -0.15) else 0.0
            master.mav.command_long_send(master.target_system, master.target_component,
                                         mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                         0.0, magic, 0, 0, 0, 0, 0)
            if esperar(lambda: not telemetria["armado"], 0.8):
                break
```

---

### 9.7. Visor 3D Interactivo en Tiempo Real (`visor_mapeo_tiempo_real.py`)

Cabecera de aislamiento gráfico para sistemas X11 con GPU híbrida (Intel + NVIDIA) y actualización en tiempo real del trazado verde `A*` y la esfera del `Punto B`:

```python
#!/usr/bin/env python3
import os, shutil, sys

# 1) Saltar automáticamente del contenedor airsim22 al Python nativo del host (Open3D 0.20)
if (os.environ.get("CONTAINER_ID") or os.path.exists("/run/.containerenv")) and shutil.which("distrobox-host-exec"):
    os.execvp("distrobox-host-exec", ["distrobox-host-exec", "/usr/bin/python3", "-u", os.path.abspath(__file__)] + sys.argv[1:])

# 2) Purgar variables de offload NVIDIA antes de importar Open3D/GLFW para evitar que
#    glXSwapBuffers congele la ventana X11 mostrando restos de las consolas traseras
if any(k in os.environ for k in ("__NV_PRIME_RENDER_OFFLOAD", "__GLX_VENDOR_LIBRARY_NAME", "__VK_LAYER_NV_optimus")):
    env = os.environ.copy()
    env.pop("__NV_PRIME_RENDER_OFFLOAD", None)
    env.pop("__GLX_VENDOR_LIBRARY_NAME", None)
    env.pop("__VK_LAYER_NV_optimus", None)
    os.execve(sys.executable, [sys.executable, "-u", os.path.abspath(__file__)] + sys.argv[1:], env)

import numpy as np
import open3d as o3d
```

---

## 10. Matriz Maestra de Desafíos Técnicos, Causas Raíz y Soluciones de Ingeniería

| # | Subsistema | Síntoma / Fallo Observado en Simulación | Causa Raíz Identificada | Solución Definitiva Implementada |
| :-: | :--- | :--- | :--- | :--- |
| **1** | Escenario Inicial (`cave_world.world`) | Caídas repentinas al vacío ($Z \to -\infty$), secciones fantasma y bajos FPS. | Mapa modular flotando en el aire sin suelo continuo, grietas entre piezas y mallas `.dae` pesadas. | Construcción de `tunel_subterraneo.world` hermético con suelo continuo `300×300 m` y física `ODE Quick`. |
| **2** | GPU Híbrida y Ubuntu 24.04 | Congelamiento de ventana de Gazebo y ausencia de paquetes nativos de Gazebo 11 en Ubuntu 24.04. | Ejecución en GPU integrada con `PX4_LOCKSTEP=1` y fin de soporte de Gazebo 11 en repositorios 24.04. | Contenedor transparente Distrobox Ubuntu 22.04 (`airsim22`), `PX4_LOCKSTEP=0` y offload a **NVIDIA RTX 4060**. |
| **3** | Plugin RPLIDAR y Spawn PX4 | Error de carga de plugin láser ROS 1 y aparición del dron incrustado cerca de un muro (`1.01, 0.98`). | Referencia obsoleta a `libgazebo_ros_laser.so` y coordenadas rígidas en `sitl_run.sh`. | Parche a `libgazebo_ros_ray_sensor.so`, lectura directa por `gz topic -e` y variables `PX4_SITL_X/Y/Z/PSI`. |
| **4** | Puerto Gazebo (`11345`) | Consola 1 detenida en `Using: .../iris_rplidar.sdf` sin abrir la ventana 3D. | Subprocesos huérfanos `gz topic -e` reteniendo el puerto maestro `11345` tras cerrar sesiones previas. | Limpieza preventiva `pkill -9 -x px4 / gzserver / gzclient / gz` al inicio de `start_gazebo_px4.sh`. |
| **5** | Centrado Reactivo (`v0`) | El dron se desviaba y chocaba de costado contra las murallas en lugar de mantenerse en el centro. | Signo invertido en el giro de centrado (`-(der - izq) * kp`), oponiéndose al sentido de evasión. | Centrado mediante velocidad lateral pura $v_y = K_c(d_{\text{der}} - d_{\text{izq}})/2$ sin desalinear la proa. |
| **6** | Detección Frontal (`v0`) | El dron se frenaba y quedaba girando frente a paredes laterales en galerías rectas despejadas. | Cono frontal de $\pm 60^\circ$ veía paredes laterales a $d/\sin(60^\circ) = 1.15\,d$ como obstáculo delantero. | Tubo geométrico de pasillo frontal ($x > 0,\ |y| < W_{\text{pasillo}}$) + histéresis de sentido de giro. |
| **7** | Dinámica / Cabeceo (`v0–v1`) | Al acelerar o frenar fuerte, el dron veía un obstáculo inexistente y se detenía o caía. | La inclinación (`pitch`/`roll`) apuntaba el plano del LiDAR 2D hacia el piso o el techo. | Guarda `INCLINACION_MAX_DEG = 9.5°`, rampas suaves de aceleración y ganancia `MPC_XY_P = 0.5`. |
| **8** | Máscara de Hélices (`v1 → v2`) | 21 frenazos falsos (`0.0–0.2 m`) en recta y choques en esquina tras calibrar máscara en tierra. | Nivelado en tierra los rayos pasaban sobre los rotores (aprendía 0 ángulos), pero al inclinarse en vuelo cortaban los discos de las hélices ($0.384\text{ m}$). | Filtro físico `RANGO_MIN_VALIDO = 0.48 m` + exigencia de al menos 2 rayos vecinos coherentes + confirmación en 2 barridos. |
| **9** | LiDAR 1D Inferior (Cambio A) | Sin GPS la altura divergía o no medía distancia al suelo. | En el `iris_rplidar` estándar de PX4, el sensor `lidar` venía montado al revés (`pitch = 3.1415 rad`, mirando al techo). | Pose corregida a `-0.12 0 0 0 0 0` hacia el suelo, rango `0.06–8.0 m` y `EKF2_HGT_REF = 2`. |
| **10** | Armado Sin GPS en Tierra (Cambio B) | PX4 rechazaba el armado en Etapa 2 (`local_position_invalid`, `cs_opt_flow = False`). | En tierra la lente `px4flow` queda a $5.4\text{ cm}$ del piso; `<near>0.10</near>` recortaba el suelo dando `quality = 0`. | Reducción a `<near>0.02</near>` ($2\text{ cm}$, igual al MTF-01 real), logrando `cs_opt_flow = True` inmediato en tierra. |
| **11** | Vuelo en Oscuridad vs. Luz (Cambio C) | A oscuras sin LED el flujo caía a `quality = 0`; al restaurar luz cenital intensa también tardaba en armar. | Sin luz no hay textura; con luz cenital fuerte + LED a $5.4\text{ cm}$ los píxeles de `64×64` se saturaban a blanco (`255`). | Textura fina `Cave/SueloRoca` + foco coaxial `led_flujo` (oscuridad) o luces direccionales rasantes a los muros (modo claro). |
| **12** | Rayos `inf` Perdidos a Alta Velocidad (`v3`) | Al subir a `0.50 m/s`, muros vistos a $4.1\text{ m}$ pasaban temporalmente a `10.0 m`, demorando el giro. | Condición de carrera en `ODEMultiRayShape` CPU de Gazebo al mover los 360 rayos mientras corre `UpdatePhysics`. | Memoria local relativa de corto plazo (`4.0 s` por $\Delta x, \Delta y, \Delta\psi$ de flujo óptico + IMU) inmune a caídas puntuales a `inf`. |
| **13** | Roces Diagonales en Cámara (`v3`) | Entradas sesgadas a muros o deriva lateral contra pilares en la cámara de $16 \times 16\text{ m}$. | El pasillo miraba solo la nariz ($+X$) ignorando $v_y$, y el centrado sin tope empujaba de costado en salas anchas. | Pasillo predictivo alineado al vector $(v_x, v_y)$ + bigotes diagonales + escudo repulsivo $360^\circ$ (`1.15 m`) + `TOPE_CENTRADO_M = 3.50 m`. |
| **14** | Escenario `M2` (`DARPA SubT`) | Caída a `1.7–5 FPS`, errores rojos de red y falta de `Ready for takeoff!` (`good matches: 1`). | Mallas `.dae` crudas de `91,536` triángulos con URLs remotas muertas y `GroundMesh` liso (`std = 7.9`) tapando `Cave/SueloRoca`. | Conversión de módulos a geometría abovedada nativa con texturas locales `512×512` y exposición directa de `Cave/SueloRoca` en $Z = 0.0\text{ m}$ (`RTF = 1.00`, `60 FPS`). |
| **15** | `Camera Frustum` Verde (`px4flow`) | Estructura piramidal cuadrada en alambre verde parcialmente proyectada hacia el costado del dron. | Matriz óptica cuadrada `64×64` (`42°`) con `<visualize>true</visualize>` y desfase visual de `CameraVisual` en Gazebo 11 bajo rotación `0 1.5708 1.5708`. | Verificado como mero artefacto del dibujo de depuración: la lente real y su foco LED apuntan verticalmente a $-Z$ con calidad óptica $\sim 178/255$. |
| **16** | Visor 3D en Tiempo Real (`Open3D`) | Ventana 3D partida y congelada mostrando fragmentos estáticos de las consolas traseras. | Conflicto de `glXSwapBuffers` en `GLFW/Open3D` al heredar `__NV_PRIME_RENDER_OFFLOAD=1` y `__GLX_VENDOR_LIBRARY_NAME=nvidia` sobre servidor X11 Intel. | Limpieza automática de variables GLX de offload NVIDIA mediante `os.execve` antes de importar `open3d`, manteniendo Gazebo en la RTX 4060. |
| **17** | Grilla `A*` Online (Rayos Rasantes) | El planificador abría poros fantasma en paredes largas ya descubiertas e intentaba reingresar a pasillos cerrados. | Tallar espacio libre hasta $9\text{ m}$ en rayos casi paralelos al muro ($Y = -2.75\text{ m}$) restaba evidencia a celdas confirmadas de roca. | Tallado libre acotado a campo cercano `min(d - 0.95, 3.2 m)` y saturación de evidencia en `30` (`+2` por impacto vs. `-1` de limpieza). |
| **18** | Retorno `180°` ante Derrumbe (`A*`) | Al toparse con un callejón sin salida e invertirse la ruta `180°`, el dron oscilaba izquierda/derecha sin completar el giro. | El error angular cruzaba $\pm\pi$ (`+179°` ↔ `-179°`) entre replanificaciones sucesivas, alternando el signo de velocidad angular. | Histéresis direccional en giros $> 125^\circ$ cuando $|\dot{\psi}| > 0.12\text{ rad/s}$ + prueba real superada con derrumbe `derrumbe_tunel_central` en `M2`. |
| **19** | Aterrizaje y Desarme en `Punto B` | Pequeña deriva acumulada sin GPS al llegar a la esquina meta y permanencia de rotores girando tras tocar tierra. | La odometría por flujo óptico acumula $\sim 0.5\%$ de deriva tras $>80\text{ m}$, y `OFFBOARD` mantiene motores armados si no se transiciona a tierra. | Encaje final con RPLIDAR 360° respecto a muros Este/Sur, descenso a `0.24 m/s`, `MAV_CMD_NAV_LAND`, lectura de `MAV_LANDED_STATE_ON_GROUND` y `MAV_CMD_COMPONENT_ARM_DISARM` (`armado = False`). |


