
Documentación técnica integral y evolutiva de la **Versión 4 (`version-4-gazebo`)** del proyecto de exploración autónoma de vehículos aéreos no tripulados (UAV) en entornos subterráneos confinados, oscuros y denegados de señal GPS (*GPS-Denied*). El sistema integra **PX4 Autopilot v1.14.3 (SITL)**, **Gazebo Classic 11**, control en tiempo real por **MAVLink (`OFFBOARD` a 20 Hz)**, estimación de estado sin GPS mediante **Flujo Óptico + Foco LED + LiDAR 1D Inferior**, evasión y exploración 100 % reactiva con **RPLIDAR 2D de 360°** y reconstrucción volumétrica 3D en **Open3D / MeshLab**.

> [!IMPORTANT]
> **Propósito de este documento (Fusión Evolutiva):** Esta documentación conserva íntegramente los fundamentos arquitectónicos de la iteración inicial en Gazebo y documenta cronológicamente toda la ingeniería posterior: el rediseño del entorno físico, el diagnóstico matemático de los fallos donde el dron colisionaba o caía, la migración a sensores realistas sin GPS en oscuridad total, la optimización a alta velocidad fluida (`0.85 m/s`) sin roces y la expansión a un segundo complejo subterráneo (`M2`).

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
6. [Hito 4 — Pipeline de Mapeo 3D Continuo y Reconstrucción Volumétrica para MeshLab](#6-hito-4--pipeline-de-mapeo-3d-continuo-y-reconstrucción-volumétrica-para-meshlab)
7. [Guía de Ejecución en Linux (Ubuntu 24.04 + Contenedor `airsim22`)](#7-guía-de-ejecución-en-linux-ubuntu-2404--contenedor-airsim22)
8. [Códigos Fuente y Archivos de Configuración Vigentes](#8-códigos-fuente-y-archivos-de-configuración-vigentes)
   - [8.1. `navegacion_autonoma_lidar.py` (Versión Final Reactiva v3)](#81-navegacion_autonoma_lidarpy-versión-final-reactiva-v3)
   - [8.2. `start_gazebo_px4.sh` y `volar_autonomo.sh`](#82-start_gazebo_px4sh-y-volar_autonomosh)
   - [8.3. `etapa2_sin_gps.params` y `cargar_params_px4.py`](#83-etapa2_sin_gpsparams-y-cargar_params_px4py)
   - [8.4. Modelo de Flujo Óptico + LED (`flow_cam/model.sdf`)](#84-modelo-de-flujo-óptico--led-flow_cammodelsdf)
   - [8.5. `scripts/apply_px4_patches.py`](#85-scriptsapply_px4_patchespy)
9. [Matriz Maestra de Desafíos Técnicos, Causas Raíz y Soluciones de Ingeniería](#9-matriz-maestra-de-desafíos-técnicos-causas-raíz-y-soluciones-de-ingeniería)

---

## 1. Arquitectura General Consolidada del Sistema

```mermaid
flowchart LR
    subgraph Host["Host Ubuntu 24.04 LTS + GPU NVIDIA RTX 4060"]
        subgraph Contenedor["Contenedor Distrobox (airsim22 - Ubuntu 22.04)"]
            GZ["Gazebo Classic 11 (Mundos M1 y M2)"]
            SENS["Sensores a Bordo: RPLIDAR 360 + Flujo Optico LED + LiDAR 1D"]
            PX4["PX4 SITL v1.14.3 (EKF2 Sin GPS)"]
            NAV["Cerebro Reactivo v3 (navegacion_autonoma_lidar.py)"]
            CAP["Captura 6-DOF (capturar_lidar_continuo.py)"]
        end
        O3D["Reconstruccion 3D Open3D (ensamblar_mapa.py + MeshLab)"]
        QGC["QGroundControl / Visor ULog"]
    end

    GZ --> SENS
    SENS -- " Barrido 360 a 10 Hz (gz topic -e) " --> NAV
    SENS -- " Barrido + Pose 6-DOF " --> CAP
    SENS -- " Flujo Optico 20 Hz + Rango 1D + IMU " --> PX4
    NAV <-- " MAVLink OFFBOARD 20 Hz (UDP :14540, type_mask=480) " --> PX4
    PX4 -- " Fuerzas de Motores (ODE Quick) " --> GZ
    CAP -- " Fotogramas frame_XXXX.ply " --> O3D
    PX4 <-- " Telemetria UDP :14550 y Logs .ulg " --> QGC
```

El nodo autónomo principal (`navegacion_autonoma_lidar.py`) se ejecuta de forma concurrente en **tres hilos sincronizados**:
- **Hilo 1 (`hilo_lector_lidar`):** Se suscribe directamente al bus interno de Gazebo (`/gazebo/default/iris_rplidar/rplidar/link/laser/scan`) a **10 Hz**, distinguiendo impactos finitos reales en roca frente a lecturas abiertas (`inf`) y registrando un contador secuencial libre de latencia de puentes externos.
- **Hilo 2 (`hilo_control_offboard`):** Mantiene el lazo de control en tiempo real a **20 Hz** enviando simultáneamente posición local y *feedforward* de velocidad (`SET_POSITION_TARGET_LOCAL_NED`, `type_mask = 480`) y filtrando exclusivamente la telemetría proveniente del autopiloto (`LOCAL_POSITION_NED`, `ATTITUDE`, `HEARTBEAT`).
- **Hilo Principal (`bucle_navegacion_autonoma`):** Ejecuta la verificación de pre-armado y despegue suave a $1.20\text{ m}$ de altura, el filtro espacial anti-hélices, la memoria odómetrica relativa de corto plazo ($4.0\text{ s}$), el cálculo del pasillo predictivo, el escudo perimetral repulsivo de $360^\circ$ y la interpolación adaptativa de velocidad ($0.26\text{ m/s}$ a $0.85\text{ m/s}$).

---

## 2. Estructura Completa de Archivos, Scripts y Modelos

| Archivo / Directorio | Rol Técnico en la Versión 4 |
| :--- | :--- |
| `navegacion_autonoma_lidar.py` | Cerebro de exploración 100 % reactiva con RPLIDAR 360° (v3): alta velocidad adaptativa (`0.85 m/s`), escudo perimetral 360°, memoria local de corto plazo y control `OFFBOARD` (`type_mask = 480`). |
| `start_gazebo_px4.sh` / `start_gazebo_px4_m2.sh` | Arrancadores del simulador para el Escenario 1 (`tunel_subterraneo.world`) y el Escenario 2 (`subt_red_tuneles_m2.world`): limpian procesos previos, entran a `airsim22`, activan offload en GPU NVIDIA RTX 4060 e inician PX4 SITL. |
| `iniciar_v4.sh` / `iniciar_v4_m2.sh` | Lanzadores gráficos de escritorio que abren **3 consolas coordinadas** (Consola 1: Gazebo+PX4, Consola 2: Piloto Autónomo, Consola 3: Mapeo 3D + MeshLab). |
| `volar_autonomo.sh` | Ejecuta el piloto autónomo dentro de `airsim22`, guarda el registro completo de consola en `logs_vuelo/` y copia/procesa automáticamente el último archivo `.ulg` de PX4. |
| `etapa1_flujo_lidar_con_gps.params` | Parámetros de validación intermedia (Etapa 1): activa flujo óptico, telémetro láser inferior como referencia primaria de altura (`EKF2_HGT_REF = 2`), ganancia suave `MPC_XY_P = 0.5` y offsets al centro de gravedad. |
| `etapa2_sin_gps.params` | Parámetros definitivos GPS-Denied (Etapa 2): desactiva por completo el GPS (`EKF2_GPS_CTRL = 0`) y habilita armado subterráneo sin GPS (`COM_ARM_WO_GPS = 1`). |
| `cargar_params_px4.py` | Inyector MAVLink de archivos `.params` (estándar QGroundControl) con empaquetado IEEE-754 exacto para enteros `INT32` y flotantes `REAL32`, verificando `PARAM_VALUE` parámetro por parámetro. |
| `capturar_lidar_continuo.py` | Grabador asíncrono de barridos LiDAR 360° sincronizados con la pose 6-DOF del sensor, exportando nubes individuales `dataset_lidar/frame_XXXX.ply` y `trayectoria_dron.csv`. |
| `ensamblar_mapa.py` | Reconstructor volumétrico 3D con Open3D y *ray-casting* de ocupación que genera el gemelo punteado completo de muros, pilares, suelo, techo y trayectoria (`mapa_global_perfecto.ply`). |
| `gazebo_cave_world/worlds/tunel_subterraneo.world` | Escenario 1 (M1): red hermética de galerías de $4.0\text{ m}$ de ancho, curva en L y Gran Cámara de $16 \times 16\text{ m}$ con pilares sobre suelo de roca `Cave/SueloRoca` (incluye variante `.modo_oscuro`). |
| `subt_m2_models/subt_red_tuneles_m2.world` | Escenario 2 (M2): red subterránea de gran escala ($\sim 85 \times 55\text{ m}$) inspirada en *DARPA SubT* con túneles abovedados, cruce de 4 vías, curvas de $90^\circ$ y sala techada de $22 \times 50\text{ m}$ con 9 pilares en damero. |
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
     $$v_y = \operatorname{clip}\!\left(K_{\text{centrado}} \cdot \frac{d_{\text{der}} - d_{\text{izq}}}{2},\ -v_{y,\max},\ +v_{y,\max}\right)$$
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

---

## 6. Hito 4 — Pipeline de Mapeo 3D Continuo y Reconstrucción Volumétrica para MeshLab

De forma paralela y no intrusiva respecto al puerto MAVLink `14540`, la Consola 3 permite registrar y reconstruir en 3D cualquier misión exploratoria:

1. **Captura sincronizada 6-DOF (`capturar_lidar_continuo.py`):**
   - Lee en tiempo real cada barrido de `gz topic -e /gazebo/default/iris_rplidar/rplidar/link/laser/scan` junto con el bloque `world_pose` exacto del sensor (posición + cuaternión unitario $(q_x, q_y, q_z, q_w)$ sin desfase temporal).
   - Descarta ecos internos ($< 0.35\text{ m}$) y rayos abiertos en el límite de alcance, rota cada vector local por cuaternión al marco global 3D ($Z$-Up) y almacena fotogramas `dataset_lidar/frame_XXXX.ply` más la curva `trayectoria_dron.csv`.
2. **Ensamblado y Reconstrucción Volumétrica (`ensamblar_mapa.py`):**
   - Salto transparente al entorno anfitrión (`distrobox-host-exec`) para aprovechar **Open3D**.
   - Une todos los fotogramas con *voxel downsampling* de $2\text{ cm}$ y guarda el corte puro en `mapa_lidar_corte_2d.ply`.
   - Ejecuta una dilatación morfológica $3 \times 3$ (`PASO_GRILLA_OCC = 0.08 m`) para sellar poros entre impactos y lanza un **trazado vectorizado de 720 rayos por pose** desde la ruta de vuelo para identificar exactamente el interior libre escaneado sin desbordar jamás fuera de las murallas ni penetrar los pilares.
   - Genera `mapa_global_perfecto.ply` (respaldado también en `mapeado_cueva_completo.ply` / proyecto `mapeado cueva.mlp`) con gradiente celeste en muros y pilares, punteado turquesa/celeste en suelo y techo, y la **trayectoria 3D recorrida por el dron en naranja intenso**, lista para inspeccionar en **MeshLab**.

---

## 7. Guía de Ejecución en Linux (Ubuntu 24.04 + Contenedor `airsim22`)

### Opción A — Ejecución con un clic desde el Escritorio (Recomendada)
El proyecto instala dos lanzadores independientes en el Escritorio de Ubuntu que despliegan automáticamente las **3 consolas coordinadas**:
- **`Simulador Dron V4 (Gazebo)`** *(ícono verde y plateado)*: lanza el **Escenario 1 (`tunel_subterraneo.world`)**.
- **`Simulador Dron V4 (Gazebo) M2`** *(ícono dorado)*: lanza el **Escenario 2 (`subt_red_tuneles_m2.world`)**.

Flujo en pantalla tras abrir cualquiera de los dos accesos directos:
1. **Consola 1:** Inicia automáticamente Gazebo Classic 11 con aceleración NVIDIA RTX 4060 y PX4 SITL. Espera a ver el mensaje `Ready for takeoff!`.
2. **Consola 2:** Ya tiene escrito `./volar_autonomo.sh`; solo presiona **`[Enter]`** para despegar y explorar de forma 100 % autónoma.
3. **Consola 3 (Opcional — Mapeo 3D):** Presiona **`[Enter]`** al iniciar el vuelo para grabar `capturar_lidar_continuo.py`; al terminar presiona **`[Ctrl + C]`** y nuevamente **`[Enter]`** para ensamblar el mapa `.ply` y abrirlo directo en **MeshLab**.

### Opción B — Ejecución Manual por Terminal y Cambio de Modo de Luz

```bash
# Terminal 1: Simulador Gazebo + PX4 (Escenario 1 o Escenario 2)
cd ~/proyecto-airsim-datos
./start_gazebo_px4.sh        # o ./start_gazebo_px4_m2.sh para el Mapa M2

# Terminal 2: Piloto Autónomo Reactivo LiDAR 360°
cd ~/proyecto-airsim-datos
./volar_autonomo.sh

# Terminal 3 (Opcional): Captura LiDAR y reconstrucción para MeshLab
cd ~/proyecto-airsim-datos
python3 capturar_lidar_continuo.py
# (Tras detener con Ctrl+C):
python3 ensamblar_mapa.py && meshlab mapa_global_perfecto.ply
```

Para conmutar entre **modo iluminado de observación** y **modo oscuro subterráneo total** (con foco LED del dron):

```bash
# Activar oscuridad total en Escenario 1 (M1):
cp ~/proyecto-airsim-datos/gazebo_cave_world/worlds/tunel_subterraneo.world.modo_oscuro \
   ~/proyecto-airsim-datos/gazebo_cave_world/worlds/tunel_subterraneo.world

# Activar oscuridad total en Escenario 2 (M2):
cp ~/proyecto-airsim-datos/subt_m2_models/subt_red_tuneles_m2.world.modo_oscuro \
   ~/proyecto-airsim-datos/subt_m2_models/subt_red_tuneles_m2.world
```

---

## 8. Códigos Fuente y Archivos de Configuración Vigentes

### 8.1. `navegacion_autonoma_lidar.py` (Versión Final Reactiva v3)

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

### 8.2. `start_gazebo_px4.sh` y `volar_autonomo.sh`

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

### 8.3. `etapa2_sin_gps.params` y `cargar_params_px4.py`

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

### 8.4. Modelo de Flujo Óptico + LED (`flow_cam/model.sdf`)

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

### 8.5. `scripts/apply_px4_patches.py`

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

## 9. Matriz Maestra de Desafíos Técnicos, Causas Raíz y Soluciones de Ingeniería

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

