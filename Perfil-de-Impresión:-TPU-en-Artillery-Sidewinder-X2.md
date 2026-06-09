El presente documento detalla la configuración óptima y los ajustes físicos necesarios para imprimir filamento flexible (TPU) de manera exitosa. Estos parámetros fueron ajustados para solucionar problemas específicos del material, como la subextrusión por deslizamiento, atascos en el extrusor y la adherencia excesiva a la superficie de impresión.

## Hardware y Software Utilizado:

* Impresora 3D: Artillery Sidewinder X2 (Sistema de extrusión directa y cama de cristal).

* Software Laminador (Slicer): UltiMaker Cura.

* Plugin Adicional: Z Offset Setting de fieldOfView (Instalado desde el Marketplace de Cura).

## 1. Calibración y Nivelación de la Cama (Paso Previo Obligatorio)
Antes de enviar cualquier impresión, es fundamental asegurar que la base esté perfectamente alineada. Para este modelo, se debe combinar el método manual y el automático con los componentes calientes:

* Nivelación Manual (Esquinas): Utilizando el menú Tools > Level, se debe pasar un trozo de papel por los puntos 1, 2, 3 y 4 (las cuatro esquinas), ajustando las ruedas inferiores hasta que la boquilla roce ligeramente el papel. Se recomienda dar dos vueltas completas para asegurar la estabilidad.

* Nivelación Automática (ABL): Tras el ajuste manual, se ejecuta la opción Auto Level desde el menú Tools > More. Al finalizar la cuadrícula de medición, es indispensable presionar EEPROM Save para guardar el mapa de la superficie en la memoria de la impresora.

## 2. Parámetros en UltiMaker Cura (Slicer)
Temperatura de impresión (Nozzle): 215°C - 220°C (Es crucial no bajar a 200°C para evitar que el material semi-frío cause atascos en los engranajes).

Temperatura de la placa de impresión (Bed): 40°C - **80°C**.

Velocidad de impresión (Print Speed): entre 15 y 25 mm/s (Parámetro crítico; el TPU debe imprimirse lento para no generar presión excesiva y doblarse en el extrusor).

Retracción (Enable Retraction): Desactivada (Para evitar que el filamento elástico se estire y se enrede).

Flujo (Flow): 115% - 120% (Compensa la compresión lateral que sufre el material gomoso al ser empujado por el extrusor, asegurando un flujo continuo).

Z-Offset (Vía Plugin): -0.05 mm (Acerca la boquilla levemente a la cama para asegurar la correcta unión de las líneas en la primera capa).

## 3. Ajustes Físicos en la Impresora (Hardware)
* Tensión del brazo del extrusor: El tornillo de tensión debe estar ajustado lo justo para que los engranajes "muerdan" y arrastren el filamento, pero sin llegar a aplastarlo o deformarlo.

* Preparación de la cama de cristal: Es obligatorio aplicar una capa fina de pegamento en barra antes de imprimir. El pegamento no actúa como adhesivo, sino como una barrera separadora para evitar dañar el recubrimiento del cristal, ya que el TPU tiene una adherencia natural extrema.
