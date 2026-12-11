# Diseño del gripper neumático por vacío y circuito electro-neumático

Para sujetar huevos frescos sin apretar la cáscara montamos un **efector final neumático por vacío** en el eje terminal (`J3/J4`) del **EPSON T3-401S**. El circuito toma aire de la red neumática del **LabSIR**, se comanda mediante la salida digital estándar `DO_09` y confirma succión a través de la entrada digital estándar `DI_09`.

---

## Esquema electro-neumático (`LAB03-NEU-01`)

![Circuito electro-neumático del gripper por vacío](../assets/diagrams/circuito_neumatico_gripper.svg)

* **Archivos CAD y plano (AutoCAD 2027):** [`cad/circuito_neumatico_gripper.dwg`](../cad/circuito_neumatico_gripper.dwg) · [`assets/diagrams/circuito_neumatico_gripper.pdf`](../assets/diagrams/circuito_neumatico_gripper.pdf)

---

## Componentes del montaje físico

| Componente | Especificación y función en el LabSIR | Referencia |
| :--- | :--- | :--- |
| **Fuente 24 V DC (carril DIN)** | Alimenta la interfaz de control y la bobina de la electroválvula desde el tablero (`SCARA` / `SERVO`). | Gabinete inferior LabSIR |
| **Unidad FRL (`0Z2`)** | Filtro con drenaje y regulador con manómetro (`~4.5 bar` / `0.45 MPa`) para entregar aire limpio y presión estable. | Base del puesto neumático |
| **Electroválvula 5/2 monoestable (`1V1`, 24 V DC)** | Conmuta el aire hacia el eyector de vacío; incluye silenciadores en los escapes `3` y `5`, tapón en `4` y retorno por muelle. | Bobina `1M1` en `DO_09` |
| **Eyector Venturi en línea (`1V2`)** | Convierte la presión de entrada (`P`) en vacío (`V`, entre `-60` y `-80 kPa`) y descarga por el escape `R`. | Cuerpo cilíndrico tras `1V1` |
| **Vacuostato (`1B1`)** | Detecta la depresión en la línea de succión y cierra un contacto de `24 V DC` hacia `DI_09`. | Captura [`DI_9.png`](../assets/images/DI_9.png) |
| **Pasamuros interno del T3-401S** | Conduce la manguera de poliuretano (`PU Ø6 × Ø4 mm`) desde la base hasta la salida superior del brazo (`J3/J4`). El T3-401S incluye dos líneas `Ø6 mm` y una `Ø4 mm` certificadas hasta `0.59 MPa` (`6 kgf/cm²`), por lo que `0.45 MPa` opera con margen seguro. | [`20261204_111932.jpg`](../assets/images/20261204_111932.jpg) y [`20261204_111928.jpg`](../assets/images/20261204_111928.jpg) |
| **Soporte en L y racor de latón** | Brida de aluminio atornillada al eje terminal del robot que sostiene el racor roscado y el acople rápido. | [`20261204_111925.jpg`](../assets/images/20261204_111925.jpg) |
| **Ventosa de fuelle en silicona (`1A1`)** | Copa flexible de doble pliegue que absorbe pequeñas diferencias en `Z` y se adapta a la curvatura del huevo sin golpearlo. | [`20261204_111925.jpg`](../assets/images/20261204_111925.jpg) |

---

## Modelo CAD 3D y fotos del montaje

* **Modelo CAD editable (STEP):** [`cad/GripperEA_RC7.stp`](../cad/GripperEA_RC7.stp)
* **Malla 3D STL (vista directa en GitHub):** [`cad/GripperEA_RC7.stl`](../cad/GripperEA_RC7.stl)

| Detalle del efector final (soporte L y ventosa) | Ruteo aéreo desde el pasamuros del brazo | Conexiones traseras (`EMERGENCY`, E/S estándar y pasamuros) en la base |
| :---: | :---: | :---: |
| ![Detalle del gripper](../assets/images/20261204_111925.jpg) | ![Ruteo de manguera PU](../assets/images/20261204_111928.jpg) | ![Conexiones en base del T3-401S](../assets/images/20261204_111932.jpg) |

---

## Configuración de entradas y salidas digitales (`DO_09` y `DI_09`)

Ambas señales se cablearon sobre los conectores traseros de **E/S estándar** del T3-401S (*T series Manual Rev.2*, cap. 12), usando el bit `9` para dejar libres los bits `0–7`/`0–8` preasignados a funciones de E/S remotas:

* **`DO_09` (bit 9 de salida estándar):** conector Phoenix Contact de 18 pines (`DFMC 0,5/9-ST-2,54`), **Pin 15** (común de bits `8–11` en Pin 14), salida por relé PhotoMOS no polar (`12–24 V DC`, `100 mA` máx. nominal; compatible con cableado Sink y Source).
* **`DI_09` (bit 9 de entrada estándar):** conector Phoenix Contact de 28 pines (`DFMC 0,5/14-ST-2,54`), **Pin 20** (común de bits `8–15` en Pin 19), entrada optoacoplada bidireccional (`12–24 V DC`).

El conector gris de 25 pines visible en la parte trasera ([`20261204_111932.jpg`](../assets/images/20261204_111932.jpg)) corresponde al puerto `EMERGENCY` (`E-Stop` y `Safeguard`), mientras que el puerto `Hand I/O` de 15 pines sobre el brazo #2 ([`20261204_111928.jpg`](../assets/images/20261204_111928.jpg)) permaneció libre porque la instrumentación se centralizó en las E/S estándar de la base.

Al probar la electroválvula en el banco comprobamos que trabaja con **lógica activa en bajo** respecto a la succión:

| Señal | Tipo y pin físico | Instrucción en `Main.prg` | Comportamiento físico |
| :--- | :--- | :--- | :--- |
| **`DO_09`** | Salida estándar, bit 9 (Pin 15) | `Off DO_09` | **Activa el vacío:** el muelle mantiene abierta la vía `1→2` hacia el Venturi y la ventosa succiona el huevo. |
| **`DO_09`** | Salida estándar, bit 9 (Pin 15) | `On DO_09` | **Libera el huevo:** energiza la bobina `1M1`, cierra el paso al Venturi y purga la línea. Se mantiene en este estado al iniciar y al volver a `Home`. |
| **`DI_09`** | Entrada estándar, bit 9 (Pin 20) | `Wait Sw(DI_09) = On, 1.0` | Espera hasta `1.0 s` la confirmación del vacuostato antes de iniciar el ascenso vertical. |
| **`DI_09`** | Entrada estándar, bit 9 (Pin 20) | `Wait Sw(DI_09) = Off, 1.0` | Confirma la caída de vacío al soltar el huevo; después se espera `Wait 0.3` para asegurar el desprendimiento antes de subir. |

| Asignación de etiqueta `DO_09` en el Editor de etiquetas de E/S | Asignación de etiqueta `DI_09` en el Editor de etiquetas de E/S |
| :---: | :---: |
| ![Etiqueta de salida digital DO_09](../assets/images/DO_9.png) | ![Etiqueta de entrada digital DI_09](../assets/images/DI_9.png) |

---

## Verificación de la fuerza de sujeción

Para validar el margen de seguridad del agarre se calcula la fuerza de succión teórica frente a la fuerza máxima requerida durante el ascenso vertical.

Con un huevo comercial de masa $m \approx 60\text{ g}$ ($0.06\text{ kg}$), la aceleración vertical programada $a_z = 0.20\text{ m/s}^2$ (`AccelS 200, 200` en `mm/s²`), una ventosa de diámetro efectivo de sello $d \approx 25\text{ mm}$ ($A = \frac{\pi d^2}{4} \approx 4.91 \times 10^{-4}\text{ m}^2$) y una depresión típica del Venturi de $\Delta P \approx 60\text{ kPa}$:

$$F_{\text{teórica}} = \Delta P \cdot A = (60\,000\text{ Pa})(4.91 \times 10^{-4}\text{ m}^2) \approx 29.45\text{ N}$$

$$F_{\text{requerida}} = m(g + a_z) = 0.06\text{ kg} \cdot (9.81 + 0.20)\text{ m/s}^2 \approx 0.60\text{ N}$$

Incluso con un factor de seguridad exigente ($S = 4$), la fuerza útil resulta $F_{\text{útil}} = F_{\text{teórica}} / S \approx 7.36\text{ N}$, más de **12 veces** la carga mínima necesaria para levantar y trasladar el huevo sin deslizamientos.

---

[← Comparativa de plataformas](./07_comparativa_plataformas.md) | [Inicio](../README.md) | [Rutina del caballo 30/30 →](./09_rutina_caballo_30_30.md)
