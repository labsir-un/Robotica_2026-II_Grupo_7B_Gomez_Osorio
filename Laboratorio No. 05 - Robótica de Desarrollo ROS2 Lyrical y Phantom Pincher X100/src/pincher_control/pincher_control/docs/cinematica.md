# Desarrollo Matemático — Cinemática Directa, Inversa y Jacobiano (PhantomX Pincher X100)

Este documento presenta el modelado cinemático completo implementado en [`../Lab_5.py`](../Lab_5.py) y [`../interfaz_pincher.py`](../interfaz_pincher.py) dentro del módulo `pincher_control/pincher_control/` para el manipulador **PhantomX Pincher X100** de 4 grados de libertad en el brazo ($q_1, q_2, q_3, q_4$) más la articulación de apertura de la pinza ($q_5$).

---

## 1. Convención geométrica y parámetros físicos

En la configuración de referencia **HOME** ($q_1 = q_2 = q_3 = q_4 = 0^\circ$), el manipulador se encuentra completamente erguido a lo largo del eje $+Z_0$.

| Símbolo | Descripción | Robot físico (AX-12A) | Modelo URDF (`robot.xacro`) |
| :---: | :--- | :---: | :---: |
| $L_1$ | Altura desde el plano de la mesa hasta el eje del hombro $J_2$ | `0.137 m` | `0.08945 m` |
| $L_2$ | Distancia entre el eje del hombro $J_2$ y el codo $J_3$ | `0.105 m` | `0.1010 m` |
| $L_3$ | Distancia entre el eje del codo $J_3$ y la muñeca $J_4$ | `0.105 m` | `0.1010 m` |
| $L_4$ | Distancia desde el eje de la muñeca $J_4$ hasta el TCP | `0.108 m` | `0.1190 m` |

---

## 2. Cinemática Directa (Denavit-Hartenberg estándar)

### Tabla de parámetros DH

| Eslabón $i$ | $a_i$ | $\alpha_i$ | $d_i$ | $\theta_i$ |
| :---: | :---: | :---: | :---: | :---: |
| 1 (`waist`) | $0$ | $-\pi/2$ | $L_1$ | $q_1$ |
| 2 (`shoulder`) | $L_2$ | $0$ | $0$ | $q_2 - \pi/2$ |
| 3 (`elbow`) | $L_3$ | $0$ | $0$ | $q_3$ |
| 4 (`wrist` $\to$ TCP) | $L_4$ | $0$ | $0$ | $q_4$ |

La matriz de transformación homogénea estándar entre marcos consecutivos es:

$$
{}^{i-1}T_i =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

Multiplicando la cadena completa ${}^0T_4 = {}^0T_1 \, {}^1T_2 \, {}^2T_3 \, {}^3T_4$, las ecuaciones cerradas de posición del TCP resultan:

$$
r = L_2 \sin(q_2) + L_3 \sin(q_2 + q_3) + L_4 \sin(q_2 + q_3 + q_4)
$$

$$
\begin{aligned}
x &= r \cos(q_1) \\
y &= r \sin(q_1) \\
z &= L_1 + L_2 \cos(q_2) + L_3 \cos(q_2 + q_3) + L_4 \cos(q_2 + q_3 + q_4)
\end{aligned}
$$

### Extracción de orientación (Roll, Pitch, Yaw — convención ZYX)

A partir de la submatriz de rotación $R = {}^0T_4[0:3, 0:3]$:

$$
\text{pitch} = \operatorname{atan2}\!\left(-R_{2,0},\; \sqrt{R_{0,0}^2 + R_{1,0}^2}\right)
$$

Si $|\cos(\text{pitch})| > 10^{-6}$:

$$
\text{roll} = \operatorname{atan2}(R_{2,1},\; R_{2,2}), \qquad \text{yaw} = \operatorname{atan2}(R_{1,0},\; R_{0,0})
$$

### Validación numérica — Actividad 11 (Configuraciones de la Actividad 7)

| Config | $[q_1, q_2, q_3, q_4, q_5]\ (^\circ)$ | $x_{\text{fís}}$ (m) | $y_{\text{fís}}$ (m) | $z_{\text{fís}}$ (m) | Roll (°) | Pitch (°) | Yaw (°) | $(x, y, z)_{\text{URDF}}$ en RViz2 (m) |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | `[0, 0, 0, 0, 0]` | `+0.0000` | `+0.0000` | `+0.4550` | `+0.00` | `-90.00` | `-90.00` | `(+0.0000, +0.0000, +0.4104)` |
| 2 | `[25, 25, 20, -20, 0]` | `+0.1489` | `+0.0694` | `+0.4043` | `-90.00` | `-65.00` | `+25.00` | `(+0.1490, +0.0695, +0.3603)` |
| 3* | `[-35, 30, -30, 30, 0]` | `+0.0872` | `-0.0611` | `+0.4265` | `-90.00` | `-60.00` | `-35.00` | `(+0.0901, -0.0631, +0.3810)` |
| 4 | `[85, -20, 55, 25, 0]` | `+0.0103` | `+0.1174` | `+0.3757` | `-90.00` | `-30.00` | `+85.00` | `(+0.0110, +0.1260, +0.3266)` |
| 5 | `[80, -35, 55, -45, 0]` | `-0.0121` | `-0.0689` | `+0.4196` | `+90.00` | `-65.00` | `-100.00` | `(-0.0128, -0.0726, +0.3749)` |

*\*La configuración 3 usa $q_2 = 30^\circ$ (ajustado desde $35^\circ$) por el límite seguro superior de `shoulder` (`+32°`). La diferencia en $z$ (~45 mm) entre el modelo físico y RViz2 se explica por la altura del pedestal acrílico físico no incluido en las mallas STL del URDF base.*

---

## 3. Cinemática Inversa (4 soluciones analíticas)

Dada una meta cartesiana $(x, y, z, \theta)$ donde $\theta$ es el ángulo del efector respecto a la horizontal ($0^\circ$ horizontal, $-90^\circ$ vertical hacia abajo):

### Paso 1: Dos familias de orientación de base (`frente` y `atrás`)

Como el límite seguro de `waist` es `[-125°, +110°]`, los puntos del semiplano $-X$ no pueden alcanzarse girando la base a $180^\circ$. Por ello se evalúan ambas ramas direccionales $d \in \{+1, -1\}$:

$$
q_1 =
\begin{cases}
\operatorname{atan2}(y, x) & \text{si } d = +1\ (\text{brazo de frente}) \\
\operatorname{atan2}(y, x) + \pi & \text{si } d = -1\ (\text{brazo inclinado hacia atrás})
\end{cases}
$$

$$
r_{\text{obj}} = d \cdot \sqrt{x^2 + y^2}, \qquad \phi = d \cdot \left(\frac{\pi}{2} - \theta\right)
$$

### Paso 2: Posición de la muñeca en el plano radial

$$
r_w = r_{\text{obj}} - L_4 \sin(\phi), \qquad z_w = (z - L_1) - L_4 \cos(\phi)
$$

### Paso 3: Solución planar de 2 eslabones (codo arriba y codo abajo)

Por ley de cosenos:

$$
\cos(q_3) = \frac{r_w^2 + z_w^2 - L_2^2 - L_3^2}{2 L_2 L_3}
$$

- Si $|\cos(q_3)| > 1$, la rama es **geométricamente inalcanzable**.
- Si $|\cos(q_3)| \le 1$, existen dos signos $s \in \{+1, -1\}$:

$$
\sin(q_3) = s \sqrt{1 - \cos^2(q_3)}, \qquad q_3 = \operatorname{atan2}(\sin q_3,\; \cos q_3)
$$

$$
q_2 = \operatorname{atan2}(r_w,\; z_w) - \operatorname{atan2}(L_3 \sin q_3,\; L_2 + L_3 \cos q_3)
$$

$$
q_4 = \phi - q_2 - q_3
$$

Cada par se clasifica físicamente en **codo arriba** o **codo abajo** comparando la altura vertical real del codo $z_{\text{codo}} = L_1 + L_2 \cos(q_2)$.

### Paso 4: Filtrado de límites y selección óptima

1. Cada una de las hasta 4 soluciones se evalúa con `dentro_de_limites()`.
2. Se descartan las que exceden `DISTANCIA_SEGURA` registrando el motivo exacto.
3. Entre las válidas, se selecciona la de **mínima distancia angular $L_1$** respecto a la postura actual $q_{\text{actual}}$:

$$
q^* = \arg\min_{q \in \mathcal{V}} \sum_{i=1}^{4} |q_i - q_{\text{actual},i}|
$$

### Validación numérica — Actividad 12 (5 puntos alcanzables + 1 inalcanzable)

| Punto | Meta $(x, y, z, \theta)$ | Soluciones halladas | Selección ejecutada | $[q_1, q_2, q_3, q_4]\ (^\circ)$ | Error FK↔IK |
| :---: | :--- | :---: | :--- | :--- | :---: |
| 1 | `(+0.24, +0.00, +0.24, 0°)` | 4 (1 válida) | Codo arriba (frente) | `[0.00, 14.91, 74.26, 0.84]` | `0.0000 mm` |
| 2 | `(+0.21, +0.12, +0.25, 0°)` | 4 (1 válida) | Codo arriba (frente) | `[29.74, 16.37, 66.93, 6.70]` | `0.0000 mm` |
| 3 | `(+0.18, -0.10, +0.17, -30°)` | 4 (1 válida) | Codo arriba (frente) | `[-29.05, 4.85, 94.82, 20.34]` | `0.0000 mm` |
| 4 | `(+0.20, +0.00, +0.15, -45°)` | 4 (1 válida) | Codo arriba (frente) | `[0.00, 10.73, 86.82, 37.45]` | `0.0000 mm` |
| 5 | `(+0.19, +0.08, +0.22, -15°)` | 4 (1 válida) | Codo arriba (frente) | `[22.83, -1.63, 88.36, 18.27]` | `0.0000 mm` |
| 6 | `(+0.55, +0.00, +0.40, 0°)` | 0 válidas | **Rechazado (inalcanzable)** | — | N/A |

---

## 4. Cinemática diferencial (Jacobiano) e integración en tiempo discreto

Para control de velocidad cartesiana o seguimiento continuo en lazo cerrado, la relación diferencial del manipulador es:

$$
\dot{x} = J(q)\,\dot{q}
$$

donde $J(q) \in \mathbb{R}^{3\times 4}$ (control solo de posición $(x,y,z)$, sistema redundante) o $J(q) \in \mathbb{R}^{4\times 4}$ (control de $(x,y,z,\theta)$). Para evitar divergencia cerca de singularidades (brazo completamente extendido, $\det(J) \to 0$), se emplea la **pseudoinversa amortiguada (Damped Least Squares)**:

$$
\dot{q}_k = J(q_k)^T \left(J(q_k)J(q_k)^T + \lambda^2 I\right)^{-1} \left(\dot{x}_{\text{ref}} + K_p (x_{\text{des}} - f(q_k))\right)
$$

y se integra discretamente a paso fijo $\Delta t = 50\text{ ms}$ (20 Hz) mediante Euler explícito:

$$
q_{k+1} = q_k + \dot{q}_k \Delta t
$$

En el Laboratorio 05, la cinemática inversa analítica se combina con la interpolación discreta a 20 Hz y el bus de ROS 2 (`/pincher/command` y `/joint_states`), logrando resolución exacta instantánea en cada vértice sin acumulación de deriva numérica.
