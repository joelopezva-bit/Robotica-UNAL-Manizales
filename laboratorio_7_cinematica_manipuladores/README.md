# Laboratorio 7: Cinemática de Manipuladores Robóticos (2R Planar)

**Universidad Nacional de Colombia — Sede Manizales**  
**Asignatura:** Robótica  
**Modelo estudiado:** Manipulador plano de 2 grados de libertad ($L_1 = 0.6\text{ m}$, $L_2 = 0.4\text{ m}$)  
**Herramientas:** Python 3, NumPy, Matplotlib y Robotics Toolbox for Python

---

## 📑 Documentación Formal y Registro Audiovisual

* 📄 **Informe Técnico Completo (PDF):** [👉 Abrir `LAB_7_ROBOTICA.pdf`](./documentacion/LAB_7_ROBOTICA.pdf)

### 🎥 Simulaciones Dinámicas en Video

| Parte | Simulación Animada | Script Asociado | Enlace de Video |
| :---: | :--- | :--- | :---: |
| **Parte 3** | Evolución del determinante $\det(J)$ y alineación de vectores columna en configuraciones singulares | `parte_3_jacobiano_singularidades/scripts/actividad_3_2_jacobiano_animado.py` | [▶️ Ver Video Parte 3](https://www.youtube.com/watch?v=CygpbbmVtco) |
| **Parte 4** | Generación de trayectoria articular de 5to orden (`jtraj`) y recorrido cartesiano del efector final | `parte_4_generacion_trayectorias/scripts/actividad_4_3_trayectoria_animada.py` | [▶️ Ver Video Parte 4](https://youtu.be/HEaWvozXrpM) |

---

## 📂 Estructura del Proyecto

```text
laboratorio_7_cinematica_manipuladores/
├── README.md
├── documentacion/
│   └── LAB_7_ROBOTICA.pdf
├── parte_1_cinematica_directa/
│   ├── graficas/
│   │   ├── 01_cinematica_directa_base.png
│   │   ├── 02_actividad_1_1_configuraciones.png
│   │   ├── 03_actividad_1_2_espacio_trabajo.png
│   │   └── 04_actividad_1_extra_proporcion_eslabones.png
│   └── scripts/
│       ├── cinematica_directa.py
│       ├── actividad_1_1_configuraciones.py
│       ├── actividad_1_2_espacio_trabajo.py
│       └── actividad_1_extra_analisis_parametrico.py
├── parte_2_cinematica_inversa/
│   ├── graficas/
│   │   ├── 02_actividad_2_1_soluciones.png
│   │   ├── 03_actividad_2_2_verificacion.png
│   │   └── 04_actividad_2_extra_barrido_radial.png
│   └── scripts/
│       ├── cinematica_inversa.py
│       ├── actividad_2_1_soluciones.py
│       ├── actividad_2_2_verificacion.py
│       └── actividad_2_extra_analisis_parametrico.py
├── parte_3_jacobiano_singularidades/
│   ├── graficas/
│   │   ├── 01_jacobiano_determinante_base.png
│   │   ├── 02_actividad_3_1_configuraciones_singulares.png
│   │   └── 03_actividad_3_extra_velocidades_singulares.png
│   └── scripts/
│       ├── jacobiano.py
│       ├── actividad_3_1_configuraciones_singulares.py
│       ├── actividad_3_2_jacobiano_animado.py
│       └── actividad_3_extra_velocidades_singulares.py
└── parte_4_generacion_trayectorias/
    ├── graficas/
    │   ├── 01_trayectorias_articulares_3s.png
    │   ├── 01_trayectorias_articulares_5s.png
    │   ├── 02_actividad_4_2_trayectoria_cartesiana.png
    │   └── 03_actividad_4_extra_comparacion_polinomios.png
    └── scripts/
        ├── trayectorias.py
        ├── actividad_4_2_trayectoria_cartesiana.py
        ├── actividad_4_3_trayectoria_animada.py
        └── actividad_4_extra_comparacion_polinomios.py
```

---

## Parte 1: Cinemática Directa y Espacio de Trabajo (`parte_1_cinematica_directa/`)

### Scripts desarrollados
* **`scripts/cinematica_directa.py`**: Modelado cinemático mediante transformaciones elementales `ET2` (`ET2.R() * ET2.tx(L1) * ET2.R() * ET2.tx(L2)`), obtención de la matriz homogénea $T \in SE(2)$ y validación analítica.
* **`scripts/actividad_1_1_configuraciones.py`**: Evaluación simultánea y representación superpuesta de las cuatro configuraciones articulares solicitadas (**A, B, C y D**).
* **`scripts/actividad_1_2_espacio_trabajo.py`**: Cálculo y trazado de los límites interior ($r_{\min} = |L_1 - L_2| = 0.20\text{ m}$) y exterior ($r_{\max} = L_1 + L_2 = 1.00\text{ m}$) de la corona circular alcanzable ($\text{Área} = 3.0159\text{ m}^2$).
* **`scripts/actividad_1_extra_analisis_parametrico.py`**: Análisis paramétrico sobre la proporción entre eslabones ($L_1 / L_2$) manteniendo $L_1 + L_2 = 1.0\text{ m}$, demostrando cómo el caso simétrico ($0.5\text{ m} / 0.5\text{ m}$) elimina la zona central muerta pero introduce auto-colisión con la base fija.

### Resultados de la Actividad 1.1

| Configuración | $q_1$ | $q_2$ | Posición $x$ [m] | Posición $y$ [m] | Orientación $\phi = q_1 + q_2$ |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **A** | $0^\circ$ | $0^\circ$ | `1.0000` | `0.0000` | $0.00^\circ$ |
| **B** | $30^\circ$ | $45^\circ$ | `0.6231` | `0.6864` | $75.00^\circ$ |
| **C** | $60^\circ$ | $-30^\circ$ | `0.6464` | `0.7196` | $30.00^\circ$ |
| **D** | $90^\circ$ | $90^\circ$ | `-0.4000` | `0.6000` | $180.00^\circ$ |

### Evidencias gráficas
| Configuraciones Articulares (Act. 1.1) | Espacio de Trabajo (Act. 1.2) | Proporción de Eslabones (Extra) |
| :---: | :---: | :---: |
| ![Actividad 1.1](parte_1_cinematica_directa/graficas/02_actividad_1_1_configuraciones.png) | ![Actividad 1.2](parte_1_cinematica_directa/graficas/03_actividad_1_2_espacio_trabajo.png) | ![Extra Parte 1](parte_1_cinematica_directa/graficas/04_actividad_1_extra_proporcion_eslabones.png) |

### Análisis técnico (Sección 4.7)
1. **Influencia de cada articulación:** $q_1$ rota rígidamente toda la cadena alrededor de la base modificando $(x, y)$ y la orientación $\phi$ sin alterar el radio $r$; $q_2$ modifica el ángulo relativo entre eslabones, controlando directamente la distancia radial $r$ desde el origen y sumando a la orientación total $\phi$.
2. **Región central inalcanzable:** Al ser $L_1 \neq L_2$, incluso con el brazo completamente plegado ($q_2 = \pm 180^\circ$) el efector final permanece a una distancia mínima $r_{\min} = |L_1 - L_2| = 0.20\text{ m}$ del origen.
3. **Efecto de límites articulares:** Restringir $q_1$ recorta angularmente la corona convirtiéndola en un sector anular; restringir $q_2$ reduce el espesor radial entre $r_{\min}$ y $r_{\max}$.

---

## Parte 2: Cinemática Inversa (`parte_2_cinematica_inversa/`)

### Scripts desarrollados
* **`scripts/cinematica_inversa.py`**: Solución analítica mediante ley de cosenos para las configuraciones **codo abajo** ($q_2 > 0$) y **codo arriba** ($q_2 < 0$), verificada en consola mediante cinemática directa.
* **`scripts/actividad_2_1_soluciones.py`**: Registro de soluciones articulares, posición del codo y comparación de orientación $\phi$ para el punto $P_d = (0.5, 0.5)\text{ m}$.
* **`scripts/actividad_2_2_verificacion.py`**: Evaluación de alcanzabilidad ($|\cos(q_2)| \le 1$) y cálculo del error de posicionamiento $e_p = \sqrt{(x_d - x)^2 + (y_d - y)^2}$ para los puntos **A, B y C**.
* **`scripts/actividad_2_extra_analisis_parametrico.py`**: Barrido radial continuo del objetivo desde $r = 0.10\text{ m}$ hasta $1.15\text{ m}$, mostrando el rechazo fuera de rango y el colapso de las dos ramas en una única solución sobre las fronteras $r_{\min}$ y $r_{\max}$.

### Resultados de las Actividades 2.1 y 2.2

| Punto | Coordenadas $(x_d, y_d)$ | Radio $r$ [m] | $\cos(q_2)$ | Estado | Soluciones $(q_1, q_2)$ | Error $e_p$ [m] |
| :---: | :---: | :---: | :---: | :--- | :--- | :---: |
| **A** | $(0.50, 0.50)\text{ m}$ | `0.7071` | `-0.0417` | **Alcanzable** | Sol. 1 (Codo abajo): $(10.59^\circ, +92.39^\circ)$<br>Sol. 2 (Codo arriba): $(79.41^\circ, -92.39^\circ)$ | $\approx 0$ (`1e-17`) |
| **B** | $(0.95, 0.10)\text{ m}$ | `0.9552` | `+0.8177` | **Alcanzable** | Sol. 1 (Codo abajo): $(-8.24^\circ, +35.15^\circ)$<br>Sol. 2 (Codo arriba): $(20.25^\circ, -35.15^\circ)$ | $\approx 0$ (`1e-17`) |
| **C** | $(1.20, 0.20)\text{ m}$ | `1.2166` | `+2.0000` | **No alcanzable** | Fuera de rango ($|\cos(q_2)| > 1$) | `0.2166` (mínimo) |

### Evidencias gráficas
| Soluciones para $P_d$ (Act. 2.1) | Verificación Puntos A, B y C (Act. 2.2) | Barrido Radial en Fronteras (Extra) |
| :---: | :---: | :---: |
| ![Actividad 2.1](parte_2_cinematica_inversa/graficas/02_actividad_2_1_soluciones.png) | ![Actividad 2.2](parte_2_cinematica_inversa/graficas/03_actividad_2_2_verificacion.png) | ![Extra Parte 2](parte_2_cinematica_inversa/graficas/04_actividad_2_extra_barrido_radial.png) |

### Análisis técnico (Sección 5.7)
1. **Existencia de dos soluciones:** Debido a la paridad de la función coseno ($\cos(+q_2) = \cos(-q_2)$), el segundo eslabón puede articularse simétricamente a ambos lados del vector radial hacia $P_d$, generando las posturas de **codo abajo** y **codo arriba**.
2. **Criterio de alcanzabilidad:** Se verifica analíticamente mediante $|\cos(q_2)| \le 1$, equivalente geométricamente a $r_{\min} \le \sqrt{x_d^2 + y_d^2} \le r_{\max}$.
3. **Criterio de selección:** Se elige la rama que minimice el desplazamiento articular respecto a la postura actual (menor tiempo y consumo energético) y evite colisiones del codo con obstáculos del entorno.

---

## Parte 3: Jacobiano y Singularidades (`parte_3_jacobiano_singularidades/`)

### Scripts desarrollados
* **`scripts/jacobiano.py`**: Cálculo de la matriz Jacobiana de posición $J(q)$ para $q = [30^\circ, 45^\circ]$ ($\det(J) = 0.169706\text{ m}^2$) y trazado de $\det(J) = L_1 L_2 \sin(q_2)$ identificando los ceros en $q_2 = -180^\circ, 0^\circ, +180^\circ$.
* **`scripts/actividad_3_1_configuraciones_singulares.py`**: Representación geométrica de las configuraciones singulares (brazo extendido en $q_2 = 0^\circ$ y plegado en $q_2 = 180^\circ$), señalando la dirección tangencial móvil frente a la dirección radial bloqueada.
* **`scripts/actividad_3_2_jacobiano_animado.py`**: Simulación animada que muestra en tiempo real la alineación de los vectores columna del Jacobiano ($\vec{j}_1$ y $\vec{j}_2$) cuando el determinante cruza por cero.
* **`scripts/actividad_3_extra_velocidades_singulares.py`**: Evaluación de cinemática diferencial inversa ($\dot{q} = J^{-1}\dot{x}$), demostrando cómo las velocidades exigidas a los motores crecen desmedidamente al acercarse a $q_2 = 0^\circ$.

### Evidencias gráficas
| Determinante $\det(J)$ (Base) | Configuraciones Singulares (Act. 3.1) | Saturación de Velocidades (Extra) |
| :---: | :---: | :---: |
| ![Base Parte 3](parte_3_jacobiano_singularidades/graficas/01_jacobiano_determinante_base.png) | ![Actividad 3.1](parte_3_jacobiano_singularidades/graficas/02_actividad_3_1_configuraciones_singulares.png) | ![Extra Parte 3](parte_3_jacobiano_singularidades/graficas/03_actividad_3_extra_velocidades_singulares.png) |

### Análisis técnico (Sección 6.7)
1. **Significado físico del Jacobiano:** Es la transformación lineal que mapea velocidades articulares $\dot{q}$ en velocidades lineales cartesianas $\dot{x} = J(q)\dot{q}$ del efector final.
2. **Determinante nulo ($\det(J) = 0$):** Indica una configuración singular en la que los eslabones quedan alineados ($q_2 = 0^\circ$ o $q_2 = \pm 180^\circ$), las columnas de $J(q)$ son linealmente dependientes y el efector final pierde movilidad instantánea en la dirección radial.
3. **Importancia en planificación:** Al aproximarse a una singularidad, $J^{-1}(q)$ tiende a infinito y exige velocidades articulares físicamente imposibles a los actuadores, provocando vibraciones y pérdida de seguimiento de trayectoria.

---

## Parte 4: Generación de Trayectorias Articulares (`parte_4_generacion_trayectorias/`)

### Scripts desarrollados
* **`scripts/trayectorias.py`**: Generación de trayectorias suaves mediante polinomios de quinto orden (`jtraj`) entre $q_0 = [0^\circ, 0^\circ]$ y $q_f = [60^\circ, -45^\circ]$, comparando automáticamente los perfiles para $T = 5\text{ s}$ y $T = 3\text{ s}$.
* **`scripts/actividad_4_2_trayectoria_cartesiana.py`**: Cálculo del recorrido cartesiano $(x(t), y(t))$ del efector final (longitud de arco $0.7429\text{ m}$) y comparación frente al segmento recto entre inicio y fin ($d = 0.698\text{ m}$, desviación perpendicular máxima de $8.3\text{ cm}$).
* **`scripts/actividad_4_3_trayectoria_animada.py`**: Simulación animada sincronizada entre el movimiento cartesiano del brazo 2R y el perfil de velocidades articulares.
* **`scripts/actividad_4_extra_comparacion_polinomios.py`**: Comparación entre interpolación lineal (1er orden), cúbica (3er orden) y quíntica (5to orden), evidenciando cómo el polinomio de quinto orden elimina discontinuidades en la aceleración.

### Comparación de Tiempos de Movimiento (Actividad 4.1)

| Métrica Cinemática | Art. 1 ($T = 5\text{ s}$) | Art. 1 ($T = 3\text{ s}$) | Art. 2 ($T = 5\text{ s}$) | Art. 2 ($T = 3\text{ s}$) | Variación ($5\text{ s} \to 3\text{ s}$) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Posición inicial / final** | $0.00^\circ \to 60.00^\circ$ | $0.00^\circ \to 60.00^\circ$ | $0.00^\circ \to -45.00^\circ$ | $0.00^\circ \to -45.00^\circ$ | Sin cambio |
| **Velocidad inicial / final** | $0.00^\circ/\text{s}$ | $0.00^\circ/\text{s}$ | $0.00^\circ/\text{s}$ | $0.00^\circ/\text{s}$ | Nula en extremos |
| **Velocidad máxima $|\dot{q}|_{\max}$** | $22.50^\circ/\text{s}$ | **$37.50^\circ/\text{s}$** | $16.88^\circ/\text{s}$ | **$28.13^\circ/\text{s}$** | **+66.7%** ($\propto 1/T$) |
| **Aceleración inicial / final** | $0.00^\circ/\text{s}^2$ | $0.00^\circ/\text{s}^2$ | $0.00^\circ/\text{s}^2$ | $0.00^\circ/\text{s}^2$ | Nula en extremos |
| **Aceleración máxima $|\ddot{q}|_{\max}$** | $13.86^\circ/\text{s}^2$ | **$38.49^\circ/\text{s}^2$** | $10.39^\circ/\text{s}^2$ | **$28.87^\circ/\text{s}^2$** | **+177.8%** ($\propto 1/T^2$) |

### Evidencias gráficas
| Trayectorias $T=5\text{ s}$ (Act. 4.1) | Trayectorias $T=3\text{ s}$ (Act. 4.1) | Trayectoria Cartesiana (Act. 4.2) | Comparación Polinomios (Extra) |
| :---: | :---: | :---: | :---: |
| ![Trayectorias 5s](parte_4_generacion_trayectorias/graficas/01_trayectorias_articulares_5s.png) | ![Trayectorias 3s](parte_4_generacion_trayectorias/graficas/01_trayectorias_articulares_3s.png) | ![Cartesiana](parte_4_generacion_trayectorias/graficas/02_actividad_4_2_trayectoria_cartesiana.png) | ![Polinomios](parte_4_generacion_trayectorias/graficas/03_actividad_4_extra_comparacion_polinomios.png) |

### Análisis técnico (Sección 7.8)
1. **Ventajas del polinomio de quinto orden:** Asegura continuidad en posición, velocidad y aceleración, imponiendo arranque y frenado suaves ($\dot{q}=0$ y $\ddot{q}=0$ en los extremos) sin saltos bruscos (*jerk*) que desgasten los motores.
2. **Escalamiento con el tiempo:** Al reducir la duración $T$, la velocidad pico crece inversamente proporcional a $T$ ($+66.7\%$) y la aceleración pico escala con $1/T^2$ ($+177.8\%$).
3. **Curvatura en el espacio cartesiano:** Debido a la relación trigonométrica no lineal entre las articulaciones rotacionales y las coordenadas $(x, y)$, interpolar suavemente en el espacio articular genera un arco curvo en el plano cartesiano en lugar de una línea recta.

---

## ⚙️ Ejecución de los Scripts

```bash
# Instalar dependencias
pip install numpy matplotlib roboticstoolbox-python

# Ejemplo de ejecución desde la carpeta del Laboratorio 7
python3 parte_1_cinematica_directa/scripts/actividad_1_1_configuraciones.py
```
