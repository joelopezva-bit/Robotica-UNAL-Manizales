import os
import numpy as np
import matplotlib.pyplot as plt

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR 2R Y CONFIGURACIONES SINGULARES
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

r_min = abs(L1 - L2)  # 0.20 m
r_max = L1 + L2       # 1.00 m

# Dos configuraciones singulares donde det(J) = L1 * L2 * sin(q2) = 0
configuraciones_singulares = [
    {
        "titulo": "Singularidad 1: Brazo extendido\n($q_1 = 30°$, $q_2 = 0°$)",
        "nombre_tabla": "1. Brazo extendido (frontera r_max)",
        "q1_deg": 30.0,
        "q2_deg": 0.0,
        "color_brazo": "#1f77b4",
        "descripcion": "Eslabones alineados hacia afuera; no puede avanzar más en dirección radial."
    },
    {
        "titulo": "Singularidad 2: Brazo plegado\n($q_1 = 60°$, $q_2 = 180°$)",
        "nombre_tabla": "2. Brazo plegado (frontera r_min)",
        "q1_deg": 60.0,
        "q2_deg": 180.0,
        "color_brazo": "#ff7f0e",
        "descripcion": "Eslabón 2 doblado sobre el 1; no puede acercarse más hacia la base."
    }
]

# ==============================================================================
# 2. CÁLCULO DEL JACOBIANO Y VERIFICACIÓN DE SINGULARIDAD EN CONSOLA
# ==============================================================================
print("=" * 84)
print("  ACTIVIDAD 3.1: ANÁLISIS DE CONFIGURACIONES SINGULARES DEL MANIPULADOR 2R")
print("=" * 84)

resultados = []

for cfg in configuraciones_singulares:
    q1 = np.deg2rad(cfg["q1_deg"])
    q2 = np.deg2rad(cfg["q2_deg"])

    # Posiciones de las articulaciones
    x1 = L1 * np.cos(q1)
    y1 = L1 * np.sin(q1)
    x2 = x1 + L2 * np.cos(q1 + q2)
    y2 = y1 + L2 * np.sin(q1 + q2)

    # Matriz Jacobiana de posición
    J = np.array([
        [-L1 * np.sin(q1) - L2 * np.sin(q1 + q2), -L2 * np.sin(q1 + q2)],
        [ L1 * np.cos(q1) + L2 * np.cos(q1 + q2),  L2 * np.cos(q1 + q2)]
    ])
    det_J = np.linalg.det(J)

    print(f"\n{cfg['nombre_tabla']} -> q = [{cfg['q1_deg']:.0f}°, {cfg['q2_deg']:.0f}°]")
    print(f"  • Posición efector final : ({x2:.4f}, {y2:.4f}) m  (Radio r = {np.hypot(x2, y2):.2f} m)")
    print("  • Jacobiano J(q) [m]     :")
    print(f"      [ {J[0, 0]:9.5f}   {J[0, 1]:9.5f} ]")
    print(f"      [ {J[1, 0]:9.5f}   {J[1, 1]:9.5f} ]")
    print(f"  • Determinante det(J)    : {det_J:.2e} m²  (Columnas linealmente dependientes)")
    print(f"  • Comportamiento físico  : {cfg['descripcion']}")

    resultados.append({
        **cfg,
        "q1": q1,
        "q2": q2,
        "codo": (x1, y1),
        "efector": (x2, y2),
        "J": J,
        "det_J": det_J
    })

print("\n" + "=" * 84)

# ==============================================================================
# 3. REPRESENTACIÓN GRÁFICA DE LAS CONFIGURACIONES SINGULARES
# ==============================================================================
theta = np.linspace(0, 2 * np.pi, 400)
fig, axes = plt.subplots(1, 2, figsize=(14.5, 6.4))

for ax, res in zip(axes, resultados):
    xc, yc = res["codo"]
    xe, ye = res["efector"]
    q1 = res["q1"]

    # Límites del espacio de trabajo
    ax.fill(r_max * np.cos(theta), r_max * np.sin(theta), color="#1f77b4", alpha=0.06)
    ax.fill(r_min * np.cos(theta), r_min * np.sin(theta), color="#7f7f7f", alpha=0.14)
    ax.plot(r_max * np.cos(theta), r_max * np.sin(theta), "k--", linewidth=1.2, alpha=0.6,
            label=f"Límite exterior ($r_{{max}} = {r_max:.2f}$ m)")
    ax.plot(r_min * np.cos(theta), r_min * np.sin(theta), "k:", linewidth=1.2, alpha=0.6,
            label=f"Límite interior ($r_{{min}} = {r_min:.2f}$ m)")

    # Dibujar eslabones L1 y L2
    ax.plot([0, xc], [0, yc], "-", color=res["color_brazo"], linewidth=4.2,
            label=f"Eslabón 1 ($L_1 = {L1}$ m)", zorder=3)
    ax.plot([xc, xe], [yc, ye], "--", color="#9467bd", linewidth=3.0,
            label=f"Eslabón 2 ($L_2 = {L2}$ m)", zorder=4)

    # Articulaciones y base
    ax.scatter([0], [0], color="black", marker="s", s=95, zorder=6, label="Base fija (0, 0)")
    ax.scatter([xc], [yc], color="white", edgecolor=res["color_brazo"], s=85, linewidths=2.0, zorder=5,
               label=f"Codo ({xc:.2f}, {yc:.2f}) m")
    ax.scatter([xe], [ye], color="#d62728", edgecolor="black", s=100, zorder=6,
               label=f"Efector final ({xe:.2f}, {ye:.2f}) m")

    # Vectores unitarios en el efector final:
    # 1) Dirección tangencial (única dirección de velocidad posible)
    tx, ty = -np.sin(q1), np.cos(q1)
    ax.quiver(xe, ye, tx, ty, angles="xy", scale_units="xy", scale=3.2,
              color="#2ca02c", width=0.010, zorder=7,
              label="Movimiento posible (tangencial)")

    # 2) Dirección radial (dirección singular donde se pierde movilidad)
    rx, ry = np.cos(q1), np.sin(q1)
    ax.quiver(xe, ye, rx, ry, angles="xy", scale_units="xy", scale=3.5,
              color="#d62728", width=0.008, alpha=0.75, zorder=7,
              label="Dirección bloqueada (radial)")

    ax.axhline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.5)
    ax.axvline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.5)
    ax.set_title(res["titulo"], fontsize=11.5, fontweight="bold")
    ax.set_xlabel("X [m]", fontsize=10.5)
    ax.set_ylabel("Y [m]", fontsize=10.5)
    ax.axis("equal")
    ax.set_xlim(-1.15, 1.25)
    ax.set_ylim(-1.15, 1.25)
    ax.grid(True, linestyle=":", alpha=0.7)
    ax.legend(loc="lower left", fontsize=8.0, framealpha=0.95)

plt.suptitle("Configuraciones Singulares del Manipulador Plano 2R ($\\det(J) = 0$)",
             fontsize=13, fontweight="bold", y=0.97)
plt.tight_layout(rect=[0, 0, 1, 0.93])

# Guardar gráfica en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "02_actividad_3_1_configuraciones_singulares.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada exitosamente en: {os.path.abspath(ruta_salida)}")

plt.show()
