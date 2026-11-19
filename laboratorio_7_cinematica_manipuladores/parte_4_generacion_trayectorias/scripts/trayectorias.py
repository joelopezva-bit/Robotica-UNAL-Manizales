import os
import numpy as np
import matplotlib.pyplot as plt
from roboticstoolbox.tools.trajectory import jtraj

# ==============================================================================
# 1. CONDICIONES DE SIMULACIÓN (SECCIÓN 7.3 - ACTIVIDAD 4.1)
# ==============================================================================
q0 = np.deg2rad([0, 0])
qf = np.deg2rad([60, -45])

# Tiempos de movimiento solicitados en la Actividad 4.1 (5 s y 3 s)
tiempos_sim = [5.0, 3.0]
resultados = {}

ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)

# ==============================================================================
# 2. GENERACIÓN DE TRAYECTORIAS Y GRÁFICAS PARA T = 5 s Y T = 3 s
# ==============================================================================
for T in tiempos_sim:
    t = np.linspace(0, T, 251)

    # Interpolación polinómica de quinto orden con Robotics Toolbox
    traj = jtraj(q0, qf, t)
    q = traj.q
    qd = traj.qd
    qdd = traj.qdd

    # Conversión a grados para métricas y gráficas
    q_deg = np.rad2deg(q)
    qd_deg = np.rad2deg(qd)
    qdd_deg = np.rad2deg(qdd)

    resultados[T] = {
        "q_ini": q_deg[0],
        "q_fin": q_deg[-1],
        "qd_ini": qd_deg[0],
        "qd_fin": qd_deg[-1],
        "qd_max": np.max(np.abs(qd_deg), axis=0),
        "qdd_ini": qdd_deg[0],
        "qdd_fin": qdd_deg[-1],
        "qdd_max": np.max(np.abs(qdd_deg), axis=0),
    }

    # Gráficas de Posición, Velocidad y Aceleración articular
    fig, axes = plt.subplots(3, 1, figsize=(8.5, 9.0))

    datos = [q_deg, qd_deg, qdd_deg]
    titulos = [
        f"Posiciones articulares (T = {T:.0f} s)",
        f"Velocidades articulares (T = {T:.0f} s)",
        f"Aceleraciones articulares (T = {T:.0f} s)"
    ]
    unidades = [
        "Posición [°]",
        "Velocidad [°/s]",
        "Aceleración [°/s²]"
    ]

    for ax, valores, titulo, unidad in zip(axes, datos, titulos, unidades):
        ax.plot(t, valores[:, 0], color="#1f77b4", linewidth=2.2, label="Articulación 1")
        ax.plot(t, valores[:, 1], color="#ff7f0e", linewidth=2.2, label="Articulación 2")
        ax.axhline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.6)
        ax.set_title(titulo, fontsize=11, fontweight="bold")
        ax.set_xlabel("Tiempo [s]", fontsize=10)
        ax.set_ylabel(unidad, fontsize=10)
        ax.grid(True, linestyle=":", alpha=0.75)
        ax.legend(loc="best", fontsize=9)

    plt.tight_layout()

    nombre_img = f"01_trayectorias_articulares_{int(T)}s.png"
    ruta_salida = os.path.join(ruta_graficas, nombre_img)
    plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")

# ==============================================================================
# 3. IMPRESIÓN DE TABLA COMPARATIVA DE RESULTADOS EN CONSOLA
# ==============================================================================
r5 = resultados[5.0]
r3 = resultados[3.0]

inc_vel_1 = ((r3["qd_max"][0] - r5["qd_max"][0]) / r5["qd_max"][0]) * 100.0
inc_vel_2 = ((r3["qd_max"][1] - r5["qd_max"][1]) / r5["qd_max"][1]) * 100.0
inc_acc_1 = ((r3["qdd_max"][0] - r5["qdd_max"][0]) / r5["qdd_max"][0]) * 100.0
inc_acc_2 = ((r3["qdd_max"][1] - r5["qdd_max"][1]) / r5["qdd_max"][1]) * 100.0

print("=" * 98)
print("  ACTIVIDAD 4.1: TABLA COMPARATIVA DE TRAYECTORIAS ARTICULARES (T = 5 s vs. T = 3 s)")
print("=" * 98)
print(f"{'Métrica Cinemática':<28} | {'Art. 1 (5s)':>11} | {'Art. 1 (3s)':>11} | {'Art. 2 (5s)':>11} | {'Art. 2 (3s)':>11} | {'Variación':>10}")
print("-" * 98)
print(f"{'Posición inicial q(0) [°]':<28} | {r5['q_ini'][0]:>11.2f} | {r3['q_ini'][0]:>11.2f} | {r5['q_ini'][1]:>11.2f} | {r3['q_ini'][1]:>11.2f} | {'Sin cambio':>10}")
print(f"{'Posición final q(T) [°]':<28} | {r5['q_fin'][0]:>11.2f} | {r3['q_fin'][0]:>11.2f} | {r5['q_fin'][1]:>11.2f} | {r3['q_fin'][1]:>11.2f} | {'Sin cambio':>10}")
print("-" * 98)
print(f"{'Velocidad inicial [°/s]':<28} | {r5['qd_ini'][0]:>11.4f} | {r3['qd_ini'][0]:>11.4f} | {r5['qd_ini'][1]:>11.4f} | {r3['qd_ini'][1]:>11.4f} | {'Nula':>10}")
print(f"{'Velocidad final [°/s]':<28} | {r5['qd_fin'][0]:>11.4f} | {r3['qd_fin'][0]:>11.4f} | {r5['qd_fin'][1]:>11.4f} | {r3['qd_fin'][1]:>11.4f} | {'Nula':>10}")
print(f"{'Velocidad máxima |qd| [°/s]':<28} | {r5['qd_max'][0]:>11.2f} | {r3['qd_max'][0]:>11.2f} | {r5['qd_max'][1]:>11.2f} | {r3['qd_max'][1]:>11.2f} | {f'+{inc_vel_1:.1f}%':>10}")
print("-" * 98)
print(f"{'Aceleración inicial [°/s²]':<28} | {r5['qdd_ini'][0]:>11.4f} | {r3['qdd_ini'][0]:>11.4f} | {r5['qdd_ini'][1]:>11.4f} | {r3['qdd_ini'][1]:>11.4f} | {'Nula':>10}")
print(f"{'Aceleración final [°/s²]':<28} | {r5['qdd_fin'][0]:>11.4f} | {r3['qdd_fin'][0]:>11.4f} | {r5['qdd_fin'][1]:>11.4f} | {r3['qdd_fin'][1]:>11.4f} | {'Nula':>10}")
print(f"{'Aceleración máxima |qdd|':<28} | {r5['qdd_max'][0]:>11.2f} | {r3['qdd_max'][0]:>11.2f} | {r5['qdd_max'][1]:>11.2f} | {r3['qdd_max'][1]:>11.2f} | {f'+{inc_acc_1:.1f}%':>10}")
print("=" * 98)
print("[OK] Gráficas guardadas en ../graficas/01_trayectorias_articulares_5s.png y _3s.png")

plt.show()
