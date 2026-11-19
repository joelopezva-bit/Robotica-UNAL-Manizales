import os
import numpy as np
import matplotlib.pyplot as plt

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR 2R Y VELOCIDAD CARTESIANA DESEADA
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

q1_deg = 30.0
q1 = np.deg2rad(q1_deg)

# Velocidad lineal constante que le pedimos al efector final [m/s]
v_cartesiana = np.array([0.10, 0.10])

# Ángulos q2 acercándose progresivamente a la singularidad (q2 = 0°)
angulos_q2_deg = [60.0, 30.0, 10.0, 3.0, 0.5]

# ==============================================================================
# 2. CÁLCULO DE VELOCIDADES ARTICULARES (q_dot = J^-1 * v) EN CONSOLA
# ==============================================================================
print("=" * 92)
print("  ANÁLISIS EXTRA PARTE 3: EXPLOSIÓN DE VELOCIDADES ARTICULARES CERCA DE SINGULARIDAD")
print("=" * 92)
print(f"Modelo: L1 = {L1:.2f} m, L2 = {L2:.2f} m | q1 fijo = {q1_deg:.0f}° | Velocidad pedida: vx={v_cartesiana[0]} m/s, vy={v_cartesiana[1]} m/s")
print("-" * 92)
print(f"{'q2 [°]':>8} | {'det(J) [m²]':>12} | {'Vel. Motor 1 [°/s]':>19} | {'Vel. Motor 2 [°/s]':>19} | {'Estado físico'}")
print("-" * 92)

for q2_d in angulos_q2_deg:
    q2 = np.deg2rad(q2_d)
    J = np.array([
        [-L1 * np.sin(q1) - L2 * np.sin(q1 + q2), -L2 * np.sin(q1 + q2)],
        [ L1 * np.cos(q1) + L2 * np.cos(q1 + q2),  L2 * np.cos(q1 + q2)]
    ])
    det_J = np.linalg.det(J)

    # Cinemática inversa diferencial: q_dot = J^(-1) * v
    q_dot_rad = np.linalg.solve(J, v_cartesiana)
    q_dot_deg = np.rad2deg(q_dot_rad)

    if abs(q_dot_deg[1]) > 180:
        estado = "PELIGRO: Velocidad irreal (saturación)"
    elif abs(q_dot_deg[1]) > 60:
        estado = "Alerta: Esfuerzo articular alto"
    else:
        estado = "Operación normal y segura"

    print(f"{q2_d:>8.1f} | {det_J:>12.5f} | {q_dot_deg[0]:>19.2f} | {q_dot_deg[1]:>19.2f} | {estado}")

print("=" * 92)

# ==============================================================================
# 3. GRÁFICA DUAL: DETERMINANTE VS. VELOCIDADES EXIGIDAS A LOS MOTORES
# ==============================================================================
q2_barrido_deg = np.linspace(0.5, 90.0, 400)
q2_barrido_rad = np.deg2rad(q2_barrido_deg)

det_curva = []
w1_curva = []
w2_curva = []

for q2_r in q2_barrido_rad:
    J = np.array([
        [-L1 * np.sin(q1) - L2 * np.sin(q1 + q2_r), -L2 * np.sin(q1 + q2_r)],
        [ L1 * np.cos(q1) + L2 * np.cos(q1 + q2_r),  L2 * np.cos(q1 + q2_r)]
    ])
    det_curva.append(np.linalg.det(J))
    w = np.rad2deg(np.linalg.solve(J, v_cartesiana))
    w1_curva.append(abs(w[0]))
    w2_curva.append(abs(w[1]))

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.5, 5.8))

# --- PANEL IZQUIERDO: Caída del determinante hacia cero ---
ax1.plot(q2_barrido_deg, det_curva, color="#1f77b4", linewidth=2.6, label=r"$\det(J) = L_1 L_2 \sin(q_2)$")
ax1.axvspan(0, 10, color="#d62728", alpha=0.14, label="Zona crítica cercana a singularidad")
ax1.axhline(0, color="black", linestyle="--", linewidth=1.0)
ax1.set_title("A) Reducción del determinante al acercarse a $q_2 = 0°$", fontsize=11.5, fontweight="bold")
ax1.set_xlabel("Ángulo de la segunda articulación $q_2$ [°]", fontsize=10.5)
ax1.set_ylabel("Determinante $\\det(J)$ [m²]", fontsize=10.5)
ax1.set_xlim(0, 90)
ax1.grid(True, linestyle=":", alpha=0.7)
ax1.legend(loc="upper left", fontsize=8.8, framealpha=0.94)

# --- PANEL DERECHO: Disparo de velocidad en los motores ---
ax2.plot(q2_barrido_deg, w1_curva, color="#2ca02c", linewidth=2.4, label="Velocidad Motor 1 ($|\\dot{q}_1|$)")
ax2.plot(q2_barrido_deg, w2_curva, color="#d62728", linewidth=2.6, linestyle="--", label="Velocidad Motor 2 ($|\\dot{q}_2|$)")
ax2.axvspan(0, 10, color="#d62728", alpha=0.14, label="Zona de saturación de motores")
ax2.set_title("B) Velocidad exigida a los motores para mantener $v = (0.1, 0.1)$ m/s", fontsize=11.5, fontweight="bold")
ax2.set_xlabel("Ángulo de la segunda articulación $q_2$ [°]", fontsize=10.5)
ax2.set_ylabel("Velocidad articular requerida [°/s]", fontsize=10.5)
ax2.set_xlim(0, 90)
ax2.set_ylim(0, 600)
ax2.grid(True, linestyle=":", alpha=0.7)
ax2.legend(loc="upper right", fontsize=8.8, framealpha=0.94)

plt.suptitle("Análisis Extra Parte 3 — Efecto de las Singularidades sobre las Velocidades Articulares",
             fontsize=12.8, fontweight="bold", y=0.97)
plt.tight_layout(rect=[0, 0, 1, 0.93])

# Guardar gráfica en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "03_actividad_3_extra_velocidades_singulares.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada en: {os.path.abspath(ruta_salida)}")

plt.show()
