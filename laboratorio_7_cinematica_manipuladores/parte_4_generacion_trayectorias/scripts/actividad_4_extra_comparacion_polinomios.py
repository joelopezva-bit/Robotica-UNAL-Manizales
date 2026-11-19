import os
import numpy as np
import matplotlib.pyplot as plt

# ==============================================================================
# 1. PARÁMETROS DE PRUEBA (ARTICULACIÓN 1: 0° -> 60° EN T = 5 s)
# ==============================================================================
q0_deg = 0.0
qf_deg = 60.0
dq = qf_deg - q0_deg  # Desplazamiento total = 60°
T = 5.0               # Tiempo total [s]

t = np.linspace(0, T, 500)
tau = t / T           # Tiempo normalizado en [0, 1]

# ==============================================================================
# 2. CÁLCULO DE LOS TRES PERFILES DE INTERPOLACIÓN
# ==============================================================================
# A) Interpolación Lineal (1er orden): s(tau) = tau
q_lin = q0_deg + dq * tau
qd_lin = np.full_like(t, dq / T)
qd_lin[0], qd_lin[-1] = 0.0, 0.0  # Salto instantáneo en los extremos
qdd_lin = np.zeros_like(t)        # Aceleración nula en tramo, infinita en extremos

# B) Polinomio Cúbico (3er orden): s(tau) = 3*tau^2 - 2*tau^3
q_cub = q0_deg + dq * (3 * tau**2 - 2 * tau**3)
qd_cub = (dq / T) * (6 * tau - 6 * tau**2)
qdd_cub = (dq / T**2) * (6 - 12 * tau)

# C) Polinomio Quíntico (5to orden - jtraj): s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5
q_qui = q0_deg + dq * (10 * tau**3 - 15 * tau**4 + 6 * tau**5)
qd_qui = (dq / T) * (30 * tau**2 - 60 * tau**3 + 30 * tau**4)
qdd_qui = (dq / T**2) * (60 * tau - 180 * tau**2 + 120 * tau**3)

# ==============================================================================
# 3. TABLA COMPARATIVA EN CONSOLA
# ==============================================================================
print("=" * 94)
print("  ANÁLISIS EXTRA PARTE 4: COMPARACIÓN DE PERFILES DE INTERPOLACIÓN (q1: 0° -> 60°, T = 5 s)")
print("=" * 94)
print(f"{'Tipo de Interpolación':<26} | {'Vel. Arranque':>14} | {'Vel. Máx [°/s]':>14} | {'Acel. Arranque':>15} | {'Comportamiento'}")
print("-" * 94)
print(f"{'1. Lineal (1er orden)':<26} | {'Salto a 12.0°/s':>14} | {dq/T:>14.2f} | {'Impulso (∞)':>15} | {'Golpe brusco al iniciar'}")
print(f"{'2. Cúbica (3er orden)':<26} | {'0.00 °/s':>14} | {np.max(qd_cub):>14.2f} | {'Salto 14.4°/s²':>15} | {'Vel. suave, salto en acel.'}")
print(f"{'3. Quíntica (5to - jtraj)':<26} | {'0.00 °/s':>14} | {np.max(qd_qui):>14.2f} | {'0.00 °/s²':>15} | {'Totalmente suave (sin saltos)'}")
print("=" * 94)

# ==============================================================================
# 4. GRÁFICA COMPARATIVA (POSICIÓN, VELOCIDAD Y ACELERACIÓN)
# ==============================================================================
fig, axes = plt.subplots(3, 1, figsize=(9.5, 9.2))

# --- SUBPLOT 1: Posición ---
axes[0].plot(t, q_lin, ":", color="#7f7f7f", linewidth=2.0, label="1. Lineal (1er orden)")
axes[0].plot(t, q_cub, "--", color="#ff7f0e", linewidth=2.2, label="2. Polinomio cúbico (3er orden)")
axes[0].plot(t, q_qui, "-", color="#1f77b4", linewidth=2.6, label="3. Polinomio quíntico (5to orden - jtraj)")
axes[0].set_title("A) Posición articular $q_1(t)$", fontsize=11, fontweight="bold")
axes[0].set_ylabel("Posición [°]", fontsize=10)
axes[0].grid(True, linestyle=":", alpha=0.75)
axes[0].legend(loc="lower right", fontsize=8.8, framealpha=0.95)

# --- SUBPLOT 2: Velocidad ---
axes[1].plot(t, qd_lin, ":", color="#7f7f7f", linewidth=2.0, label="Lineal: salto instantáneo a 12 °/s")
axes[1].plot(t, qd_cub, "--", color="#ff7f0e", linewidth=2.2, label="Cúbica: arranque suave (0 °/s)")
axes[1].plot(t, qd_qui, "-", color="#1f77b4", linewidth=2.6, label="Quíntica (jtraj): arranque suave (0 °/s)")
axes[1].axhline(0, color="black", linewidth=0.8, alpha=0.5)
axes[1].set_title("B) Velocidad articular $\\dot{q}_1(t)$", fontsize=11, fontweight="bold")
axes[1].set_ylabel("Velocidad [°/s]", fontsize=10)
axes[1].grid(True, linestyle=":", alpha=0.75)
axes[1].legend(loc="upper right", fontsize=8.8, framealpha=0.95)

# --- SUBPLOT 3: Aceleración ---
# Para el cúbico incluimos los saltos verticales en t=0 y t=T para visualizar la discontinuidad
t_cub_step = np.concatenate(([0.0], t, [T]))
qdd_cub_step = np.concatenate(([0.0], qdd_cub, [0.0]))

axes[2].plot(t, qdd_lin, ":", color="#7f7f7f", linewidth=1.8, label="Lineal: 0 en tramo (picos infinitos en extremos)")
axes[2].plot(t_cub_step, qdd_cub_step, "--", color="#ff7f0e", linewidth=2.2,
             label="Cúbica: salto brusco de ±14.4 °/s² en extremos")
axes[2].plot(t, qdd_qui, "-", color="#1f77b4", linewidth=2.6,
             label="Quíntica (jtraj): inicia y termina en 0 °/s²")
axes[2].axhline(0, color="black", linewidth=0.8, alpha=0.5)

# Anotación señalando la ventaja clave en el arranque
axes[2].annotate("Salto brusco en 3er orden\n(exige torque instantáneo)",
                 xy=(0.02, 14.4), xytext=(0.75, 11.2),
                 arrowprops=dict(arrowstyle="->", color="#d95f02", lw=1.3),
                 fontsize=8.8, fontweight="bold", color="#b24700")

axes[2].set_title("C) Aceleración articular $\\ddot{q}_1(t)$ — Ventaja del 5to orden", fontsize=11, fontweight="bold")
axes[2].set_xlabel("Tiempo [s]", fontsize=10.5)
axes[2].set_ylabel("Aceleración [°/s²]", fontsize=10)
axes[2].set_ylim(-18, 18)
axes[2].grid(True, linestyle=":", alpha=0.75)
axes[2].legend(loc="lower left", fontsize=8.5, framealpha=0.95)

plt.suptitle("Análisis Extra Parte 4 — ¿Por qué usar interpolación de 5to orden (jtraj)?",
             fontsize=12.5, fontweight="bold", y=0.98)
plt.tight_layout(rect=[0, 0, 1, 0.95])

# Guardar gráfica automáticamente en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "03_actividad_4_extra_comparacion_polinomios.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada exitosamente en: {os.path.abspath(ruta_salida)}")

plt.show()
