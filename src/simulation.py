"""
simulation.py
=============

Simulação do projeto de Compensador de Avanço de Fase via Lugar Geométrico
das Raízes (LGR) para controle de posição de junta robótica (motor DC).

Projeto
-------
Planta (motor DC + carga, posição angular):

    G(s) = Kt / [ s * (R*J*s + R*b + Kt*Ke) ]
         = 5 / [ s * (s + 5.5) ]

Compensador de avanço de fase (zero cancela o polo lento da planta):

    C(s) = Kc * (s + zc) / (s + pc)
         = 28.8 * (s + 19.2) / (s + 5.5)

Requisitos de desempenho (malha fechada, resposta à referência):
    - Sobresinal (Mp)            < 5%
    - Tempo de assentamento (Ts) < 1.5 s
    - Polo dominante desejado: sd = -9.6 ± j7.2  (zeta ~= 0.8, wn ~= 12 rad/s)

Este script gera:
    1. Lugar Geométrico das Raízes (LGR) da planta sem e com compensação
    2. Diagrama de Bode da malha aberta compensada, com Margem de Ganho (GM)
       e Margem de Fase (PM)
    3. Resposta ao degrau unitário em malha fechada (referência)
    4. Resposta a um distúrbio de torque em degrau na entrada da planta
       (rejeição de distúrbio)

Todas as figuras são salvas em ../figures/ e um resumo numérico é impresso
no terminal.

Dependências: numpy, matplotlib, control  (pip install -r requirements.txt)
"""

import os
import numpy as np
import matplotlib.pyplot as plt
import control as ct

# ---------------------------------------------------------------------------
# 0. Configuração
# ---------------------------------------------------------------------------

FIG_DIR = os.path.join(os.path.dirname(__file__), "..", "figures")
os.makedirs(FIG_DIR, exist_ok=True)


def savefig(fig, name):
    path = os.path.join(FIG_DIR, name)
    fig.savefig(path, dpi=150, bbox_inches="tight")
    print(f"[figura salva] {path}")


# ---------------------------------------------------------------------------
# 1. Modelagem da planta
# ---------------------------------------------------------------------------

# Parâmetros físicos do motor DC + junta
R = 2.0    # Ohm  - resistência de armadura
Kt = 0.1   # N.m/A - constante de torque
Ke = 0.1   # V.s/rad - constante contra-eletromotriz
J = 0.01   # kg.m^2 - inércia da junta
b = 0.05   # N.m.s/rad - atrito viscoso

RJ = R * J
Rb = R * b
KtKe = Kt * Ke

# G(s) = Theta(s)/Va(s) = Kt / [ s*(RJ s + Rb + Kt Ke) ]
num_G = [Kt / RJ]
den_G = [1, (Rb + KtKe) / RJ, 0]  # s*(s + (Rb+KtKe)/RJ) -> s^2 + a*s
G = ct.tf(num_G, den_G)
print("Planta G(s):")
print(G)

# ---------------------------------------------------------------------------
# 2. Compensador de avanço de fase (projetado via LGR)
# ---------------------------------------------------------------------------

Kc = 28.8
zc = 5.5    # zero do compensador (cancela o polo lento da planta em s=-5.5)
pc = 19.2   # polo do compensador (mais rápido, garante ação de avanço)

# C(s) = Kc * (s + zc) / (s + pc)
C = ct.tf([Kc, Kc * zc], [1, pc])
print("\nCompensador C(s):")
print(C)

# Malha aberta compensada: L(s) = C(s) * G(s)
L = ct.series(C, G)
print("\nMalha aberta compensada L(s) = C(s)*G(s):")
print(L)

# Malha aberta NÃO compensada (apenas a planta), para comparação no LGR
L_uncompensated = G

# ---------------------------------------------------------------------------
# 3. Lugar Geométrico das Raízes (LGR)
# ---------------------------------------------------------------------------

fig1, ax1 = plt.subplots(figsize=(8, 6))
ct.root_locus(L_uncompensated, ax=ax1, plot=True, grid=True)
ax1.set_title("LGR - Planta sem compensação")
savefig(fig1, "01_lgr_planta_sem_compensacao.png")

fig2, ax2 = plt.subplots(figsize=(8, 6))
ct.root_locus(L, ax=ax2, plot=True, grid=True)
ax2.set_title("LGR - Sistema compensado (planta + compensador de avanço)")
savefig(fig2, "02_lgr_sistema_compensado.png")

# Polo dominante desejado, para referência visual
sd = complex(-9.6, 7.2)
print(f"\nPolo dominante desejado: sd = {sd}")

# ---------------------------------------------------------------------------
# 4. Diagrama de Bode + Margens de Ganho e de Fase
# ---------------------------------------------------------------------------

gm, pm, wg, wp = ct.margin(L)
gm_db = 20 * np.log10(gm) if gm not in (None, np.inf) else np.inf

print("\n--- Margens de estabilidade (malha aberta compensada L(s)) ---")
print(f"Margem de Ganho (GM): {gm_db:.2f} dB em w = {wg:.3f} rad/s" if np.isfinite(gm_db)
      else "Margem de Ganho: infinita (sistema sem cruzamento de fase em -180°)")
print(f"Margem de Fase  (PM): {pm:.2f} graus em w = {wp:.3f} rad/s")

fig3, axes3 = plt.subplots(2, 1, figsize=(8, 7), sharex=True)
mag, phase, omega = ct.frequency_response(L)
ct.bode_plot(L, ax=axes3, dB=True, deg=True, margins=True,
             title="Diagrama de Bode - Malha aberta compensada L(s)")
savefig(fig3, "03_bode_margens.png")

# ---------------------------------------------------------------------------
# 5. Resposta ao degrau unitário (referência) em malha fechada
# ---------------------------------------------------------------------------

# Malha fechada com realimentação unitária: T(s) = L(s) / (1 + L(s))
T = ct.feedback(L, 1)

t_step, y_step = ct.step_response(T, T=np.linspace(0, 1.3, 2000))

# Métricas de desempenho via control.step_info
info = ct.step_info(T, T=t_step)
Mp = info["Overshoot"]
Ts = info["SettlingTime"]

print("\n--- Desempenho em malha fechada (resposta ao degrau) ---")
print(f"Sobresinal (Mp):              {Mp:.2f} %")
print(f"Tempo de assentamento (Ts):    {Ts:.3f} s")
print(f"Tempo de subida:               {info['RiseTime']:.3f} s")
print(f"Valor final:                   {info['SteadyStateValue']:.4f}")

fig4, ax4 = plt.subplots(figsize=(8, 5))
ax4.plot(t_step, y_step, label="Resposta ao degrau")
ax4.axhline(1.0, color="r", linestyle="--", label="Referência")
ax4.set_xlabel("Tempo (s)")
ax4.set_ylabel("Posição (rad)")
ax4.set_title("Resposta ao degrau unitário do sistema compensado")
ax4.grid(True)
ax4.legend()
savefig(fig4, "04_resposta_degrau.png")

# ---------------------------------------------------------------------------
# 6. Rejeição de distúrbio (degrau de torque na entrada da planta)
# ---------------------------------------------------------------------------

# Malha fechada da perturbação para a saída: Y(s)/D(s) = G(s) / (1 + C(s)G(s))
# (distúrbio entra somado à saída do compensador, na entrada da planta)
S_disturbance = ct.feedback(G, C)  # G / (1 + G*C), com C no caminho de retorno

t_dist, y_dist = ct.step_response(S_disturbance, T=np.linspace(0, 1.3, 2000))

fig5, ax5 = plt.subplots(figsize=(8, 5))
ax5.plot(t_dist, y_dist, label="Rejeição de Distúrbio")
ax5.set_xlabel("Tempo (s)")
ax5.set_ylabel("Posição (rad)")
ax5.set_title("Resposta a um distúrbio de torque (degrau) - sistema compensado")
ax5.grid(True)
ax5.legend()
savefig(fig5, "05_rejeicao_disturbio.png")

# ---------------------------------------------------------------------------
# 7. Esforço do atuador (sinal de controle) para o degrau de referência
# ---------------------------------------------------------------------------

# Sinal de controle: U(s)/R(s) = C(s) / (1 + C(s)G(s))
U_ref = ct.feedback(C, G)
t_u, u = ct.step_response(U_ref, T=np.linspace(0, 1.3, 2000))

fig6, ax6 = plt.subplots(figsize=(8, 5))
ax6.plot(t_u, u, label="Sinal de controle u(t)")
ax6.set_xlabel("Tempo (s)")
ax6.set_ylabel("Tensão (V)")
ax6.set_title("Esforço do atuador para entrada de referência em degrau")
ax6.grid(True)
ax6.legend()
savefig(fig6, "06_esforco_atuador.png")

print(f"\nPico de tensão do atuador: {np.max(np.abs(u)):.2f} V (em t = {t_u[np.argmax(np.abs(u))]:.3f} s)")

# ---------------------------------------------------------------------------
# Resumo final
# ---------------------------------------------------------------------------

print("\n================ RESUMO ================")
print(f"G(s) = {Kt/RJ:.3f} / [s*(s + {(Rb+KtKe)/RJ:.3f})]")
print(f"C(s) = {Kc} * (s + {zc}) / (s + {pc})")
print(f"Mp = {Mp:.2f} %  (req: < 5%)")
print(f"Ts = {Ts:.3f} s  (req: < 1.5 s)")
print(f"PM = {pm:.2f} graus")
print(f"GM = {gm_db:.2f} dB" if np.isfinite(gm_db) else "GM = infinita")
print("==========================================")

plt.show()
