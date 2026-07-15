import matplotlib.pyplot as plt
import numpy as np

# 1. Configurações restritas de formatação (Largura 16 cm, Fonte 10, Serif)
largura_cm = 16.0
altura_cm = 10.5 # Altura proporcional para acomodar a nova legenda
largura_pol = largura_cm / 2.54
altura_pol = altura_cm / 2.54

plt.rcParams.update({
    'font.size': 10,
    'font.family': 'serif',
    'axes.edgecolor': 'black', # Contorno preto nos eixos
    'axes.linewidth': 1.0
})

# 2. Tempos extraídos do log
t_hover = 7.6
t_land_cmd = 12.7
t_touchdown = 17.0
t_detect = 19.18
t_deadlock = 19.6

# 3. Geração de dados de altitude 
time = np.linspace(0, 25, 500)
altitude = np.zeros_like(time)
for i, t in enumerate(time):
    if t < t_hover:
        altitude[i] = 2.0 * (t / t_hover)
    elif t < t_land_cmd:
        altitude[i] = 2.0
    elif t < t_touchdown:
        altitude[i] = 2.0 - 2.0 * ((t - t_land_cmd) / (t_touchdown - t_land_cmd))
    else:
        altitude[i] = 0.0

# 4. Construção da Figura com proporções exatas
fig, (ax1, ax2) = plt.subplots(
    2, 1, 
    figsize=(largura_pol, altura_pol), 
    sharex=True, 
    gridspec_kw={'height_ratios': [2, 1.2]}
)

# Adiciona um contorno preto ao redor de toda a figura (exigência visual)
fig.patch.set_edgecolor('black')
fig.patch.set_linewidth(1.5)

# --- Subplot 1: Altitude e Marcações Físicas ---
ax1.plot(time, altitude, color='#1f77b4', linewidth=2, label='Physical Altitude (m)')
ax1.axvline(x=t_touchdown, color='gray', linestyle='--', label='Physical Touchdown')
ax1.axvline(x=t_detect, color='#d62728', linestyle='-', linewidth=1.5, label='ROS 2 Detector Triggers')

ax1.set_ylabel('Altitude (m)')
ax1.legend(loc='upper right', frameon=True, edgecolor='black')
ax1.grid(True, linestyle=':', alpha=0.6)

# --- Subplot 2: Descompasso de Estados ---
ax2.set_yticks([0, 1])
ax2.set_yticklabels(['ArduPilot\nlanded_state', 'ROS 2 FSM\nState'])
ax2.set_ylim(-0.8, 2.2) # Aumentado o limite superior para não encostar na legenda do erro

# Barras de estado (agora com legendas vinculadas)
ax2.hlines(y=0, xmin=6.6, xmax=25, color='#ff7f0e', linewidth=8, label='ArduPilot: IN_AIR')
ax2.hlines(y=1, xmin=t_land_cmd, xmax=t_detect, color='#2ca02c', linewidth=8, label='FSM: LAND')
ax2.hlines(y=1, xmin=t_detect, xmax=t_deadlock, color='#9467bd', linewidth=8, label='FSM: RESTART')
ax2.hlines(y=1, xmin=t_deadlock, xmax=25, color='#d62728', linewidth=8, label='FSM: DEADLOCK')

# Marcação do ACK Failed
ax2.plot(19.2, 0.4, marker='X', color='red', markersize=8)
ax2.text(19.2, 0.6, 'ACK FAILED\n(Refuses Disarm)', color='red', fontsize=9, ha='center', va='bottom')

ax2.set_xlabel('Time (s)')
ax2.grid(True, linestyle=':', alpha=0.6, axis='x')

# Configuração da nova legenda para as barras de estado
ax2.legend(
    loc='upper center', 
    bbox_to_anchor=(0.5, -0.40), # Desloca a legenda para baixo do gráfico
    ncol=2, 
    frameon=True, 
    edgecolor='black', 
    fontsize=9
)

plt.tight_layout()

# 5. Salvar em PDF mantendo as dimensões e contornos
plt.savefig(
    'deadlock_state_divergence.pdf', 
    format='pdf', 
    bbox_inches='tight', 
    facecolor=fig.get_facecolor(), 
    edgecolor=fig.get_edgecolor()
)
plt.show()