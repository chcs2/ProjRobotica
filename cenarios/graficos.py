import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from cinematica.controle import QDOT_MAX, Q_MIN, Q_MAX

def figura_tres_paineis(L, titulo, arquivo, instantes=(), limites=True):
    """L: dict com t, q, qdot_med, p_des, p_med, v_des, v_med, w, smin.
    instantes: lista de (tempo, rótulo) marcados nos três painéis."""
    t = L['t']
    fig, ax = plt.subplots(5, 1, figsize=(10, 14), sharex=True)
    for i in range(6):
        ax[0].plot(t, L['q'][:, i], label=f'q{i+1}')
        ax[1].plot(t, L['qdot_med'][:, i], label=f'q̇{i+1}')
    if limites:
        for a, lim in ((ax[0], (Q_MIN, Q_MAX)), (ax[1], (-QDOT_MAX[0], QDOT_MAX[0]))):
            a.axhline(lim[0], color='k', ls='--', lw=1, label='limites')
            a.axhline(lim[1], color='k', ls='--', lw=1)
    ax[0].set_ylabel('q [rad]'); ax[1].set_ylabel('q̇ [rad/s] (medida)')
    ax[0].set_title('Painel 1 - Juntas')
    for c, nome in enumerate('xyz'):
        ax[2].plot(t, L['p_des'][:, c], '--', color=f'C{c}', label=f'{nome} desejado')
        ax[2].plot(t, L['p_med'][:, c], '-', color=f'C{c}', label=f'{nome} realizado')
    ax[2].set_ylabel('posição [m]'); ax[2].set_title('Painel 2 - Efetuador')
    ax[3].plot(t, np.linalg.norm(L['v_des'], axis=1), 'k--', label='‖v‖ desejada')
    ax[3].plot(t, np.linalg.norm(L['v_med'], axis=1), 'C3-', label='‖v‖ realizada')
    ax[3].set_ylabel('‖v‖ [m/s]')
    ax3b = ax[3].twinx()
    ax3b.plot(t, 1000*np.linalg.norm(L['p_des'] - L['p_med'], axis=1), 'C2-', lw=1, label='‖e‖ (medido)')
    ax3b.set_ylabel('‖e‖ [mm]')
    h1, l1 = ax[3].get_legend_handles_labels(); h2, l2 = ax3b.get_legend_handles_labels()
    ax[3].legend(h1 + h2, l1 + l2, fontsize=8, loc='upper right')
    ax[4].plot(t, L['w'], 'C0-', label='w')
    ax[4].set_ylabel('w'); ax[4].set_title('Painel 3 - Manipulabilidade')
    ax4b = ax[4].twinx(); ax4b.plot(t, L['smin'], 'C1-', label='σ_min'); ax4b.set_ylabel('σ_min')
    h1, l1 = ax[4].get_legend_handles_labels(); h2, l2 = ax4b.get_legend_handles_labels()
    ax[4].legend(h1 + h2, l1 + l2, fontsize=8, loc='upper right')
    ax[4].set_xlabel('tempo [s]')
    for a in ax[:3]: a.legend(fontsize=7, ncol=3, loc='upper right')
    for a in ax:
        a.grid(alpha=0.3)
        for tc, rot in instantes:
            a.axvline(tc, color='gray', ls=':', lw=1.2)
    for tc, rot in instantes:
        ax[0].text(tc, ax[0].get_ylim()[1], rot, fontsize=7, rotation=90, va='top', ha='right')
    fig.suptitle(titulo)
    plt.tight_layout(); plt.savefig(arquivo, dpi=130); plt.close(fig)