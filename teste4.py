"""
SIMULAÇÃO - PURE PURSUIT + SUPERVISOR + TOF (VERSÃO FINAL)
==========================================================
- Controle suave com filtro LPF e Derivada da Medição (DoM)
- Look-ahead corrigido
- Sensores ToF simulados para visualização
"""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle
from matplotlib.lines import Line2D
from matplotlib.gridspec import GridSpec

class P:
    R_robo = 0.050
    b = 0.080
    D_roda = 0.043
    v_max = 300/60 * np.pi * D_roda   # ≈ 0.675 m/s
    tau_m = 0.040
    v_min = 0.08 * v_max
    d_max = 4.0
    sigma_d = 0.005
    R_scan = 0.060
    phi_max = np.pi / 2
    phi_rate = np.pi / 1.5
    mu_s = 0.7
    g = 9.81
    a_lat_max = mu_s * g
    a_max = 3.0
    a_brake = 5.0
    
    # Ganhos ajustados com LPF e DoM
    Kp, Ki, Kd = 1.5, 0.3, 0.08
    k1, k2 = 2.0, 3.0 
    
    Ts = 0.02
    T_total = 11.0

class Track:
    def __init__(self, W=0.22):
        self.W = W
        L_ext, H_ext, R_ext = 2.4, 1.4, 0.30
        L_int, H_int, R_int = L_ext - 2*W, H_ext - 2*W, R_ext - W
        L_med, H_med, R_med = (L_ext + L_int)/2, (H_ext + H_int)/2, (R_ext + R_int)/2

        X_ext, Y_ext = self._gen_rect(L_ext, H_ext, R_ext, endpoint=True)
        X_int, Y_int = self._gen_rect(L_int, H_int, R_int, endpoint=True)
        X_c, Y_c = self._gen_rect(L_med, H_med, R_med, endpoint=False)

        def smooth(arr, window=10):
            kernel = np.ones(window) / window
            arr_padded = np.pad(arr, (window//2, window//2), mode='wrap')
            return np.convolve(arr_padded, kernel, mode='valid')
        
        self.Xc = smooth(X_c, window=15)
        self.Yc = smooth(Y_c, window=15)
        self.N = len(self.Xc)

        dxs = np.diff(self.Xc, append=self.Xc[0])
        dys = np.diff(self.Yc, append=self.Yc[0])
        ds = np.sqrt(dxs**2 + dys**2)
        self.s = np.concatenate([[0], np.cumsum(ds)])[:-1]

        self.dXc = np.gradient(self.Xc, self.s, edge_order=2)
        self.dYc = np.gradient(self.Yc, self.s, edge_order=2)
        self.ddXc = np.gradient(self.dXc, self.s, edge_order=2)
        self.ddYc = np.gradient(self.dYc, self.s, edge_order=2)
        norm = np.sqrt(self.dXc**2 + self.dYc**2)
        self.Tx, self.Ty = self.dXc/norm, self.dYc/norm
        self.Nx, self.Ny = -self.Ty, self.Tx
        self.kappa = (self.dXc*self.ddYc - self.dYc*self.ddXc) / norm**3

        self.X_esq, self.Y_esq = X_ext, Y_ext
        self.X_dir, self.Y_dir = X_int, Y_int

        step = max(1, len(self.X_esq) // 400)
        self.walls = []
        x1, y1 = self.X_esq[::step], self.Y_esq[::step]
        x2, y2 = np.roll(x1, -1), np.roll(y1, -1)
        self.walls.append((x1, y1, x2, y2))
        x1, y1 = self.X_dir[::step], self.Y_dir[::step]
        x2, y2 = np.roll(x1, -1), np.roll(y1, -1)
        self.walls.append((x1, y1, x2, y2))

    def _gen_rect(self, L, H, R, n_edge=40, n_corner=15, endpoint=False):
        pts = []
        hw, hh = L / 2, H / 2
        for x in np.linspace(-hw + R, hw - R, n_edge, endpoint=False): pts.append([x, -hh])
        for t in np.linspace(-np.pi/2, 0, n_corner, endpoint=False): pts.append([hw - R + R*np.cos(t), -hh + R + R*np.sin(t)])
        for y in np.linspace(-hh + R, hh - R, n_edge, endpoint=False): pts.append([hw, y])
        for t in np.linspace(0, np.pi/2, n_corner, endpoint=False): pts.append([hw - R + R*np.cos(t), hh - R + R*np.sin(t)])
        for x in np.linspace(hw - R, -hw + R, n_edge, endpoint=False): pts.append([x, hh])
        for t in np.linspace(np.pi/2, np.pi, n_corner, endpoint=False): pts.append([-hw + R + R*np.cos(t), hh - R + R*np.sin(t)])
        for y in np.linspace(hh - R, -hh + R, n_edge, endpoint=False): pts.append([-hw, y])
        for t in np.linspace(np.pi, 3*np.pi/2, n_corner, endpoint=False): pts.append([-hw + R + R*np.cos(t), -hh + R + R*np.sin(t)])
        if endpoint: pts.append(pts[0])
        pts = np.array(pts)
        return pts[:, 0], pts[:, 1]

    def ray_cast(self, x, y, angle):
        xs = x + P.R_scan * np.cos(angle)
        ys = y + P.R_scan * np.sin(angle)
        ux, uy = np.cos(angle), np.sin(angle)
        d_min = P.d_max
        for (x1, y1, x2, y2) in self.walls:
            dx, dy = x2 - x1, y2 - y1
            den = ux * dy - uy * dx
            valid = np.abs(den) > 1e-9
            if not np.any(valid): continue
            t = np.where(valid, ((x1-xs)*dy - (y1-ys)*dx) / np.where(valid, den, 1), np.inf)
            u = np.where(valid, ((x1-xs)*uy - (y1-ys)*ux) / np.where(valid, den, 1), -1)
            mask = (t > 0) & (u >= 0) & (u <= 1) & valid
            if np.any(mask): d_min = min(d_min, np.min(t[mask]))
        return min(d_min, P.d_max)

    def nearest_index(self, x, y, i_prev, window=100):
        N = self.N
        offsets = np.arange(0, window)
        idx_window = (i_prev + offsets) % N
        dx = self.Xc[idx_window] - x
        dy = self.Yc[idx_window] - y
        dist2 = dx**2 + dy**2
        best_local_idx = np.argmin(dist2)
        return idx_window[best_local_idx]

def velocity_profile(track, alpha=0.4):
    N = track.N
    ds = np.diff(track.s, append=track.s[-1] + (track.s[1]-track.s[0]))
    with np.errstate(divide='ignore'):
        v_lat = np.where(np.abs(track.kappa) > 1e-5, np.sqrt(alpha * P.a_lat_max / np.abs(track.kappa)), P.v_max)
    
    v_curva_max = 0.40 
    v_lat = np.where(np.abs(track.kappa) > 1.0, np.minimum(v_lat, v_curva_max), v_lat)
    v_lat = np.minimum(v_lat, P.v_max)
    
    v_b = v_lat.copy()
    for _ in range(2):
        for i in range(N-2, -1, -1):
            v_b[i] = min(v_b[i], np.sqrt(max(0.01, v_b[(i+1) % N]**2 + 2*P.a_brake*ds[i])))
    v_f = v_lat.copy()
    for _ in range(2):
        for i in range(1, N):
            v_f[i] = min(v_f[i], np.sqrt(v_f[i-1]**2 + 2*P.a_max*ds[i-1]))
    v_opt = np.minimum(np.minimum(v_lat, v_b), v_f)
    return np.maximum(v_opt, P.v_min)

class CascadeController:
    def __init__(self):
        self.int_e = np.zeros(2)
        self.prev_e = np.zeros(2)
        self.omega_filt = 0.0 
        self.v_med_filt = np.zeros(2)
        self.prev_v_med_filt = np.zeros(2)
        
    def pid_wheel(self, v_des, v_med, dt, idx):
        # Filtro Passa-Baixa (LPF)
        alpha_lpf = 0.3
        self.v_med_filt[idx] = alpha_lpf * v_med + (1 - alpha_lpf) * self.v_med_filt[idx]
        
        e = v_des - self.v_med_filt[idx]
        self.int_e[idx] = np.clip(self.int_e[idx] + e * dt, -0.5, 0.5)
        
        # Derivada da Medição (DoM)
        der_med = (self.v_med_filt[idx] - self.prev_v_med_filt[idx]) / dt if dt > 0 else 0
        self.prev_v_med_filt[idx] = self.v_med_filt[idx]
        
        return v_des + P.Kp * e + P.Ki * self.int_e[idx] - P.Kd * der_med
        
    def lyapunov(self, e_lat, psi, kappa, v):
        sinc = np.sinc(psi / np.pi)
        omega_raw = (kappa * v * np.cos(psi) - P.k1 * v * sinc * e_lat - P.k2 * psi)
        
        # Filtro de direção
        alpha_filtro = 0.2 
        self.omega_filt = alpha_filtro * omega_raw + (1 - alpha_filtro) * self.omega_filt
        
        return np.clip(self.omega_filt, -2.0, 2.0)

def run():
    np.random.seed(7)
    track = Track()
    v_opt = velocity_profile(track)
    ctrl = CascadeController()

    x, y = track.Xc[0], track.Yc[0]
    theta = np.arctan2(track.Ty[0], track.Tx[0])
    v_wheel = np.array([0.0, 0.0])
    phi, phi_dir = 0.0, 1
    i_prev = 0

    hist = {k: [] for k in ['t','x','y','theta','s','v','v_opt','v_des','e_lat','psi','phi','d1','d2','collided']}
    n = int(P.T_total / P.Ts)

    for k in range(n):
        t = k * P.Ts
        
        # 1. Ponto atual e futuro
        i_s = track.nearest_index(x, y, i_prev, window=100)
        i_prev = i_s
        
        lookahead_dist = 0.11 # Ajustado
        lookahead_idx = int(lookahead_dist / (track.s[1] - track.s[0]))
        i_target = (i_s + lookahead_idx) % track.N

        # 2. Erro lateral no ponto ATUAL (Evita cortar a curva)
        dx_t = x - track.Xc[i_s]
        dy_t = y - track.Yc[i_s]
        e_lat = dx_t * track.Nx[i_s] + dy_t * track.Ny[i_s]
        
        # 3. Ângulo no ponto FUTURO
        angle_target = np.arctan2(track.Yc[i_target] - y, track.Xc[i_target] - x)
        psi = theta - angle_target
        psi = np.arctan2(np.sin(psi), np.cos(psi))

        # 4. Freio preditivo
        idx_freio = int(0.15 / (track.s[1] - track.s[0]))
        i_freio = (i_s + idx_freio) % track.N
        v_opt_atual = v_opt[i_s]
        v_brake = v_opt[i_freio]
        v_base = min(v_opt_atual, v_brake)

        # 5. Supervisor brando
        e_limite = (track.W / 2) - P.R_robo
        e_critico = 0.04 # 4 cm
        if abs(e_lat) > e_critico:
            fator_seguranca = max(0.2, 1.0 - (abs(e_lat) - e_critico) / (e_limite - e_critico))
        else:
            fator_seguranca = 1.0
            
        v_des = v_base * fator_seguranca
        v_des = max(v_des, 0.15)

        omega = ctrl.lyapunov(e_lat, psi, track.kappa[i_s], v_des)

        # Anti-ré
        vE_des = np.clip(v_des - P.b/2 * omega, 0.0, P.v_max)
        vD_des = np.clip(v_des + P.b/2 * omega, 0.0, P.v_max)

        uE = ctrl.pid_wheel(vE_des, v_wheel[0], P.Ts, 0)
        uD = ctrl.pid_wheel(vD_des, v_wheel[1], P.Ts, 1)
        
        if vE_des == 0 or vE_des == P.v_max: ctrl.int_e[0] *= 0.9
        if vD_des == 0 or vD_des == P.v_max: ctrl.int_e[1] *= 0.9

        v_wheel[0] = np.clip(v_wheel[0] + (uE - v_wheel[0]) * P.Ts / P.tau_m, 0, P.v_max)
        v_wheel[1] = np.clip(v_wheel[1] + (uD - v_wheel[1]) * P.Ts / P.tau_m, 0, P.v_max)

        v = (v_wheel[0] + v_wheel[1]) / 2
        w = (v_wheel[1] - v_wheel[0]) / P.b

        x += v * np.cos(theta) * P.Ts
        y += v * np.sin(theta) * P.Ts
        theta += w * P.Ts
        theta = np.arctan2(np.sin(theta), np.cos(theta))

        # Colisão física
        dx_f = x - track.Xc[i_s]
        dy_f = y - track.Yc[i_s]
        e_lat_t = dx_f * track.Nx[i_s] + dy_f * track.Ny[i_s]
        limite_fisico = (track.W / 2) - P.R_robo
        colidiu = False
        if abs(e_lat_t) > limite_fisico:
            colidiu = True
            x = track.Xc[i_s] + np.sign(e_lat_t)*(limite_fisico-0.01) * track.Nx[i_s]
            y = track.Yc[i_s] + np.sign(e_lat_t)*(limite_fisico-0.01) * track.Ny[i_s]

        # ToF (Visualização)
        phi += phi_dir * P.phi_rate * P.Ts
        if phi >= P.phi_max: phi, phi_dir = P.phi_max, -1
        if phi <= -P.phi_max: phi, phi_dir = -P.phi_max, 1

        d1 = track.ray_cast(x, y, theta + phi) + np.random.randn() * P.sigma_d
        d2 = track.ray_cast(x, y, theta + phi + np.pi) + np.random.randn() * P.sigma_d
        d1 = max(0.03, d1)
        d2 = max(0.03, d2)

        for kk, vv in zip(hist.keys(), [t, x, y, theta, track.s[i_s], v, v_opt_atual, v_des, e_lat, psi, phi, d1, d2, colidiu]):
            hist[kk].append(vv)

    return track, hist, v_opt

def animate(track, hist, v_opt):
    fig = plt.figure(figsize=(15, 8.5))
    gs = GridSpec(2, 3, figure=fig, height_ratios=[3, 1.2])
    ax_t = fig.add_subplot(gs[0, :])
    ax_v = fig.add_subplot(gs[1, 0])
    ax_e = fig.add_subplot(gs[1, 1])
    ax_d = fig.add_subplot(gs[1, 2])

    ax_t.plot(track.X_esq, track.Y_esq, 'k-', lw=2)
    ax_t.plot(track.X_dir, track.Y_dir, 'k-', lw=2)
    ax_t.plot(track.Xc, track.Yc, 'b--', lw=0.8, alpha=0.4, label='Linha Média')
    ax_t.set_aspect('equal'); ax_t.grid(alpha=0.3)
    ax_t.set_xlabel('X [m]'); ax_t.set_ylabel('Y [m]')
    ax_t.legend(loc='upper right')

    body = Circle((0,0), P.R_robo, fc='orange', ec='k', zorder=5)
    head = Circle((0,0), P.R_scan, fc='none', ec='gray', ls='--', lw=0.5, zorder=4)
    dline = Line2D([], [], color='red', lw=2, zorder=6)
    r1 = Line2D([], [], color='cyan', lw=1.2, zorder=3)
    r2 = Line2D([], [], color='magenta', lw=1.2, zorder=3)
    trail = Line2D([], [], color='blue', lw=1, alpha=0.5, zorder=2)
    for a in [body, head, dline, r1, r2, trail]:
        if isinstance(a, Circle): ax_t.add_patch(a)
        else: ax_t.add_line(a)

    step = 3
    frames = range(0, len(hist['t']), step)

    def update(i):
        k = min(i, len(hist['t'])-1)
        x, y, th = hist['x'][k], hist['y'][k], hist['theta'][k]
        phi, d1, d2 = hist['phi'][k], hist['d1'][k], hist['d2'][k]
        colidiu = hist['collided'][k]

        body.set_facecolor('red' if colidiu else 'orange')
        body.center = (x, y)
        head.center = (x, y)
        dline.set_data([x, x+1.6*P.R_robo*np.cos(th)], [y, y+1.6*P.R_robo*np.sin(th)])

        xs1 = x + P.R_scan*np.cos(th+phi); ys1 = y + P.R_scan*np.sin(th+phi)
        r1.set_data([xs1, xs1+d1*np.cos(th+phi)], [ys1, ys1+d1*np.sin(th+phi)])
        a2 = th + phi + np.pi
        xs2 = x + P.R_scan*np.cos(a2); ys2 = y + P.R_scan*np.sin(a2)
        r2.set_data([xs2, xs2+d2*np.cos(a2)], [ys2, ys2+d2*np.sin(a2)])

        trail.set_data(hist['x'][:k+1], hist['y'][:k+1])
        status = " ⚠️" if colidiu else ""
        ax_t.set_title(f't={hist["t"][k]:.1f}s | v={hist["v"][k]*1000:.0f}mm/s | v_des={hist["v_des"][k]*1000:.0f}mm/s | e_lat={100*hist["e_lat"][k]:.1f}cm{status}', color='red' if colidiu else 'black')

        ax_v.clear()
        ax_v.plot(track.s, v_opt*1000, 'r--', lw=1, alpha=0.5, label='v_opt (Ideal)')
        ax_v.plot(hist['s'][:k+1], np.array(hist['v_des'][:k+1])*1000, 'k:', lw=2, label='v_des (Com Segurança)')
        ax_v.plot(hist['s'][:k+1], np.array(hist['v'][:k+1])*1000, 'b-', lw=1.5, label='v (Real)')
        ax_v.set_xlabel('s [m]'); ax_v.set_ylabel('v [mm/s]')
        ax_v.set_ylim(0, P.v_max*1200); ax_v.grid(alpha=0.3); ax_v.legend(fontsize=8)

        ax_e.clear()
        ax_e.plot(hist['t'][:k+1], 100*np.array(hist['e_lat'][:k+1]), 'g-', label='e_lat')
        ax_e.plot(hist['t'][:k+1], np.rad2deg(hist['psi'][:k+1]), 'm-', label='ψ')
        ax_e.axhline(y=100*((track.W/2)-P.R_robo), color='r', ls=':', label='Limite')
        ax_e.axhline(y=-100*((track.W/2)-P.R_robo), color='r', ls=':')
        ax_e.set_xlabel('t [s]'); ax_e.set_ylabel('Erro')
        ax_e.set_ylim(-15, 15); ax_e.grid(alpha=0.3); ax_e.legend(fontsize=8)

        ax_d.clear()
        ax_d.plot(hist['t'][:k+1], hist['d1'][:k+1], 'c-', label='d₁')
        ax_d.plot(hist['t'][:k+1], hist['d2'][:k+1], 'm-', label='d₂')
        ax_d.set_xlabel('t [s]'); ax_d.set_ylabel('Dist [m]')
        ax_d.set_ylim(0, P.d_max); ax_d.grid(alpha=0.3); ax_d.legend(fontsize=8)

        return body, head, dline, r1, r2, trail

    anim = FuncAnimation(fig, update, frames=frames, interval=50, blit=False, repeat=False)
    plt.tight_layout()
    plt.show()
    return anim

if __name__ == '__main__':
    print("=" * 65)
    print("SIMULAÇÃO COM SENSORES TOF E CONTROLE SUAVE")
    print("=" * 65)
    track, hist, v_opt = run()
    colisoes = sum(hist['collided'])
    print(f"⏱️  Tempo simulado:         {hist['t'][-1]:.1f} s")
    print(f"💥 Colisões:               {colisoes} frames ({100*colisoes/len(hist['t']):.1f}%)")
    print(f"📏 Erro lateral máximo:    {100*np.max(np.abs(hist['e_lat'])):.2f} cm")
    animate(track, hist, v_opt)