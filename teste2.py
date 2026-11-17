"""
SIMULAÇÃO FINAL DEFINITIVA - CONTROLE PREDITIVO E ESTÁVEL
=========================================================
- Correção do Bug de Look-ahead (não corta mais a curva)
- PID sem Derivativo (elimina o chattering de velocidade)
- Supervisor calibrado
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
    
        # PID com Derivada da Medição
    Kp, Ki, Kd = 1.5, 0.3, 0.1  # Kd pequeno e seguro
    
    # Ganhos equilibrados
    k1, k2 = 2.0, 3.0             
    
    Ts = 0.02
    T_total = 45.0

    # EKF
    sigma_enc_s = 0.02    
    sigma_enc_th = 0.05   
    Q_base = np.diag([0.0001**2, 0.0001**2, 0.001**2]) 
    R_meas = np.diag([0.05**2, 0.08**2]) 

class Track:
    def __init__(self, W=0.22):
        self.W = W
        vertices = np.array([
            [-0.80, -0.80],
            [ 0.80, -0.80],
            [ 0.80,  0.80],
            [-0.80,  0.80],
        ])
        half_width = self.W / 2
        self.Xc, self.Yc = self._gen_circuit(vertices, corner_radius=half_width)
        self.N = len(self.Xc)

        dxs = np.diff(self.Xc, append=self.Xc[0])
        dys = np.diff(self.Yc, append=self.Yc[0])
        ds = np.sqrt(dxs**2 + dys**2)
        self.s = np.concatenate([[0], np.cumsum(ds)])[:-1]

        ds_mean = np.mean(ds)
        self.dXc = (np.roll(self.Xc, -1) - np.roll(self.Xc, 1)) / (2 * ds_mean)
        self.dYc = (np.roll(self.Yc, -1) - np.roll(self.Yc, 1)) / (2 * ds_mean)
        self.ddXc = (np.roll(self.Xc, -1) - 2*self.Xc + np.roll(self.Xc, 1)) / ds_mean**2
        self.ddYc = (np.roll(self.Yc, -1) - 2*self.Yc + np.roll(self.Yc, 1)) / ds_mean**2
        norm = np.sqrt(self.dXc**2 + self.dYc**2)
        self.Tx, self.Ty = self.dXc/norm, self.dYc/norm
        self.Nx, self.Ny = -self.Ty, self.Tx
        self.kappa = (self.dXc*self.ddYc - self.dYc*self.ddXc) / norm**3

        outer = self._offset_vertices(vertices, -half_width)
        inner = self._offset_vertices(vertices, half_width)
        self.X_esq, self.Y_esq = self._gen_circuit(outer, corner_radius=0)
        self.X_dir, self.Y_dir = self._gen_circuit(inner, corner_radius=0)
        self.X_esq = np.append(self.X_esq, self.X_esq[0])
        self.Y_esq = np.append(self.Y_esq, self.Y_esq[0])
        self.X_dir = np.append(self.X_dir, self.X_dir[0])
        self.Y_dir = np.append(self.Y_dir, self.Y_dir[0])

        step = max(1, len(self.X_esq) // 400)
        self.walls = []
        x1, y1 = self.X_esq[::step], self.Y_esq[::step]
        x2, y2 = np.roll(x1, -1), np.roll(y1, -1)
        self.walls.append((x1, y1, x2, y2))
        x1, y1 = self.X_dir[::step], self.Y_dir[::step]
        x2, y2 = np.roll(x1, -1), np.roll(y1, -1)
        self.walls.append((x1, y1, x2, y2))

    def _offset_vertices(self, vertices, offset):
        shifted = []
        count = len(vertices)
        for i, vertex in enumerate(vertices):
            incoming = vertices[i] - vertices[i - 1]
            outgoing = vertices[(i + 1) % count] - vertex
            incoming /= np.linalg.norm(incoming)
            outgoing /= np.linalg.norm(outgoing)
            normal_in = np.array([-incoming[1], incoming[0]])
            normal_out = np.array([-outgoing[1], outgoing[0]])
            shifted.append(
                vertex + offset * (normal_in + normal_out)
                / (1 + np.dot(incoming, outgoing))
            )
        return np.asarray(shifted)

    def _gen_circuit(self, vertices, corner_radius, spacing=0.01):
        points = []
        count = len(vertices)
        for i, vertex in enumerate(vertices):
            previous = vertices[i - 1]
            following = vertices[(i + 1) % count]
            incoming = (vertex - previous) / np.linalg.norm(vertex - previous)
            outgoing = (following - vertex) / np.linalg.norm(following - vertex)

            entry = vertex - corner_radius*incoming
            exit = vertex + corner_radius*outgoing
            if corner_radius:
                turn = np.arctan2(
                    incoming[0]*outgoing[1] - incoming[1]*outgoing[0],
                    np.dot(incoming, outgoing),
                )
                center = entry + np.sign(turn)*corner_radius*np.array([-incoming[1], incoming[0]])
                start_angle = np.arctan2(entry[1] - center[1], entry[0] - center[0])
                arc_steps = max(2, int(np.ceil(abs(turn)*corner_radius / spacing)))
                angles = start_angle + np.linspace(0, turn, arc_steps + 1)
                arc = np.column_stack((
                    center[0] + corner_radius*np.cos(angles),
                    center[1] + corner_radius*np.sin(angles),
                ))
                points.extend(arc if i == 0 else arc[1:])
            else:
                entry, exit = vertex, vertex

            next_vertex = following
            next_entry = next_vertex - corner_radius*outgoing
            segment_length = np.linalg.norm(next_entry - exit)
            segment_steps = max(1, int(np.ceil(segment_length / spacing)))
            points.extend(
                exit + (next_entry - exit)*fraction
                for fraction in np.linspace(0, 1, segment_steps + 1)[1:]
            )

        points = np.asarray(points[:-1])
        return points[:, 0], points[:, 1]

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
    
    v_curva_max = 0.15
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
        
        # --- NOVOS ESTADOS PARA O PID DE FÁBRICA ---
        self.v_med_filt = np.zeros(2)      # Estado do Filtro Passa-Baixa
        self.prev_v_med_filt = np.zeros(2) # Para a Derivada da Medição
        
    def pid_wheel(self, v_des, v_med, dt, idx):
        # 1. FILTRO PASSA-BAIXA (Filtra o ruído do encoder)
        # Alpha = 0.3 significa que 30% do valor novo entra, 70% do antigo fica
        alpha_lpf = 0.3
        self.v_med_filt[idx] = alpha_lpf * v_med + (1 - alpha_lpf) * self.v_med_filt[idx]
        
        # 2. ERRO
        e = v_des - self.v_med_filt[idx]
        
        # 3. INTEGRAL (com Anti-Windup)
        self.int_e[idx] = np.clip(self.int_e[idx] + e * dt, -0.5, 0.5)
        
        # 4. DERIVADA DA MEDIÇÃO (Derivative on Measurement)
        # A derivada é calculada sobre a velocidade filtrada (evita os picos do setpoint)
        der_med = (self.v_med_filt[idx] - self.prev_v_med_filt[idx]) / dt if dt > 0 else 0
        self.prev_v_med_filt[idx] = self.v_med_filt[idx]
        
        # 5. LEI DE CONTROLE PID
        # Nota o sinal NEGATIVO no Kd, pois estamos derivando a medição, não o erro.
        u = v_des + (P.Kp * e) + (P.Ki * self.int_e[idx]) - (P.Kd * der_med)
        
        return u
        
    def lyapunov(self, e_lat, psi, kappa, v):
        sinc = np.sinc(psi / np.pi)
        omega_raw = (kappa * v * np.cos(psi) - P.k1 * v * sinc * e_lat - P.k2 * psi)
        
        alpha_filtro = 0.2 
        self.omega_filt = alpha_filtro * omega_raw + (1 - alpha_filtro) * self.omega_filt
        
        return np.clip(self.omega_filt, -2.0, 2.0)

def run():
    np.random.seed(42) 
    track = Track()
    v_opt = velocity_profile(track)
    ctrl = CascadeController()

    x_t, y_t, th_t = track.Xc[0], track.Yc[0], np.arctan2(track.Ty[0], track.Tx[0])
    v_wheel_t = np.array([0.0, 0.0])
    
    x_e, y_e, th_e = x_t, y_t, th_t  
    P_mat = np.eye(3) * 0.01         
    
    phi, phi_dir = 0.0, 1
    i_prev = 0

    hist = {k: [] for k in ['t','x_t','y_t','x_e','y_e','v','v_opt','v_des','e_lat','psi','colidiu']}
    n = int(P.T_total / P.Ts)

    for k in range(n):
        t = k * P.Ts
        
        i_s = track.nearest_index(x_e, y_e, i_prev, window=100)
        i_prev = i_s
        
        # 1. CÁLCULO DO ERRO NO PONTO ATUAL (Evita cortar a curva)
        dx = x_e - track.Xc[i_s]
        dy = y_e - track.Yc[i_s]
        e_lat = dx * track.Nx[i_s] + dy * track.Ny[i_s]
        
        # 2. ÂNGULO APONTANDO PARA O PONTO FUTURO (Look-ahead de 11 cm)
        lookahead_dist = 0.11
        lookahead_idx = int(lookahead_dist / (track.s[1] - track.s[0]))
        i_target = (i_s + lookahead_idx) % track.N
        angle_target = np.arctan2(track.Yc[i_target] - y_e, track.Xc[i_target] - x_e)
        psi = th_e - angle_target
        psi = np.arctan2(np.sin(psi), np.cos(psi))

        # 3. VELOCIDADE E SUPERVISOR
        v_opt_atual = v_opt[i_s] # Pega a velocidade no ponto atual, não no futuro
        
        e_limite = (track.W / 2) - P.R_robo
        e_critico = 0.04
        
        if abs(e_lat) > e_critico:
            fator_seguranca = max(0.2, 1.0 - (abs(e_lat) - e_critico) / (e_limite - e_critico))
        else:
            fator_seguranca = 1.0
            
        v_des = v_opt_atual * fator_seguranca
        v_des = max(v_des, P.v_min)

        omega = ctrl.lyapunov(e_lat, psi, track.kappa[i_s], v_des)

        vE_des = np.clip(v_des - P.b/2 * omega, 0.0, P.v_max)
        vD_des = np.clip(v_des + P.b/2 * omega, 0.0, P.v_max)

        uE = ctrl.pid_wheel(vE_des, v_wheel_t[0], P.Ts, 0)
        uD = ctrl.pid_wheel(vD_des, v_wheel_t[1], P.Ts, 1)
        
        if vE_des == 0 or vE_des == P.v_max: ctrl.int_e[0] *= 0.9
        if vD_des == 0 or vD_des == P.v_max: ctrl.int_e[1] *= 0.9

        v_wheel_t[0] = np.clip(v_wheel_t[0] + (uE - v_wheel_t[0]) * P.Ts / P.tau_m, 0, P.v_max)
        v_wheel_t[1] = np.clip(v_wheel_t[1] + (uD - v_wheel_t[1]) * P.Ts / P.tau_m, 0, P.v_max)

        v_t = (v_wheel_t[0] + v_wheel_t[1]) / 2
        w_t = (v_wheel_t[1] - v_wheel_t[0]) / P.b

        x_t += v_t * np.cos(th_t) * P.Ts
        y_t += v_t * np.sin(th_t) * P.Ts
        th_t += w_t * P.Ts
        th_t = np.arctan2(np.sin(th_t), np.cos(th_t))

        # Colisão
        dx_f = x_t - track.Xc[i_s]
        dy_f = y_t - track.Yc[i_s]
        e_lat_t = dx_f * track.Nx[i_s] + dy_f * track.Ny[i_s]
        limite_fisico = (track.W / 2) - P.R_robo
        colidiu = False
        if abs(e_lat_t) > limite_fisico:
            colidiu = True
            x_t = track.Xc[i_s] + np.sign(e_lat_t)*(limite_fisico-0.01) * track.Nx[i_s]
            y_t = track.Yc[i_s] + np.sign(e_lat_t)*(limite_fisico-0.01) * track.Ny[i_s]

        # EKF
        phi += phi_dir * P.phi_rate * P.Ts
        if phi >= P.phi_max: phi, phi_dir = P.phi_max, -1
        if phi <= -P.phi_max: phi, phi_dir = -P.phi_max, 1
        
        z_lat = e_lat_t + np.random.randn() * 0.01
        z_psi = (th_t - np.arctan2(track.Ty[i_s], track.Tx[i_s])) + np.random.randn() * 0.02
        z_psi = np.arctan2(np.sin(z_psi), np.cos(z_psi))

        ds_enc = v_t * P.Ts + np.random.randn() * (P.sigma_enc_s * abs(v_t * P.Ts) + 0.001)
        dth_enc = w_t * P.Ts + np.random.randn() * (P.sigma_enc_th * abs(w_t * P.Ts) + 0.002)

        x_pred = x_e + ds_enc * np.cos(th_e + dth_enc/2)
        y_pred = y_e + ds_enc * np.sin(th_e + dth_enc/2)
        th_pred = th_e + dth_enc
        
        F = np.array([
            [1, 0, -ds_enc * np.sin(th_e + dth_enc/2)],
            [0, 1,  ds_enc * np.cos(th_e + dth_enc/2)],
            [0, 0, 1]
        ])
        Q = P.Q_base + np.diag([(0.1*abs(ds_enc))**2, (0.1*abs(ds_enc))**2, (0.1*abs(dth_enc))**2])
        P_pred = F @ P_mat @ F.T + Q

        e_lat_pred = (x_pred - track.Xc[i_s])*track.Nx[i_s] + (y_pred - track.Yc[i_s])*track.Ny[i_s]
        psi_pred = th_pred - np.arctan2(track.Ty[i_s], track.Tx[i_s])
        psi_pred = np.arctan2(np.sin(psi_pred), np.cos(psi_pred))

        y_innov = np.array([z_lat - e_lat_pred, z_psi - psi_pred])
        y_innov[1] = np.arctan2(np.sin(y_innov[1]), np.cos(y_innov[1]))

        H = np.array([
            [track.Nx[i_s], track.Ny[i_s], 0],
            [0, 0, 1]
        ])

        S = H @ P_pred @ H.T + P.R_meas
        K = P_pred @ H.T @ np.linalg.inv(S)

        if np.linalg.norm(y_innov) < 0.5:
            x_e = x_pred + K[0,0]*y_innov[0] + K[0,1]*y_innov[1]
            y_e = y_pred + K[1,0]*y_innov[0] + K[1,1]*y_innov[1]
            th_e = th_pred + K[2,0]*y_innov[0] + K[2,1]*y_innov[1]
            th_e = np.arctan2(np.sin(th_e), np.cos(th_e))
            P_mat = (np.eye(3) - K @ H) @ P_pred
        else:
            x_e, y_e, th_e = x_pred, y_pred, th_pred
            P_mat = P_pred

        vals = [t, x_t, y_t, x_e, y_e, v_t, v_opt_atual, v_des, e_lat, psi, colidiu]
        for kk, vv in zip(hist.keys(), vals):
            hist[kk].append(vv)

    return track, hist, v_opt

def animate(track, hist, v_opt):
    fig = plt.figure(figsize=(15, 8.5))
    gs = GridSpec(2, 3, figure=fig, height_ratios=[3, 1.2])
    ax_t = fig.add_subplot(gs[0, :])
    ax_v = fig.add_subplot(gs[1, 0])
    ax_e = fig.add_subplot(gs[1, 1])
    ax_err = fig.add_subplot(gs[1, 2])

    ax_t.plot(track.X_esq, track.Y_esq, 'k-', lw=2)
    ax_t.plot(track.X_dir, track.Y_dir, 'k-', lw=2)
    ax_t.plot(track.Xc, track.Yc, 'b--', lw=0.8, alpha=0.4, label='Linha Média')
    ax_t.set_aspect('equal'); ax_t.grid(alpha=0.3)
    ax_t.legend(loc='upper right')

    body_t = Circle((0,0), P.R_robo, fc='lime', ec='k', alpha=0.7, zorder=5, label='Real')
    body_e = Circle((0,0), P.R_robo, fc='orange', ec='k', alpha=0.7, ls='--', zorder=4, label='EKF')
    trail_t = Line2D([], [], color='green', lw=1, alpha=0.5, zorder=2)
    trail_e = Line2D([], [], color='orange', lw=1, alpha=0.5, ls='--', zorder=2)
    
    ax_t.add_patch(body_t); ax_t.add_patch(body_e)
    ax_t.add_line(trail_t); ax_t.add_line(trail_e)

    step = 3
    frames = range(0, len(hist['t']), step)

    def update(i):
        k = min(i, len(hist['t'])-1)
        xt, yt = hist['x_t'][k], hist['y_t'][k]
        xe, ye = hist['x_e'][k], hist['y_e'][k]

        body_t.center = (xt, yt)
        body_e.center = (xe, ye)
        
        trail_t.set_data(hist['x_t'][:k+1], hist['y_t'][:k+1])
        trail_e.set_data(hist['x_e'][:k+1], hist['y_e'][:k+1])

        dist_err = np.hypot(xt-xe, yt-ye) * 100
        ax_t.set_title(f't={hist["t"][k]:.1f}s | Erro EKF={dist_err:.1f} cm', color='black')

        ax_v.clear()
        ax_v.plot(track.s, v_opt*1000, 'r--', lw=1, alpha=0.5, label='Ideal')
        ax_v.plot(hist['t'][:k+1], np.array(hist['v'][:k+1])*1000, 'b-', lw=1.5)
        ax_v.set_ylabel('v [mm/s]'); ax_v.legend(fontsize=8); ax_v.grid(alpha=0.3)

        ax_e.clear()
        ax_e.plot(hist['t'][:k+1], 100*np.array(hist['e_lat'][:k+1]), 'g-')
        ax_e.axhline(y=100*((track.W/2)-P.R_robo), color='r', ls=':')
        ax_e.axhline(y=-100*((track.W/2)-P.R_robo), color='r', ls=':')
        ax_e.set_ylabel('Erro Lateral [cm]'); ax_e.grid(alpha=0.3)

        ax_err.clear()
        err_hist = np.hypot(np.array(hist['x_t'][:k+1]) - np.array(hist['x_e'][:k+1]), 
                            np.array(hist['y_t'][:k+1]) - np.array(hist['y_e'][:k+1])) * 100
        ax_err.plot(hist['t'][:k+1], err_hist, 'r-')
        ax_err.set_ylabel('Erro EKF [cm]'); ax_err.grid(alpha=0.3)

        return body_t, body_e, trail_t, trail_e

    anim = FuncAnimation(fig, update, frames=frames, interval=50, blit=False, repeat=False)
    plt.tight_layout()
    plt.show()
    return anim

if __name__ == '__main__':
    print("Rodando...")
    track, hist, v_opt = run()
    animate(track, hist, v_opt)