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
    phi_rate = np.pi / 0.75
    mu_s = 0.7
    g = 9.81
    a_lat_max = mu_s * g
    a_max = 3.0
    a_brake = 5.0
    pwm_max = 255
    tb6612_stby = True
    tb6612_supply_voltage = 6.0
    motor_nominal_voltage = 6.0
    tb6612_voltage_drop = 0.5
    motor_dead_zone_pwm = 6
    motor_coast_tau = 0.15

    # Sensores simulados do BMI160
    sigma_gyro = 0.01
    bias_gyro = 0.005
    sigma_accel = 0.1
    accel_collision_threshold = 5.0
    impact_speed_factor = 0.5
    impact_supervisor_duration = 0.5
    tof_history_samples = 150
    tof_view_radius = 0.5
    tof_side_min_angle = np.deg2rad(85)
    tof_side_max_age = 1.6
    tof_clearance_filter = 0.35
    tof_stop_distance = 0.025
    tof_slow_distance = 0.12
    tof_turn_stop_distance = 0.015
    tof_turn_slow_distance = 0.06
    
        # PID com Derivada da Medição
    Kp, Ki, Kd = 1.5, 0.3, 0.1  # Kd pequeno e seguro
    
    # Ganhos equilibrados
    k1, k2 = 2.0, 3.0             
    
    Ts = 0.02
    T_total = 45.0

    # EKF
    sigma_enc_s = 0.02
    Q_base = np.diag([0.0001**2, 0.0001**2, 0.001**2]) 
    R_meas = np.diag([0.05**2, 0.08**2]) 

class TB6612FNG:
    def __init__(self, standby=None):
        self.standby = P.tb6612_stby if standby is None else standby
        self.voltage_scale = max(
            0.0,
            (P.tb6612_supply_voltage - P.tb6612_voltage_drop)
            / P.motor_nominal_voltage,
        )

    def step(self, speed_command, speed_current, dt):
        if not self.standby or speed_command == 0:
            speed_next = speed_current * max(0.0, 1.0 - dt / P.motor_coast_tau)
            return speed_next, 0, 0

        direction = 1 if speed_command > 0 else -1
        pwm = int(np.clip(
            round(abs(speed_command) / P.v_max * P.pwm_max),
            0,
            P.pwm_max,
        ))
        if pwm < P.motor_dead_zone_pwm:
            speed_next = speed_current * max(0.0, 1.0 - dt / P.motor_coast_tau)
            return speed_next, 0, 0

        speed_target = direction * (pwm / P.pwm_max) * P.v_max * self.voltage_scale
        speed_next = speed_current + (speed_target - speed_current) * dt / P.tau_m
        return np.clip(speed_next, -P.v_max, P.v_max), direction, pwm

class Track:
    def __init__(self, W=0.22):
        self.W = W
        vertices = np.array([
            [-0.90, -0.60],
            [ 0.90, -0.60],
            [ 0.90, -0.20],
            [-0.90, -0.20],
            [-0.90,  0.20],
            [ 0.90,  0.20],
            [ 0.90,  0.60],
            [-0.90,  0.60],
            [-1.25,  0.60],
            [-1.25, -0.60],
        ])
        half_width = self.W / 2
        self.Xc, self.Yc = self._gen_closed_path(vertices, corner_radius=half_width)
        self.N = len(self.Xc)

        ds = np.hypot(
            np.roll(self.Xc, -1) - self.Xc,
            np.roll(self.Yc, -1) - self.Yc,
        )
        self.s = np.concatenate(([0.0], np.cumsum(ds[:-1])))

        ds_mean = np.mean(ds)
        self.dXc = (np.roll(self.Xc, -1) - np.roll(self.Xc, 1)) / (2 * ds_mean)
        self.dYc = (np.roll(self.Yc, -1) - np.roll(self.Yc, 1)) / (2 * ds_mean)
        self.ddXc = (np.roll(self.Xc, -1) - 2*self.Xc + np.roll(self.Xc, 1)) / ds_mean**2
        self.ddYc = (np.roll(self.Yc, -1) - 2*self.Yc + np.roll(self.Yc, 1)) / ds_mean**2
        norm = np.sqrt(self.dXc**2 + self.dYc**2)
        self.Tx, self.Ty = self.dXc/norm, self.dYc/norm
        self.Nx, self.Ny = -self.Ty, self.Tx
        self.kappa = (self.dXc*self.ddYc - self.dYc*self.ddXc) / norm**3

        left, right = self._offset_vertices(vertices, half_width)
        self.X_esq, self.Y_esq = self._sample_closed_polyline(left)
        self.X_dir, self.Y_dir = self._sample_closed_polyline(right)
        self.walls = [
            self._closed_wall_segments(self.X_esq, self.Y_esq),
            self._closed_wall_segments(self.X_dir, self.Y_dir),
        ]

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
        shifted = np.asarray(shifted)
        return shifted, 2*vertices - shifted

    def _sample_closed_polyline(self, vertices, spacing=0.01):
        points = []
        for start, end in zip(vertices, np.roll(vertices, -1, axis=0)):
            steps = max(1, int(np.ceil(np.linalg.norm(end - start) / spacing)))
            points.extend(
                start + (end - start)*fraction
                for fraction in np.linspace(0, 1, steps, endpoint=False)
            )
        points = np.asarray(points)
        return points[:, 0], points[:, 1]

    def _closed_wall_segments(self, x, y):
        return x, y, np.roll(x, -1), np.roll(y, -1)

    def _gen_closed_path(self, vertices, corner_radius, spacing=0.01):
        points = []
        count = len(vertices)
        corners = []
        for i in range(count):
            vertex = vertices[i]
            previous = vertices[i - 1]
            following = vertices[(i + 1) % count]
            incoming = (vertex - previous) / np.linalg.norm(vertex - previous)
            outgoing = (following - vertex) / np.linalg.norm(following - vertex)
            turn = np.arctan2(
                incoming[0]*outgoing[1] - incoming[1]*outgoing[0],
                np.dot(incoming, outgoing),
            )
            if abs(turn) < 1e-8:
                corners.append((vertex, vertex, np.array([vertex])))
                continue

            entry = vertex - corner_radius*incoming
            exit = vertex + corner_radius*outgoing
            center = entry + corner_radius*outgoing
            start_angle = np.arctan2(entry[1] - center[1], entry[0] - center[0])
            arc_steps = max(2, int(np.ceil(abs(turn)*corner_radius / spacing)))
            angles = start_angle + np.linspace(0, turn, arc_steps + 1)
            arc = np.column_stack((
                center[0] + corner_radius*np.cos(angles),
                center[1] + corner_radius*np.sin(angles),
            ))
            corners.append((entry, exit, arc))

        points.append(corners[0][0])
        for i, (_, exit, arc) in enumerate(corners):
            points.extend(arc[1:])
            next_entry = corners[(i + 1) % count][0]
            segment_length = np.linalg.norm(next_entry - exit)
            steps = max(1, int(np.ceil(segment_length / spacing)))
            fractions = np.linspace(0, 1, steps + 1)[1:]
            if i == count - 1:
                fractions = fractions[:-1]
            points.extend(
                exit + (next_entry - exit)*fraction
                for fraction in fractions
            )

        points = np.asarray(points)
        return points[:, 0], points[:, 1]

    def ray_cast(self, x, y, angle, sensor_origin=None, return_hit=False):
        if sensor_origin is None:
            xs = x + P.R_scan * np.cos(angle)
            ys = y + P.R_scan * np.sin(angle)
        else:
            xs, ys = sensor_origin
        ux, uy = np.cos(angle), np.sin(angle)
        d_min = P.d_max
        hit_point = None
        for (x1, y1, x2, y2) in self.walls:
            dx, dy = x2 - x1, y2 - y1
            den = ux * dy - uy * dx
            valid = np.abs(den) > 1e-9
            if not np.any(valid): continue
            t = np.where(valid, ((x1-xs)*dy - (y1-ys)*dx) / np.where(valid, den, 1), np.inf)
            u = np.where(valid, ((x1-xs)*uy - (y1-ys)*ux) / np.where(valid, den, 1), -1)
            mask = (t > 0) & (u >= 0) & (u <= 1) & valid
            if np.any(mask):
                closest = np.min(t[mask])
                if closest < d_min:
                    d_min = closest
                    hit_point = (xs + d_min * ux, ys + d_min * uy)
        if return_hit:
            return min(d_min, P.d_max), hit_point
        return min(d_min, P.d_max)

    def nearest_index(self, x, y, i_prev, window=100):
        N = self.N
        idx_window = (i_prev + np.arange(window)) % N
        dx = self.Xc[idx_window] - x
        dy = self.Yc[idx_window] - y
        dist2 = dx**2 + dy**2
        best_local_idx = np.argmin(dist2)
        return idx_window[best_local_idx]

def velocity_profile(track, alpha=0.4):
    N = track.N
    ds = np.diff(track.s, append=track.s[-1] + (track.s[1] - track.s[0]))
    with np.errstate(divide='ignore'):
        v_lat = np.where(np.abs(track.kappa) > 1e-5, np.sqrt(alpha * P.a_lat_max / np.abs(track.kappa)), P.v_max)
    
    v_curva_max = 0.15
    v_lat = np.where(np.abs(track.kappa) > 1.0, np.minimum(v_lat, v_curva_max), v_lat)
    v_lat = np.minimum(v_lat, P.v_max)
    
    v_b = v_lat.copy()
    v_f = v_lat.copy()
    for _ in range(2):
        for i in range(N-1, -1, -1):
            next_i = (i + 1) % N
            v_b[i] = min(v_b[i], np.sqrt(v_b[next_i]**2 + 2*P.a_brake*ds[i]))
    for _ in range(2):
        for i in range(N):
            previous_i = (i - 1) % N
            v_f[i] = min(v_f[i], np.sqrt(v_f[previous_i]**2 + 2*P.a_max*ds[previous_i]))
    v_opt = np.minimum(np.minimum(v_lat, v_b), v_f)
    return np.maximum(v_opt, P.v_min)

def tof_safety_scale(distance, stop_distance, slow_distance):
    if not np.isfinite(distance):
        return 1.0
    return float(np.clip(
        (distance - stop_distance) / (slow_distance - stop_distance),
        0.0,
        1.0,
    ))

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
    driver = TB6612FNG()

    x_t, y_t, th_t = track.Xc[0], track.Yc[0], np.arctan2(track.Ty[0], track.Tx[0])
    v_wheel_t = np.array([0.0, 0.0])
    motor_direction = np.zeros(2, dtype=int)
    motor_pwm = np.zeros(2, dtype=int)
    
    x_e, y_e, th_e = x_t, y_t, th_t  
    P_mat = np.eye(3) * 0.01         
    v_anterior = 0.0
    impacto_restante = 0

    phi, phi_dir = 0.0, 1
    i_prev = 0
    tof_left_clearance = np.nan
    tof_right_clearance = np.nan
    tof_left_time = -np.inf
    tof_right_time = -np.inf

    hist = {k: [] for k in [
        't', 'x_t', 'y_t', 'x_e', 'y_e', 'v', 'v_opt', 'v_des', 'e_lat',
        'psi', 'colidiu', 'w_gyro', 'a_accel', 'impacto', 'pwm_E',
        'pwm_D', 'dir_E', 'dir_D', 'tof_x', 'tof_y', 'tof_rear_x',
        'tof_rear_y', 'tof_front_range', 'tof_rear_range',
        'tof_left_clearance', 'tof_right_clearance', 'e_lat_tof',
        'tof_center_active',
    ]}
    n = int(P.T_total / P.Ts)

    for k in range(n):
        t = k * P.Ts
        phi += phi_dir * P.phi_rate * P.Ts
        if phi >= P.phi_max: phi, phi_dir = P.phi_max, -1
        if phi <= -P.phi_max: phi, phi_dir = -P.phi_max, 1

        front_origin = (
            x_t + P.R_scan * np.cos(th_t),
            y_t + P.R_scan * np.sin(th_t),
        )
        rear_origin = (
            x_t - P.R_scan * np.cos(th_t),
            y_t - P.R_scan * np.sin(th_t),
        )
        tof_front_range, front_hit = track.ray_cast(
            x_t, y_t, th_t + phi, sensor_origin=front_origin, return_hit=True,
        )
        tof_rear_range, rear_hit = track.ray_cast(
            x_t, y_t, th_t + np.pi - phi,
            sensor_origin=rear_origin, return_hit=True,
        )
        if tof_front_range < P.d_max:
            tof_x = P.R_scan + tof_front_range * np.cos(phi)
            tof_y = tof_front_range * np.sin(phi)
        else:
            tof_x = tof_y = np.nan
        if tof_rear_range < P.d_max:
            tof_rear_x = -P.R_scan - tof_rear_range * np.cos(phi)
            tof_rear_y = tof_rear_range * np.sin(phi)
        else:
            tof_rear_x = tof_rear_y = np.nan

        sensor_i = track.nearest_index(x_t, y_t, i_prev, window=100)
        path_nx, path_ny = track.Nx[sensor_i], track.Ny[sensor_i]
        if abs(phi) >= P.tof_side_min_angle:
            side_samples = []
            for hit in (front_hit, rear_hit):
                if hit is None:
                    continue
                lateral_offset = (
                    (hit[0] - x_t) * path_nx
                    + (hit[1] - y_t) * path_ny
                )
                if abs(lateral_offset) > P.R_robo:
                    side_samples.append((lateral_offset, abs(lateral_offset)))
            for side_sign in (-1, 1):
                clearances = [
                    clearance for offset, clearance in side_samples
                    if np.sign(offset) == side_sign
                ]
                if clearances:
                    side_clearance = float(np.mean(clearances))
                    if side_sign > 0:
                        if np.isfinite(tof_left_clearance):
                            tof_left_clearance = (
                                (1 - P.tof_clearance_filter) * tof_left_clearance
                                + P.tof_clearance_filter * side_clearance
                            )
                        else:
                            tof_left_clearance = side_clearance
                        tof_left_time = t
                    else:
                        if np.isfinite(tof_right_clearance):
                            tof_right_clearance = (
                                (1 - P.tof_clearance_filter) * tof_right_clearance
                                + P.tof_clearance_filter * side_clearance
                            )
                        else:
                            tof_right_clearance = side_clearance
                        tof_right_time = t

        tof_center_active = (
            t - tof_left_time <= P.tof_side_max_age
            and t - tof_right_time <= P.tof_side_max_age
            and np.isfinite(tof_left_clearance)
            and np.isfinite(tof_right_clearance)
        )
        e_lat_tof = (
            (tof_right_clearance - tof_left_clearance) / 2
            if tof_center_active else np.nan
        )
        
        i_s = track.nearest_index(x_e, y_e, i_prev, window=100)
        i_prev = i_s
        
        # 1. CÁLCULO DO ERRO NO PONTO ATUAL (Evita cortar a curva)
        dx = x_e - track.Xc[i_s]
        dy = y_e - track.Yc[i_s]
        e_lat = dx * track.Nx[i_s] + dy * track.Ny[i_s]
        e_lat_control = e_lat_tof if tof_center_active else e_lat
        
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
        
        if abs(e_lat_control) > e_critico:
            fator_seguranca = max(
                0.2,
                1.0 - (abs(e_lat_control) - e_critico) / (e_limite - e_critico),
            )
        else:
            fator_seguranca = 1.0
            
        v_des = v_opt_atual * fator_seguranca
        if impacto_restante > 0:
            v_des *= P.impact_speed_factor
            impacto_restante -= 1

        if abs(phi) <= np.pi / 4:
            if v_des > 0:
                v_des *= tof_safety_scale(
                    tof_front_range, P.tof_stop_distance, P.tof_slow_distance,
                )

        omega = ctrl.lyapunov(e_lat_control, psi, track.kappa[i_s], v_des)
        turning_clearance = min(tof_front_range, tof_rear_range)
        omega *= tof_safety_scale(
            turning_clearance, P.tof_turn_stop_distance,
            P.tof_turn_slow_distance,
        )

        vE_des = np.clip(v_des - P.b/2 * omega, -P.v_max, P.v_max)
        vD_des = np.clip(v_des + P.b/2 * omega, -P.v_max, P.v_max)

        uE = ctrl.pid_wheel(vE_des, v_wheel_t[0], P.Ts, 0)
        uD = ctrl.pid_wheel(vD_des, v_wheel_t[1], P.Ts, 1)
        
        if vE_des == 0 or vE_des == P.v_max: ctrl.int_e[0] *= 0.9
        if vD_des == 0 or vD_des == P.v_max: ctrl.int_e[1] *= 0.9

        v_wheel_t[0], motor_direction[0], motor_pwm[0] = driver.step(
            uE, v_wheel_t[0], P.Ts,
        )
        v_wheel_t[1], motor_direction[1], motor_pwm[1] = driver.step(
            uD, v_wheel_t[1], P.Ts,
        )

        v_t = (v_wheel_t[0] + v_wheel_t[1]) / 2
        w_t = (v_wheel_t[1] - v_wheel_t[0]) / P.b
        w_gyro = w_t + P.bias_gyro + np.random.randn() * P.sigma_gyro

        x_t += v_t * np.cos(th_t) * P.Ts
        y_t += v_t * np.sin(th_t) * P.Ts
        th_t += w_t * P.Ts
        th_t = np.arctan2(np.sin(th_t), np.cos(th_t))

        # Colisão
        i_actual = track.nearest_index(x_t, y_t, i_s, window=100)
        dx_f = x_t - track.Xc[i_actual]
        dy_f = y_t - track.Yc[i_actual]
        e_lat_t = dx_f * track.Nx[i_actual] + dy_f * track.Ny[i_actual]
        limite_fisico = (track.W / 2) - P.R_robo
        colidiu = False
        if abs(e_lat_t) > limite_fisico:
            colidiu = True
            x_t = track.Xc[i_actual] + np.sign(e_lat_t)*(limite_fisico-0.01) * track.Nx[i_actual]
            y_t = track.Yc[i_actual] + np.sign(e_lat_t)*(limite_fisico-0.01) * track.Ny[i_actual]

        a_real = (v_t - v_anterior) / P.Ts
        a_accel = a_real + np.random.randn() * P.sigma_accel
        if colidiu:
            # A colisão geométrica não altera a velocidade neste modelo; simula o pico do impacto no BMI160.
            a_accel += np.copysign(
                max(P.accel_collision_threshold + 5*P.sigma_accel, v_t / P.Ts),
                e_lat_t,
            )
        impacto = abs(a_accel - a_real) >= P.accel_collision_threshold
        v_anterior = v_t
        if impacto:
            impacto_restante = int(P.impact_supervisor_duration / P.Ts)
            P_mat = np.eye(3) * 0.1

        # EKF
        z_lat = e_lat_t + np.random.randn() * 0.01
        z_psi = (th_t - np.arctan2(track.Ty[i_s], track.Tx[i_s])) + np.random.randn() * 0.02
        z_psi = np.arctan2(np.sin(z_psi), np.cos(z_psi))

        ds_enc = v_t * P.Ts + np.random.randn() * (P.sigma_enc_s * abs(v_t * P.Ts) + 0.001)
        dth_gyro = w_gyro * P.Ts
        th_mid = th_e + dth_gyro/2
        x_pred = x_e + ds_enc * np.cos(th_mid)
        y_pred = y_e + ds_enc * np.sin(th_mid)
        th_pred = th_e + dth_gyro
        
        F = np.array([
            [1, 0, -ds_enc * np.sin(th_mid)],
            [0, 1,  ds_enc * np.cos(th_mid)],
            [0, 0, 1]
        ])
        Q = P.Q_base + np.diag([
            (0.1*abs(ds_enc))**2,
            (0.1*abs(ds_enc))**2,
            (P.sigma_gyro * P.Ts)**2,
        ])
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

        vals = [
            t, x_t, y_t, x_e, y_e, v_t, v_opt_atual, v_des, e_lat, psi,
            colidiu, w_gyro, a_accel, impacto,
            motor_pwm[0], motor_pwm[1], motor_direction[0], motor_direction[1],
            tof_x, tof_y, tof_rear_x, tof_rear_y,
            tof_front_range, tof_rear_range,
            tof_left_clearance, tof_right_clearance, e_lat_tof,
            tof_center_active,
        ]
        for kk, vv in zip(hist.keys(), vals):
            hist[kk].append(vv)

    return track, hist, v_opt

def animate(track, hist, v_opt):
    fig = plt.figure(figsize=(10.5, 6.4))
    gs = GridSpec(
        2, 4, figure=fig, height_ratios=[2.2, 1.25],
        width_ratios=[1.15, 1, 1, 1],
    )
    ax_t = fig.add_subplot(gs[0, :2])
    ax_scan = fig.add_subplot(gs[0, 2:])
    ax_v = fig.add_subplot(gs[1, 0])
    ax_e = fig.add_subplot(gs[1, 1])
    ax_err = fig.add_subplot(gs[1, 2])
    ax_pwm = fig.add_subplot(gs[1, 3])

    ax_t.plot(np.append(track.X_esq, track.X_esq[0]), np.append(track.Y_esq, track.Y_esq[0]), 'k-', lw=1.2)
    ax_t.plot(np.append(track.X_dir, track.X_dir[0]), np.append(track.Y_dir, track.Y_dir[0]), 'k-', lw=1.2)
    ax_t.plot(track.Xc, track.Yc, 'b--', lw=0.7, alpha=0.4, label='Linha média')
    ax_t.scatter(track.Xc[0], track.Yc[0], color='green', s=25, label='Início', zorder=6)
    ax_t.set_aspect('equal')
    ax_t.set_title('Circuito e robô', fontsize=9)
    ax_t.set_xlabel('X [m]', fontsize=8)
    ax_t.set_ylabel('Y [m]', fontsize=8)
    ax_t.grid(alpha=0.3)
    ax_t.legend(loc='upper left', fontsize=7, framealpha=0.8)

    ax_scan.set_aspect('equal')
    ax_scan.set_xlim(-P.tof_view_radius, P.tof_view_radius)
    ax_scan.set_ylim(-P.tof_view_radius, P.tof_view_radius)
    ax_scan.add_patch(Circle((0, 0), P.R_robo, fc='lightgray', ec='black', alpha=0.8))
    ax_scan.scatter([0], [0], color='black', s=10, zorder=4, label='Robô')
    tof_front_cloud = ax_scan.scatter(
        [], [], s=8, c='royalblue', alpha=0.7, label='ToF dianteiro',
    )
    tof_rear_cloud = ax_scan.scatter(
        [], [], s=8, c='darkorange', alpha=0.7, label='ToF traseiro',
    )
    tof_front_ray = Line2D([], [], color='crimson', lw=1, alpha=0.8)
    tof_rear_ray = Line2D([], [], color='darkorange', lw=1, alpha=0.8)
    ax_scan.add_line(tof_front_ray)
    ax_scan.add_line(tof_rear_ray)
    ax_scan.set_title('Varredura dos ToF dianteiro e traseiro', fontsize=9)
    ax_scan.set_xlabel('X local [m]', fontsize=8)
    ax_scan.set_ylabel('Y local [m]', fontsize=8)
    ax_scan.grid(alpha=0.3)
    ax_scan.legend(loc='upper right', fontsize=7, framealpha=0.8)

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

        cloud_start = max(0, k - P.tof_history_samples + 1)
        front_cloud = np.column_stack((
            hist['tof_x'][cloud_start:k+1],
            hist['tof_y'][cloud_start:k+1],
        ))
        rear_cloud = np.column_stack((
            hist['tof_rear_x'][cloud_start:k+1],
            hist['tof_rear_y'][cloud_start:k+1],
        ))
        tof_front_cloud.set_offsets(
            front_cloud[np.isfinite(front_cloud).all(axis=1)],
        )
        tof_rear_cloud.set_offsets(
            rear_cloud[np.isfinite(rear_cloud).all(axis=1)],
        )
        current_front_x = hist['tof_x'][k]
        current_front_y = hist['tof_y'][k]
        if np.isfinite(current_front_x) and np.isfinite(current_front_y):
            tof_front_ray.set_data(
                [P.R_scan, current_front_x],
                [0, current_front_y],
            )
        else:
            tof_front_ray.set_data([], [])
        current_rear_x = hist['tof_rear_x'][k]
        current_rear_y = hist['tof_rear_y'][k]
        if np.isfinite(current_rear_x) and np.isfinite(current_rear_y):
            tof_rear_ray.set_data(
                [-P.R_scan, current_rear_x],
                [0, current_rear_y],
            )
        else:
            tof_rear_ray.set_data([], [])

        dist_err = np.hypot(xt-xe, yt-ye) * 100
        impact_status = ' | Impacto BMI160' if hist['impacto'][k] else ''
        ax_t.set_title(
            f't={hist["t"][k]:.1f}s | Erro EKF={dist_err:.1f} cm{impact_status}',
            color='black',
        )

        ax_v.clear()
        ax_v.plot(
            hist['t'][:k+1], np.array(hist['v_opt'][:k+1])*1000,
            'r--', lw=1, alpha=0.5, label='Ideal',
        )
        ax_v.plot(hist['t'][:k+1], np.array(hist['v'][:k+1])*1000, 'b-', lw=1.5)
        ax_v.set_ylabel('v [mm/s]', fontsize=7)
        ax_v.set_xlabel('Tempo [s]', fontsize=7)
        ax_v.set_title('Velocidade', fontsize=8)
        ax_v.tick_params(labelsize=7)
        ax_v.legend(fontsize=6, loc='upper right')
        ax_v.grid(alpha=0.3)

        ax_e.clear()
        ax_e.plot(
            hist['t'][:k+1],
            100*np.array(hist['tof_left_clearance'][:k+1]),
            color='royalblue', label='Parede esquerda',
        )
        ax_e.plot(
            hist['t'][:k+1],
            100*np.array(hist['tof_right_clearance'][:k+1]),
            color='darkorange', label='Parede direita',
        )
        ax_e.plot(
            hist['t'][:k+1], 100*np.array(hist['e_lat_tof'][:k+1]),
            color='green', label='Erro central ToF',
        )
        ax_e.plot(
            hist['t'][:k+1], 100*np.array(hist['e_lat'][:k+1]),
            color='gray', ls='--', alpha=0.65, label='Erro lateral EKF',
        )
        ax_e.axhline(y=0, color='black', ls=':', lw=0.8)
        ax_e.set_ylabel('Distância / erro [cm]', fontsize=7)
        ax_e.set_xlabel('Tempo [s]', fontsize=7)
        ax_e.set_title('Centralização pelas paredes', fontsize=8)
        ax_e.tick_params(labelsize=7)
        ax_e.legend(fontsize=5, loc='upper left', ncol=2)
        ax_e.grid(alpha=0.3)

        ax_err.clear()
        err_hist = np.hypot(np.array(hist['x_t'][:k+1]) - np.array(hist['x_e'][:k+1]), 
                            np.array(hist['y_t'][:k+1]) - np.array(hist['y_e'][:k+1])) * 100
        ax_err.plot(hist['t'][:k+1], err_hist, 'r-')
        ax_err.set_ylabel('Erro [cm]', fontsize=7)
        ax_err.set_xlabel('Tempo [s]', fontsize=7)
        ax_err.set_title('Erro EKF', fontsize=8)
        ax_err.tick_params(labelsize=7)
        ax_err.grid(alpha=0.3)

        ax_pwm.clear()
        signed_pwm_e = np.asarray(hist['pwm_E'][:k+1]) * np.asarray(hist['dir_E'][:k+1])
        signed_pwm_d = np.asarray(hist['pwm_D'][:k+1]) * np.asarray(hist['dir_D'][:k+1])
        ax_pwm.plot(hist['t'][:k+1], signed_pwm_e, color='purple', label='Esquerda')
        ax_pwm.plot(hist['t'][:k+1], signed_pwm_d, color='teal', label='Direita')
        ax_pwm.set_ylim(-P.pwm_max, P.pwm_max)
        ax_pwm.set_ylabel('PWM [-255, 255]', fontsize=7)
        ax_pwm.set_xlabel('Tempo [s]', fontsize=7)
        ax_pwm.set_title('Comando TB6612FNG', fontsize=8)
        ax_pwm.tick_params(labelsize=7)
        ax_pwm.legend(fontsize=6, loc='upper right')
        ax_pwm.grid(alpha=0.3)

        return body_t, body_e, trail_t, trail_e

    anim = FuncAnimation(fig, update, frames=frames, interval=50, blit=False, repeat=False)
    fig.subplots_adjust(
        left=0.06, right=0.98, bottom=0.1, top=0.92,
        wspace=0.5, hspace=0.65,
    )
    plt.show()
    return anim

if __name__ == '__main__':
    print("Rodando...")
    track, hist, v_opt = run()
    animate(track, hist, v_opt)