import numpy as np
import scipy.sparse as sparse
import osqp

from . import config as cfg

class DeePCController:
    def __init__(self, hankel_matrix):
        self.cfg = cfg
        self.H = hankel_matrix
        self.n_vars = self.H.shape[1]

        # --- 1. PRE-ESCALADO ---
        # Escalas para normalizar magnitudes numéricas para el optimizador
        # Inputs: [Acc, Steer]
        self.scale_u = np.array([1.0, 10.0])  
        # Outputs: [Vel, YawRate, LatError, HeadingError]
        # HeadingError (~0.1 rad) se escala x10 para que pese numéricamente
        self.scale_y = np.array([0.1, 1.0, 1.0, 10.0]) 
        
        self._apply_scaling_to_hankel()

        # --- SEPARAR MATRICES ---
        idx = 0
        size_u_ini = cfg.m * cfg.T_INI
        size_u_fut = cfg.m * cfg.N
        size_y_ini = cfg.p * cfg.T_INI
        size_y_fut = cfg.p * cfg.N
        
        self.Hu_ini = self.H[idx : idx+size_u_ini, :]
        self.Hu_fut = self.H[idx+size_u_ini : idx+size_u_ini+size_u_fut, :]
        idx += size_u_ini + size_u_fut
        self.Hy_ini = self.H[idx : idx+size_y_ini, :]
        self.Hy_fut = self.H[idx+size_y_ini : idx+size_y_ini+size_y_fut, :]

        # Sparse conversions
        self.Hu_ini_s = sparse.csc_matrix(self.Hu_ini)
        self.Hy_ini_s = sparse.csc_matrix(self.Hy_ini)
        self.Hu_fut_s = sparse.csc_matrix(self.Hu_fut)
        self.Hy_fut_s = sparse.csc_matrix(self.Hy_fut)

        # --- MATRIZ P (COSTES) ---
        print("Building Optimized P Matrix (4 Outputs)...")
        
        # Pesos Q: [Vel, YawRate, LatError, HeadingError]
        q_weights = np.tile([cfg.Q_VEL, cfg.Q_YAW, cfg.Q_LAT, cfg.Q_HEAD], cfg.N)
        # Penalización extra al final del horizonte para estabilidad
        q_weights[-4:] *= 5.0 
        Q_sparse = sparse.diags(q_weights)

        r_weights = np.tile([cfg.R_ACC, cfg.R_STEER], cfg.N)
        R_sparse = sparse.diags(r_weights)

        # Regularización
        P_val = sparse.eye(self.n_vars) * cfg.LAMBDA_G
        
        P_val += cfg.LAMBDA_INI * (self.Hu_ini_s.T @ self.Hu_ini_s)
        P_val += cfg.LAMBDA_INI * (self.Hy_ini_s.T @ self.Hy_ini_s)
        P_val += self.Hy_fut_s.T @ Q_sparse @ self.Hy_fut_s
        P_val += self.Hu_fut_s.T @ R_sparse @ self.Hu_fut_s
        
        self.P_csc = (P_val * 2.0).tocsc()

        # --- MATRIZ A (Restricciones) ---
        self.A_csc = sparse.vstack([self.Hu_fut_s, self.Hy_fut_s]).tocsc()
        self.n_con_u = size_u_fut
        self.n_con_y = size_y_fut

        # --- SETUP OSQP ---
        self.prob = osqp.OSQP()
        n_constraints = self.n_con_u + self.n_con_y
        self.prob.setup(P=self.P_csc, q=np.zeros(self.n_vars), A=self.A_csc, 
                        l=np.zeros(n_constraints), u=np.zeros(n_constraints),
                        verbose=False, warm_start=True, eps_abs=1e-3, eps_rel=1e-3)
        
        self.H_u0 = self.Hu_fut[:cfg.m, :] 

    def _apply_scaling_to_hankel(self):
        m, p = self.cfg.m, self.cfg.p
        T_INI, N = self.cfg.T_INI, self.cfg.N
        
        idx = 0
        # Escalar Inputs
        for _ in range(T_INI + N):
            self.H[idx:idx+m] = (self.H[idx:idx+m].T * self.scale_u).T; idx+=m
        # Escalar Outputs
        for _ in range(T_INI + N):
            self.H[idx:idx+p] = (self.H[idx:idx+p].T * self.scale_y).T; idx+=p

    def run(self, u_ini, y_ini, v_ref_N, kappa_ref_N):
        # 1. ESCALAR DATOS ENTRANTES
        u_ini_scaled = (u_ini.copy().flatten().reshape(-1, self.cfg.m) * self.scale_u).flatten()
        y_ini_scaled = (y_ini.copy().flatten().reshape(-1, self.cfg.p) * self.scale_y).flatten()

        # 2. REFERENCIAS
        y_ref_list = []
        for k in range(self.cfg.N):
            v_k = v_ref_N[k]
            # Referencia Física: [Vel, YawRate=v*k, LatError=0, HeadError=0]
            ref_phys = np.array([v_k, v_k * kappa_ref_N[k], 0.0, 0.0]) 
            y_ref_list.append(ref_phys * self.scale_y)
            
        y_ref_flat = np.array(y_ref_list).flatten()
        
        Q_diag = np.tile([self.cfg.Q_VEL, self.cfg.Q_YAW, self.cfg.Q_LAT, self.cfg.Q_HEAD], self.cfg.N)
        
        # 3. VECTOR q LINEAL
        term_u_ini = u_ini_scaled @ self.Hu_ini 
        term_y_ini = y_ini_scaled @ self.Hy_ini
        term_y_ref = (y_ref_flat * Q_diag) @ self.Hy_fut
        
        q = -2.0 * (self.cfg.LAMBDA_INI * term_u_ini + 
                    self.cfg.LAMBDA_INI * term_y_ini + 
                    term_y_ref)

        # 4. ACTUALIZAR LÍMITES
        # Inputs
        lb_u = np.array([self.cfg.A_MIN, -self.cfg.DELTA_MAX]) * self.scale_u
        ub_u = np.array([self.cfg.A_MAX, self.cfg.DELTA_MAX]) * self.scale_u
        l_u = np.tile(lb_u, self.cfg.N)
        u_u = np.tile(ub_u, self.cfg.N)
        
        # Outputs (Restricción suave en LatError)
        max_lat = 2.0 * self.scale_y[2] # Permitir hasta 2m de error antes de fallar hard
        l_y = np.full(self.n_con_y, -np.inf)
        u_y = np.full(self.n_con_y, +np.inf)
        
        # Índices de LatError (0,1,[2],3...) -> Salto de 4 en 4
        idx_lat = np.arange(2, self.n_con_y, self.cfg.p)
        l_y[idx_lat] = -max_lat
        u_y[idx_lat] = max_lat

        # 5. SOLVE
        self.prob.update(q=q, l=np.hstack([l_u, l_y]), u=np.hstack([u_u, u_y]))
        res = self.prob.solve()
        
        if res.info.status != 'solved':
            return 0.0, -1.0, 0.0
            
        u_opt_phys = (self.H_u0 @ res.x) / self.scale_u
        
        acc = np.clip(u_opt_phys[0], self.cfg.A_MIN, self.cfg.A_MAX)
        steer = np.clip(u_opt_phys[1], -self.cfg.DELTA_MAX, self.cfg.DELTA_MAX)
        
        return float(steer), float(acc), res.info.run_time
