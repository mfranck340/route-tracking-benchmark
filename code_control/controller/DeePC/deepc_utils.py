import os
import sys
import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

from . import config as cfg

def generate_dummy_data(path):
    """Genera datos aleatorios si no existe el archivo."""
    print("Generando datos dummy para prueba...")
    T = 5000 
    u = np.random.uniform(-1, 1, (T, cfg.m))
    y = np.zeros((T, cfg.p))
    for k in range(T-1):
        y[k+1] = y[k] + 0.1 * np.random.randn(cfg.p) + 0.05 * np.sum(u[k])
    
    # Guardar concatenado
    np.save(path, np.hstack((u, y)))

def load_and_process_data(path):
    if not os.path.exists(path):
        print(f"❌ Error: Archivo {path} no encontrado.")
        sys.exit(1)
        
    print(f"Loading data from {path}...")
    data = np.load(path)
    
    # IMPORTANTE: No recortar datos. Usar todo el historial grabado por el MPC.
    # El archivo debe tener shape (N_samples, 6) -> [acc, steer, vel, yaw_rate, lat_err, head_err]
    print(f"Data Loaded. Shape: {data.shape}")

    if data.shape[1] != (cfg.m + cfg.p):
        print(f"⚠️ Mismatch! Config espera {cfg.m + cfg.p} columnas, datos tienen {data.shape[1]}.")
        print("Regenera los datos con el nuevo script de recolección.")
        sys.exit(1)

    L = cfg.L
    m, p = cfg.m, cfg.p
    
    # Construcción Hankel Vectorizada (más rápida y completa)
    u_data = data[:, :m]
    y_data = data[:, m:]
    
    Hu_list = []
    Hy_list = []
    
    # Usar todos los datos posibles
    n_cols = len(data) - L + 1
    
    # Nota: Si n_cols es > 2000, podemos hacer downsampling o ventana deslizante
    # Para empezar, usaremos los últimos 2000 puntos si hay demasiados, 
    # para priorizar datos recientes, o todo si el sistema lo aguanta.
    MAX_COLS = 2000
    start_idx = max(0, n_cols - MAX_COLS)
    
    print(f"Building Hankel with {min(n_cols, MAX_COLS)} columns...")

    for i in range(start_idx, n_cols):
        Hu_list.append(u_data[i : i+L].flatten())
        Hy_list.append(y_data[i : i+L].flatten())
        
    Hu = np.array(Hu_list).T
    Hy = np.array(Hy_list).T
    H = np.vstack((Hu, Hy))
    
    print(f"Hankel Matrix Ready: {H.shape}")
    return H

def acc_to_carla(acc_cmd, steer_rad):
    """Convierte aceleración (m/s^2) y ángulo (rad) a inputs de Carla"""
    # 1. Steering
    steer = np.clip(steer_rad / cfg.DELTA_MAX, -1.0, 1.0)
    
    # 2. Pedales
    throttle = 0.0
    brake = 0.0
    
    if acc_cmd >= 0:
        throttle = np.clip(acc_cmd / 3.0, 0.0, 1.0)
    else:
        brake = np.clip(-acc_cmd / 6.0, 0.0, 1.0)
        
    return steer, throttle, brake
