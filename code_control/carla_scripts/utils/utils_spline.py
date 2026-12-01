import os
import time
import math  # <--- IMPORTANTE: Necesario para calcular los ángulos (atan2, degrees)
import carla
import numpy as np
import xml.etree.ElementTree as ET

from agents.navigation.global_route_planner import GlobalRoutePlanner
from scipy.interpolate import splprep, splev

SCIPY_AVAILABLE = True

def draw_comparison(world, spline_transforms, color, life_time=400.0, wait=True):
    """
    Dibuja la ruta interpolada.
    spline_transforms: Lista de carla.Transform
    """

    if spline_transforms:
        for i, transform in enumerate(spline_transforms):
            # OPTIMIZACIÓN: Dibujamos solo 1 de cada 30 puntos
            if wait:         
                time.sleep(0.001)  
            
            # --- CAMBIO: Ahora 'transform' tiene Location y Rotation ---
            loc = transform.location + carla.Location(z=0.1) # Elevamos un poco
            
            # Calculamos un punto final para dibujar una pequeña flecha de dirección
            # Esto sirve para verificar visualmente que el ángulo (Yaw) es correcto
            yaw_rad = math.radians(transform.rotation.yaw)
            end_loc = loc + carla.Location(x=0.5 * math.cos(yaw_rad), 
                                           y=0.5 * math.sin(yaw_rad))

            # Dibujamos una flecha (Cyan) para ver posición Y dirección
            world.debug.draw_arrow(
                loc, 
                end_loc, 
                thickness=0.05, 
                arrow_size=0.1,
                color=color, 
                life_time=life_time
            )

def _compute_robust_spline(route_trace):
    """
    Genera un spline 3D devolviendo carla.Transform (Posición + Rotación/Yaw)
    con corrección de ángulos erráticos.
    """
    if not SCIPY_AVAILABLE or not route_trace:
        return []

    # 1. Extracción y LIMPIEZA de datos
    x_clean, y_clean, z_clean = [], [], []
    last_x, last_y = -99999, -99999
    
    # --- ARREGLO 1: Filtrado de entrada más agresivo ---
    # Antes tenías 0.5**2. Si tus puntos de error están a 0.02 de distancia, 
    # subir esto ayuda a que no entren en el cálculo.
    min_dist_sq = 1.0**2  # <--- CAMBIO RECOMENDADO: Subir a 1.0 o 1.5 metros

    for wp, _ in route_trace:
        loc = wp.transform.location
        cx, cy, cz = loc.x, loc.y, loc.z
        
        dist_sq = (cx - last_x)**2 + (cy - last_y)**2
        
        if dist_sq > min_dist_sq:
            x_clean.append(cx)
            y_clean.append(cy)
            z_clean.append(cz)
            last_x, last_y = cx, cy
    
    if len(x_clean) < 4:
        return []

    try:
        # --- ARREGLO 2: Suavizado (Smoothing) ---
        # El error que me mostraste (el salto en Y) ocurre porque el spline intenta 
        # ajustarse demasiado al ruido.
        # CAMBIO: Aumenta s=5.0 a s=10.0 o incluso s=20.0.
        # Cuanto mayor es el número, más suave es la curva (menos "temblores").
        tck, u = splprep([x_clean, y_clean, z_clean], s=15.0, k=3) # <--- AQUÍ ESTÁ LA CLAVE

        # Cálculo de longitud total aproximada
        diffs = np.sqrt(np.diff(x_clean)**2 + np.diff(y_clean)**2 + np.diff(z_clean)**2)
        total_length = np.sum(diffs)

        desired_spacing = 1.0  
        num_points = int(total_length / desired_spacing)
        if num_points < 2: num_points = 2
        
        print(f"    [Spline] Longitud: {total_length:.2f}m | Puntos: {num_points}")
        
        u_new = np.linspace(0, 1, num_points)
        
        # A) OBTENER POSICIONES
        x_new, y_new, z_new = splev(u_new, tck, der=0)
        
        # B) OBTENER VECTORES TANGENTES (para el ángulo)
        dx, dy, dz = splev(u_new, tck, der=1)

        spline_path = []
        last_valid_yaw_rad = None 

        for i in range(len(x_new)):
            # --- CÁLCULO DEL ÁNGULO (YAW) ---
            yaw_rad = math.atan2(dy[i], dx[i])

            # --- MEJORA 2: Filtro de continuidad de Yaw ---
            if last_valid_yaw_rad is not None:
                diff = yaw_rad - last_valid_yaw_rad
                while diff > math.pi: diff -= 2 * math.pi
                while diff < -math.pi: diff += 2 * math.pi

                if abs(diff) > (math.pi / 2):
                    yaw_rad = last_valid_yaw_rad
            
            last_valid_yaw_rad = yaw_rad
            yaw_deg = math.degrees(yaw_rad)

            loc = carla.Location(x=x_new[i], y=y_new[i], z=z_new[i])
            rot = carla.Rotation(pitch=0, yaw=yaw_deg, roll=0)
            
            spline_path.append(carla.Transform(loc, rot))
            
        return spline_path

    except Exception as e:
        print(f"[ERROR SPLINE] {e}")
        return []
    
def parse_xml_route(xml_file, route_id):
    if not os.path.exists(xml_file): return None
    tree = ET.parse(xml_file)
    for route in tree.getroot().findall('route'):
        if route.get('id') == str(route_id):
            locs = []
            for wp in route.findall('waypoint'):
                locs.append(carla.Location(
                    x=float(wp.get('x')), y=float(wp.get('y')), z=float(wp.get('z'))
                ))
            return locs, route.get('town')
    return None

def get_closest_point(vehicle_location, spline_coords_np, spline_path):
    """
    vehicle_location: carla.Location del coche
    spline_coords_np: Array numpy (N, 2) con las coordenadas X, Y de la ruta
    spline_path: La lista original de carla.Transform
    """
    
    # 1. Convertir la posición del coche a array numpy (X, Y)
    veh_pos = np.array([vehicle_location.x, vehicle_location.y])

    # 2. Calcular la distancia al cuadrado entre el coche y TODOS los puntos a la vez
    # (x_spline - x_coche)^2 + (y_spline - y_coche)^2
    # Usamos broadcast de numpy, es extremadamente rápido
    differences = spline_coords_np - veh_pos
    distances_sq = np.sum(differences**2, axis=1)

    # 3. Encontrar el índice del valor mínimo
    closest_index = np.argmin(distances_sq)

    # 4. Devolver el índice y el objeto Transform correspondiente
    return closest_index, spline_path[closest_index]

def generate_spline_path(xml_file, route_id, world, sampling_resolution):
    full_route = []

    # --- GENERACIÓN DE RUTA ---
    if xml_file:
        res = parse_xml_route(xml_file, route_id)
        if res:
            key_points, _ = res
            grp = GlobalRoutePlanner(world.get_map(), sampling_resolution)
            for i in range(len(key_points)-1):
                seg = grp.trace_route(key_points[i], key_points[i+1])
                if i > 0: seg = seg[1:]
                full_route.extend(seg)

    if not full_route:
        print("[ERROR] Ruta vacía.")
        return

    # --- CÁLCULO DEL SPLINE 3D ---
    print("Calculando Spline 3D (con ángulos)...")
    spline_path = _compute_robust_spline(full_route)

    return spline_path
