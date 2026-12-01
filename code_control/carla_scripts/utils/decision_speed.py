import numpy as np

class DecisionStop:
    def __init__(self,
                 drive_speed_kmh=20.0,
                 dt=0.05,
                 initial_zero_seconds=5.0,
                 drive_duration=25.0,
                 stop_duration=10.0,
                 # Safety con histéresis:
                 ey_stop=5,          # si |ey| > ey_stop => STOP
                 ey_release=0.5,       # para volver a GO debe bajar de aquí
                 safety_cooldown_s=1.0 # tiempo mínimo parado cuando entra safety
                 ):

        self.dt = dt
        self.drive_speed = drive_speed_kmh / 3.6

        # Hold inicial
        self._initial_zero_time_left = initial_zero_seconds

        # Ciclo Stop&Go
        self.timer = 0.0
        self.drive_duration = drive_duration
        self.stop_duration = stop_duration
        self.cycle_duration = self.drive_duration + self.stop_duration

        # Safety state machine
        self.ey_stop = ey_stop
        self.ey_release = ey_release
        self.safety_active = False
        self.safety_cooldown_left = 0.0
        self.safety_cooldown_s = safety_cooldown_s

        self.last_target_v = 0.0

    def get_target_speed(self, kappa_ref, current_ey, current_speed=None):
        # --- 0) HOLD INICIAL ---
        if self._initial_zero_time_left > 0.0:
            self._initial_zero_time_left = max(0.0, self._initial_zero_time_left - self.dt)
            self.timer += self.dt  # si NO quieres que el ciclo corra durante el hold, comenta esta línea
            self.last_target_v = 0.0
            return 0.0

        # --- 1) TIMER CICLO ---
        self.timer += self.dt
        time_in_cycle = self.timer % self.cycle_duration
        is_stopping_phase = time_in_cycle > self.drive_duration  # STOP en la parte final del ciclo

        # --- 2) SAFETY con histéresis + cooldown ---
        abs_ey = abs(current_ey)

        # Si entra en condición de stop
        if not self.safety_active and abs_ey > self.ey_stop:
            self.safety_active = True
            self.safety_cooldown_left = self.safety_cooldown_s

        # Si safety está activo, cuenta cooldown y evalúa salida
        if self.safety_active:
            self.safety_cooldown_left = max(0.0, self.safety_cooldown_left - self.dt)

            # Solo permitimos salir del safety si:
            # - cooldown ha terminado
            # - el error lateral ha bajado lo suficiente (umbral de release)
            if self.safety_cooldown_left <= 0.0 and abs_ey < self.ey_release:
                self.safety_active = False

        # Si safety sigue activo => 0
        if self.safety_active:
            self.last_target_v = 0.0
            return 0.0

        # --- 3) SALIDA BINARIA por ciclo ---
        target = 0.0 if is_stopping_phase else self.drive_speed
        self.last_target_v = target
        return round(target, 4)

class DecisionDummy:
    def __init__(self, min_speed_kmh=10, max_speed_kmh=36, lat_acc_max=2.0, 
                 acc_max=1, dec_max=3.0, dt=0.05, 
                 ey_acc_limit=0.5): # <--- NUEVO PARÁMETRO
        """
        :param ey_acc_limit: Error lateral (metros) a partir del cual PROHIBIMOS acelerar.
                             0.8m es un buen valor (casi tocando la línea).
        """
        self.v_max = max_speed_kmh / 3.6
        self.min_speed = min_speed_kmh / 3.6
        self.ay_max = lat_acc_max
        self.acc_max = acc_max
        self.dec_max = dec_max
        self.dt = dt
        
        # Umbral de seguridad lateral
        self.ey_acc_limit = ey_acc_limit 
        
        self.last_target_v = 0.0 

    def get_target_speed(self, kappa_ref, current_ey): # <--- AHORA PIDE current_ey
        
        # --- 1. CÁLCULO FÍSICO (Ideal por Curvatura) ---
        if len(kappa_ref) == 0:
            v_ideal_raw = self.v_max
        else:
            lookahead = min(len(kappa_ref), 30)
            k_abs = np.abs(kappa_ref[:lookahead])
            max_k = np.max(k_abs)

            if max_k < 1e-4:
                v_curve = self.v_max
            else:
                v_curve = np.sqrt(self.ay_max / max_k)

            v_ideal_raw = min(self.v_max, v_curve)
            v_ideal_raw = max(self.min_speed, v_ideal_raw)

        # --- 2. CHECK DE SEGURIDAD LATERAL (NUEVO) ---
        # Si el error es grande, la velocidad ideal NO puede ser mayor que la actual.
        # "Si estás mal colocado, tu prioridad no es correr".
        
        safety_lock_active = False
        if abs(current_ey) > self.ey_acc_limit:
            safety_lock_active = True

        # --- 3. APLICAR RAMPA CON LÓGICA CONDICIONAL ---
        max_delta_up = self.acc_max * self.dt
        max_delta_down = self.dec_max * self.dt

        if v_ideal_raw > self.last_target_v:
            # CASO: El sistema quiere ACELERAR
            if safety_lock_active:
                # ¡DENEGADO! Hay mucho error lateral. 
                # Mantenemos la velocidad anterior (o incluso podríamos bajarla).
                self.last_target_v = self.last_target_v
                # print("Bloqueo de aceleración por error lateral")
            else:
                # PERMITIDO: Estamos centrados en el carril
                self.last_target_v = min(v_ideal_raw, self.last_target_v + max_delta_up)
            
        elif v_ideal_raw < self.last_target_v:
            # CASO: El sistema quiere FRENAR
            # Frenar SIEMPRE se permite, aunque tengas error lateral 
            # (de hecho, ayuda a recuperar el control).
            self.last_target_v = max(v_ideal_raw, self.last_target_v - max_delta_down)
            
        else:
            self.last_target_v = v_ideal_raw

        return self.last_target_v

class DecisionDummyV2:
    def __init__(self, min_speed_kmh=10, max_speed_kmh=43.2, 
                 rc_max=50.0,      # <--- CAMBIO 1: Reemplazamos lat_acc_max por rc_max
                 acc_max=1.8, dec_max=3.5, dt=0.05, 
                 ey_acc_limit=0.5):
        """
        :param rc_max: Radio de curvatura (metros) considerado como "línea recta" (Ej: 20m)
        :param ey_acc_limit: Error lateral (metros) a partir del cual PROHIBIMOS acelerar.
        """
        self.v_max = max_speed_kmh / 3.6
        self.min_speed = min_speed_kmh / 3.6
        self.rc_max = rc_max       # <--- Asignamos rc_max
        self.acc_max = acc_max
        self.dec_max = dec_max
        self.dt = dt
        
        # Umbral de seguridad lateral
        self.ey_acc_limit = ey_acc_limit 
        
        self.last_target_v = 0.0 

    def get_target_speed(self, kappa_ref, current_ey, v_road=None): 
        # Añadido v_road opcional para ser 100% fiel a tu otra función
        if v_road is None:
            v_road = self.v_max
        
        # --- 1. CÁLCULO FÍSICO (Ahora idéntico a generate_vel_profile) ---
        if len(kappa_ref) == 0:
            v_ideal_raw = min(v_road, self.v_max)
        else:
            lookahead = min(len(kappa_ref), 30)
            k_abs = np.abs(kappa_ref[:lookahead])
            max_k = np.max(k_abs)

            # Convertimos kappa a Radio de Curvatura (Rc = 1 / k)
            if max_k < 1e-4:
                rc = self.rc_max
            else:
                rc = 1.0 / max_k
            
            # Limitamos el radio igual que en tu código: `elif rc > rc_max: rc = rc_max`
            rc = min(rc, self.rc_max)

            # LA FÓRMULA EXACTA DE TU FUNCIÓN: vel = (min(v_road, vmax) * rc) / rc_max
            v_ideal_raw = (min(v_road, self.v_max) * rc) / self.rc_max
            
            # Respetamos la velocidad mínima
            v_ideal_raw = max(self.min_speed, v_ideal_raw)

        # --- 2. CHECK DE SEGURIDAD LATERAL ---
        safety_lock_active = False
        if abs(current_ey) > self.ey_acc_limit:
            safety_lock_active = True

        # --- 3. APLICAR RAMPA CON LÓGICA CONDICIONAL ---
        max_delta_up = self.acc_max * self.dt
        max_delta_down = self.dec_max * self.dt

        if v_ideal_raw > self.last_target_v:
            # CASO: El sistema quiere ACELERAR
            if safety_lock_active:
                # ¡DENEGADO! Hay mucho error lateral. 
                self.last_target_v = self.last_target_v
            else:
                # PERMITIDO: Estamos centrados en el carril
                self.last_target_v = min(v_ideal_raw, self.last_target_v + max_delta_up)
            
        elif v_ideal_raw < self.last_target_v:
            # CASO: El sistema quiere FRENAR
            self.last_target_v = max(v_ideal_raw, self.last_target_v - max_delta_down)
            
        else:
            self.last_target_v = v_ideal_raw

        return self.last_target_v
    