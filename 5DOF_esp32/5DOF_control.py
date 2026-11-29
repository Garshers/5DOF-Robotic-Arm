import tkinter as tk
from tkinter import ttk, messagebox, filedialog
from tkinter.filedialog import asksaveasfilename, askopenfilename
import json
import serial
import serial.tools.list_ports
import time
import threading
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import math
import numpy as np

# -------------------- KOMUNIKACJA UART Z ESP-32 ----------------------

class RobotSerial:
    def __init__(self, port=None, baudrate=115200):
        self.port_name = port
        self.baudrate = baudrate

        self.ser = None
        self.running = False
        self.reader_thread = None

        self.current_angles = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.esp_queue_free = 124
        self.lock = threading.Lock()
        self.gui_callback = None

    def _continuous_read(self):
        AXIS_MAP = {
            "X": 0,
            "Y": 1,
            "Z": 2,
            "E": 3,
            "S": 4,
            "A": 5
        }

        while self.running and self.ser and self.ser.is_open:
            try:
                raw_line = self.ser.readline()
                if not raw_line:
                    continue

                line = raw_line.decode("utf-8", errors="ignore").strip()
                if not line:
                    continue

                if line.startswith("<") and line.endswith(">"):
                    updates = []
                    items = line[1:-1].split(',')

                    for item in items:
                        if len(item) >= 2 and item[0] in AXIS_MAP:
                            try:
                                updates.append((AXIS_MAP[item[0]], float(item[1:])))
                            except ValueError:
                                pass

                    if updates:
                        with self.lock:
                            for idx, val in updates:
                                self.current_angles[idx] = val
                            data_to_send = self.current_angles.copy() if self.gui_callback else None

                        if self.gui_callback and data_to_send:
                            self.gui_callback(data_to_send)

                elif line.startswith("Q:"):
                    try:
                        free_slots = int(line.split(":", 1)[1].strip())
                        with self.lock:
                            self.esp_queue_free = max(0, free_slots)
                    except ValueError:
                        pass

                else:
                    if self.gui_callback:
                        self.gui_callback(None, log_message=line)

            except (serial.SerialException, OSError):
                self.running = False
                try:
                    self.ser.close()
                except Exception:
                    pass

                if self.gui_callback:
                    self.gui_callback(None, log_message="#CONNECTION_LOST#")
                break

            except Exception as e:
                if self.running and self.gui_callback:
                    self.gui_callback(None, log_message=f"Błąd odczytu: {e}")
                break

    def find_esp32_port(self):
        # W naszym przypadku to "CP210x USB to UART Bridge (COM9)". 
        ports = serial.tools.list_ports.comports()
        for p in ports:
            if "CP210" in p.description: 
                return p.device

        return None # None — jeśli urządzenie nie zostało znalezione

    def connect(self):
        # Nawiązuje połączenie z urządzeniem ESP-32 przez port szeregowy.
        # Zamyka poprzednie połączenie, wykrywa odpowiedni port, otwiera go,
        # inicjalizuje mikrokontroler i uruchamia wątek odczytu.

        # Jeśli istnieje wcześniejsze połączenie
        # Zamknij, aby nie blokować portu lub wątku w tle.
        if self.ser and self.ser.is_open:
            self.close()

        # Wybór portu do użycia. Dopiero po udanej inicjalizacji trafia do self.port_name.
        target_port = self.port_name or self.find_esp32_port()
        if target_port is None:
            return False, "Nie znaleziono urządzenia ESP-32"

        try:
            # Otwarcie portu. Timeout zapobiega zawieszeniu odczytu.
            self.ser = serial.Serial(target_port, self.baudrate, timeout=1)

            # ESP32 wykonuje reset po zestawieniu połączenia (sygnał DTR).
            # Krótki odstęp pozwala mu się ponownie uruchomić.
            time.sleep(2)

            # Czyścimy bufor, aby uniknąć pracy na śmieciowych danych po resecie.
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()

            # Start wątku odpowiedzialnego za odbiór ramek z kontrolera
            self.running = True
            self.reader_thread = threading.Thread(
                target=self._continuous_read,
                daemon=True # Zabija wątek przy zamknięciu aplikacji
            )
            self.reader_thread.start()

            self.port_name = target_port # Port uznajemy za działający.
            return True, f"Połączono z {self.port_name}"

        except Exception as e:
            # Sprzątanie w razie błędu – metoda close() zabezpiecza wszystkie zasoby
            self.close()
            return False, f"Błąd połączenia: {e}"

    def get_current_angles(self):
        with self.lock:
            return self.current_angles.copy()

    def send_target_angles(self, th1, th2, th3, th4, th5):
        # Wysyła wartości docelowe osi do ESP32.
        # Format: X...,Y...,Z...,E...,A...*CS

        if not self.ser or not self.ser.is_open:
            return False, "Port nie jest otwarty"

        # Konwersja radianów na stopnie
        radians = [th1, th2, th3, th4, th5]
        degrees = [math.degrees(v) for v in radians]
        
        # Budowa właściwej części danych (payload)
        payload = (
            f"X{degrees[0]:.2f},"
            f"Y{degrees[1]:.2f},"
            f"Z{degrees[2]:.2f},"
            f"E{degrees[3]:.2f},"
            f"S{degrees[4]:.2f}"
        )
        
        # Generowanie sumy kontrolnej (XOR) dla weryfikacji integralności
        checksum = 0
        for char in payload:
            checksum ^= ord(char)
            
        # Finalizacja ramki: Payload + Separator + Suma (HEX) + Terminator
        cmd = f"{payload}*{checksum:02X}\n"

        try: # Wysłanie ramki i wyświetlenie potwierdzenia
            self.ser.write(cmd.encode("utf-8"))
            return True, f"Wysłano: {cmd.strip()}"
        except Exception as e:
            return False, f"Błąd wysyłania: {e}"

    def close(self):
        # Zatrzymuje wątek odczytu i zamyka port.
        
        self.running = False

        # Czekamy na zakończenie wątku, żeby uniknąć wycieków wątków.
        if self.reader_thread:
            self.reader_thread.join(timeout=1.0)

        # Bezpieczne zamknięcie portu.
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except: pass

# ---------- KINEMATYKA (Model matematyczny robota 5-DOF) -------------

class RobotKinematics:
    def __init__(self):
        self.d1 = 2.0 + 78.8 + 34.9
        self.a1 = 18.37
        self.a2 = 149.0
        self.a3 = 120.3
        self.a4 = 70.84
        self.d5 = 10.01
        self.d6 = 10.2 + 58.87

        range_const = math.pi / 2
        dR = math.pi / 180.0 # 1 stopień marginesu
        self.limits = {
            'th1': (-range_const - dR, range_const + dR),   # X
            'th2': (0 - dR, range_const * 1.5  + dR),       # Y/A
            'th3': (-range_const - dR, range_const + dR),   # Z
            'th4': (-range_const - dR, range_const + dR),   # E
            'th5': (-math.pi - dR, math.pi + dR)            # S
        }

        self.L1 = self.a2
        self.L2 = self.a3
        self.L3 = math.sqrt((self.a4 + self.d6)**2 + self.d5**2)
        
        self.L1_sq = self.L1**2
        self.L2_sq = self.L2**2
        self.denom = 2 * self.L1 * self.L2
        
        self.max_reach_sq = (self.L1 + self.L2)**2
        self.min_reach_sq = (self.L1 - self.L2)**2
        
        self.geo_phi_offset = math.atan2(self.d5, self.a4 + self.d6)

        self.radius = 16.0
        if self.a4 > 0:
            self.crit_axial_factor = 65.2 / self.a4
            self.crit_offset_factor = 29.2 / self.a4
        else:
            self.crit_axial_factor = 0
            self.crit_offset_factor = 0

    def _rot_z(self, t):
        c, s = np.cos(t), np.sin(t)
        return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
    
    def _rot_x(self, a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]])
    
    def _trans_z(self, d):
        return np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, d], [0, 0, 0, 1]])
    
    def _trans_x(self, a):
        return np.array([[1, 0, 0, a], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
    
    def _compute_chain(self, th1, th2, th3, th4, th5=0.0):
        A1 = self._rot_z(th1)    @ self._trans_z(self.d1) @ self._trans_x(self.a1) @ self._rot_x(np.pi/2)
        A2 = self._rot_z(th2)                             @ self._trans_x(self.a2)
        A3 = self._rot_z(-th3)                            @ self._trans_x(self.a3)
        A4 = self._rot_z(-th4)                            @ self._trans_x(self.a4) @ self._rot_x(-np.pi / 2)
        A5 = self._rot_z(np.pi/2)@ self._trans_z(-self.d5)                         @ self._rot_x(np.pi / 2)
        A6 = self._rot_z(-th5)   @ self._trans_z(self.d6)

        T_base = np.eye(4)
        T1 = A1
        T2 = T1 @ A2
        T3 = T2 @ A3
        T4 = T3 @ A4
        T5 = T4 @ A5
        T_E = T5 @ A6

        return [T_base, T1, T2, T3, T4, T5, T_E]

    @staticmethod
    def _normalize_angle(angle):
        return (angle + math.pi) % (2 * math.pi) - math.pi
    
    def get_joint_positions(self, th1, th2, th3, th4, th5=0.0):
        matrices = self._compute_chain(th1, th2, th3, th4, th5)
        return np.array([m[:3, 3] for m in matrices])

    def get_tcp_matrix(self, th1, th2, th3, th4, th5=0.0):
        chain = self._compute_chain(th1, th2, th3, th4, th5)
        return chain[-1]
    
    def get_jacobian(self, th1, th2, th3, th4, th5):
        matrices = self._compute_chain(th1, th2, th3, th4, th5)
        p_e = matrices[-1][:3, 3]
        J = np.zeros((6, 5))
        
        for i in range(5):
            T_prev = matrices[i]
            z_axis = T_prev[:3, 2]
            p_curr = T_prev[:3, 3]
            vec_diff = p_e - p_curr
            J[:3, i] = np.cross(z_axis, vec_diff)
            J[3:, i] = z_axis
        return J
    
    def inverse_kinematics(self, R, Z, th1, phi_deg=0.0, elbow_up=True, reverse_base=False):
        phi_rad = self._normalize_angle(math.radians(phi_deg))
        phi_corr = phi_rad - self.geo_phi_offset
        
        R_ik = -R if reverse_base else R
        
        R_wrist = R_ik - self.a1 - self.L3 * math.cos(phi_corr)
        Z_wrist = Z - self.d1 - self.L3 * math.sin(phi_corr)
        
        D_sq = R_wrist**2 + Z_wrist**2
        if D_sq > self.max_reach_sq or D_sq < self.min_reach_sq:
            return None
        
        cos_th3 = (D_sq - self.L1_sq - self.L2_sq) / self.denom
        cos_th3 = np.clip(cos_th3, -1.0, 1.0)
        
        th3_ik = math.acos(cos_th3)
        if not elbow_up: th3_ik = -th3_ik
            
        alpha_angle = math.atan2(Z_wrist, R_wrist)
        beta_angle = math.atan2(self.L2 * math.sin(th3_ik), self.L1 + self.L2 * math.cos(th3_ik))
        
        th2 = alpha_angle - beta_angle
        th4_ik = phi_rad - th2 - th3_ik
        th3 = -th3_ik
        th4 = -th4_ik
        
        th1 = self._normalize_angle(th1)
        th2 = self._normalize_angle(th2)
        th3 = self._normalize_angle(th3)
        th4 = self._normalize_angle(th4)
        
        return (th1, th2, th3, th4)

    def check_constraints(self, angles, positions):
        if len(angles) == 5:
            th1, th2, th3, th4, th5 = angles
        else:
            th1, th2, th3, th4 = angles[:4]
            th5 = 0.0

        for key, val in zip(['th1', 'th2', 'th3', 'th4', 'th5'], [th1, th2, th3, th4, th5]):
            min_lim, max_lim = self.limits[key]
            if not (min_lim <= val <= max_lim):
                return False, f"Limit {key}"

        elbow_z = positions[3][2]
        if elbow_z - self.radius < 0:
            return False, f"Kolizja łokcia (Z={elbow_z:.1f})"

        tcp_z = positions[-1][2]
        if tcp_z < 0:
             return False, f"Efektor w ziemi (Z={tcp_z:.1f})"

        p3 = positions[3]
        p4 = positions[4]
        
        vec_z = p4[2] - p3[2]
        z_axial = p3[2] + vec_z * self.crit_axial_factor
        
        vec_x = p4[0] - p3[0]
        vec_y = p4[1] - p3[1]
        len_xy = math.sqrt(vec_x**2 + vec_y**2)
        
        z_critical = z_axial - (len_xy * self.crit_offset_factor)
        
        if z_critical < 0: 
            return False, f"Kolizja z bazą (Crit={z_critical:.1f})"

        return True, "OK"

    def calculate_joint_distance(self, q_current, q_target):
        if q_target is None: return float('inf')
        
        total_dist = 0
        weights = [1.0, 5.0, 3.0, 1.0, 1.0]
        
        for i in range(5):
            diff = q_target[i] - q_current[i]
            normalized = self._normalize_angle(diff)
            total_dist += abs(normalized) * weights[i]
            
        return total_dist

    def calculate_configuration_cost(self, angles, current_angles):
        th1, th2, th3, th4, th5 = angles
        
        limit_cost = 0
        vals = [th1, th2, th3, th4, th5]
        lims = [self.limits['th1'], self.limits['th2'], self.limits['th3'], self.limits['th4'], self.limits['th5']]
        
        for v, (mn, mx) in zip(vals, lims):
            norm = (v - mn) / (mx - mn)
            centered = (norm - 0.5) * 2.0
            barrier = centered ** 6
            limit_cost += barrier * 10.0
            
        motion_cost = 10.0 * self.calculate_joint_distance(current_angles, angles)
            
        J = self.get_jacobian(th1, th2, th3, th4, th5)
        J_pos = J[:3, :]
        manipulability = math.sqrt(np.linalg.det(J_pos @ J_pos.T))
        singularity_cost = 1.0 / (manipulability + 0.01)
        
        return motion_cost #+ limit_cost #+ singularity_cost

    def _construct_matrix(self, x, y, z, phi_deg):
        """
        Konstrukcja macierzy orientacji.
        """
        yaw = math.atan2(y, x)
        pitch = math.radians(phi_deg)
        
        cy, sy = np.cos(yaw), np.sin(yaw)
        cp, sp = np.cos(pitch), np.sin(pitch)
        
        # Poniżej macierz zgodna z definicją: Phi mierzone od poziomu
        R = np.array([
            [cy * sp, -sy, cy * cp],
            [sy * sp,  cy, sy * cp],
            [   -cp,    0,     sp]
        ])
        
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x, y, z]
        return T

    def _solve_from_matrix(self, T, current_angles, check_strategies=False):
        p_x, p_y, p_z = T[0, 3], T[1, 3], T[2, 3]
        
        # Wektor podejścia (Approach Vector - Oś Z efektora)
        a_x, a_y, a_z = T[0, 2], T[1, 2], T[2, 2]
        
        # Obliczenie kąta bazy (Yaw)
        th1_base_temp = math.atan2(p_y, p_x)
        cy, sy = math.cos(th1_base_temp), math.sin(th1_base_temp)
        
        # Rzutowanie wektora podejścia na płaszczyznę pionową ramienia (Radial, Z)
        # a_radial to składowa pozioma (przód/tył)
        a_radial = a_x * cy + a_y * sy
        
        # Obliczenie Phi (Pitch) z wektora [a_radial, a_z]
        # Zgodnie z nową definicją w _construct_matrix:
        # a_radial = cp (cosinus), a_z = sp (sinus)
        # tan(phi) = sin/cos = a_z / a_radial
        phi_deg = math.degrees(math.atan2(a_z, a_radial))
        
        R_target = math.sqrt(p_x**2 + p_y**2)
        th1_base = math.atan2(p_y, p_x)

        strategies = [(True, False), (False, False)]
        if R_target < 250 or p_z < 50:
            strategies.extend([(True, True), (False, True)])

        best_sol = None
        min_cost = float('inf')
        best_name = ""

        for elbow_up, reverse_base in strategies:
            th1_in = self._normalize_angle(th1_base + math.pi) if reverse_base else th1_base
            
            sol = self.inverse_kinematics(R_target, p_z, th1_in, phi_deg, elbow_up, reverse_base)
            
            if sol:
                fk_positions = self.get_joint_positions(*sol)
                is_valid, _ = self.check_constraints(sol, fk_positions)
                
                if is_valid:
                    #if check_strategies:
                    #    return sol, "Auto"
                    
                    cost = self.calculate_configuration_cost(sol + (current_angles[4],), current_angles)
                    if cost < min_cost:
                        min_cost = cost
                        best_sol = sol
                        best_name = f"{'Elbow Up' if elbow_up else 'Elbow Down'}, {'Reverse' if reverse_base else 'Forward'}"

        return (best_sol, best_name) if best_sol else (None, None)

    def solve_ik(self, x, y, z, current_angles, phi_deg=None, roll_deg=0.0, local_search=False):
        th5_target = math.radians(roll_deg)

        if phi_deg is not None:
            T_goal = self._construct_matrix(x, y, z, phi_deg)
            sol, strategy = self._solve_from_matrix(T_goal, current_angles)
            return (sol + (th5_target,), strategy) if sol else (None, "Cel nieosiągalny")

        else:
            def evaluate_phi(phi_val):
                T_c = self._construct_matrix(x, y, z, phi_val)
                s_sol, s_name = self._solve_from_matrix(T_c, current_angles, check_strategies=True)
                if s_sol:
                    c = self.calculate_configuration_cost(s_sol + (th5_target,), current_angles)
                    return c, s_sol, s_name, phi_val
                return float('inf'), None, None, phi_val

            # Ustalenie parametrów skanowania na podstawie trybu ruchu
            if local_search:
                # Tryb Liniowy: Ścisła okolica aktualnego phi
                if len(current_angles) >= 4:
                    # Poprawiona algebra: Zgodnie z modelem transformacji FK, Phi = th2 - th3 - th4
                    curr_phi_rad = current_angles[1] - current_angles[2] - current_angles[3]
                    curr_phi_deg = math.degrees(curr_phi_rad)
                    curr_phi_deg = (curr_phi_deg + 180) % 360 - 180
                else:
                    curr_phi_deg = 0.0
                
                start_scan, end_scan, step_val = int(curr_phi_deg - 20), int(curr_phi_deg + 20), 2
            else:
                # Tryb PTP: Pełny skan co 1 stopień
                start_scan, end_scan, step_val = -180, 180, 1

            best_phi_coarse = 0.0
            min_cost = float('inf')
            found_valid = False

            # Faza 1: Skanowanie zgrubne (Grid Search)
            for phi in range(start_scan, end_scan + 1, step_val):
                cost, _, _, _ = evaluate_phi(phi)
                if cost < min_cost:
                    min_cost = cost
                    best_phi_coarse = phi
                    found_valid = True

            # Kluczowa zmiana: W ruchu liniowym NIE pozwalamy na skok globalny
            if not found_valid:
                return None, "Brak rozwiązania w zadanym zakresie"

            # Faza 2: Złoty podział (Golden Section Search) - dokładność 0.01
            search_span = float(step_val) 
            a, b = best_phi_coarse - search_span, best_phi_coarse + search_span
            GR, tol = 0.61803398875, 0.01 # Zwiększona precyzja do 0.01
            
            c_gs = b - (b - a) * GR
            d_gs = a + (b - a) * GR
            
            while abs(b - a) > tol:
                cost_c, _, _, _ = evaluate_phi(c_gs)
                cost_d, _, _, _ = evaluate_phi(d_gs)
                
                if cost_c < cost_d:
                    b = d_gs; d_gs = c_gs; c_gs = b - (b - a) * GR
                else:
                    a = c_gs; c_gs = d_gs; d_gs = a + (b - a) * GR

            final_phi = (a + b) / 2
            final_cost, final_sol, final_name, final_phi_norm = evaluate_phi(final_phi)

            if final_sol:
                return final_sol + (th5_target,), f"Opt (φ={final_phi_norm:.2f}°)"
            else:
                # Fallback do najlepszego wyniku ze skanowania, jeśli optymalizacja wpadła w błąd
                res = evaluate_phi(best_phi_coarse)
                if res[1]: return res[1] + (th5_target,), f"Coarse (φ={res[3]:.1f}°)"
            
            return None, "Błąd optymalizacji"

    def generate_linear_trajectory(self, start_pose, end_pose, current_angles, step_size_mm=2.0):
        """
        Generuje dyskretną trajektorię w przestrzeni konfiguracyjnej dla ruchu liniowego w XYZ.
        Parametry start_pose i end_pose to krotki: (X, Y, Z, Phi, Roll).
        """
        p0 = np.array(start_pose[:3])
        p1 = np.array(end_pose[:3])
        
        distance = np.linalg.norm(p1 - p0)
        steps = max(int(distance / step_size_mm), 1)
        
        trajectory_joints = []
        last_angles = current_angles
        
        for i in range(steps + 1):
            t = i / steps
            
            # Liniowa interpolacja przestrzeni kartezjańskiej (XYZ)
            x, y, z = p0 + t * (p1 - p0)
            
            # Zabezpieczona interpolacja kątów orientacji (Phi, Roll)
            if start_pose[3] is not None and end_pose[3] is not None:
                phi = start_pose[3] + t * (end_pose[3] - start_pose[3])
            else:
                phi = None
                
            roll = start_pose[4] + t * (end_pose[4] - start_pose[4])
            
            # Parametr local_search=True wymusza poszukiwanie orientacji bez skoków konfiguracji
            sol, msg = self.solve_ik(x, y, z, last_angles, phi_deg=phi, roll_deg=roll, local_search=True)
            
            if sol is None:
                return None, f"Błąd w kroku {i}/{steps} (x={x:.1f}, y={y:.1f}, z={z:.1f}): {msg}"
            
            trajectory_joints.append(sol)
            last_angles = sol
            
        return trajectory_joints, "OK"

    def _ik_orbit(self, R, z, th1_dir, phi_world, branch):
        """IK dla jednej gałęzi. Dla gałęzi 'reverse' (TCP za podstawą) phi w płaszczyźnie ramienia = 180 - phi."""
        elbow_up, reverse_base = [(True, False), (False, False), (True, True), (False, True)][branch]
        th1 = self._normalize_angle(th1_dir + math.pi) if reverse_base else th1_dir
        phi_arm = 180.0 - phi_world if reverse_base else phi_world
        return self.inverse_kinematics(R, z, th1, phi_arm, elbow_up, reverse_base)

    def generate_orbit_trajectory(self, current_angles, phi_step=0.5, node_gate_deg=6.0, max_step_deg=1.0):
        """
        Orbitowanie: TCP zostaje w jednym punkcie, zmienia się tylko orientacja (phi).
        Ruch: aktualna konfiguracja -> maksymalne phi ("do góry") -> minimalne phi ("w dół")
              -> powrót do konfiguracji początkowej.
        Zwraca (trajektoria [krotki 5 kątów w rad], info) albo (None, komunikat_błędu).
        """
        import heapq
        q0 = np.array(current_angles[:5], dtype=float)

        # --- aktualny punkt TCP i phi (jak w send_position_linear) ---
        T = self.get_tcp_matrix(*q0)
        p = T[:3, 3]
        th1_dir = math.atan2(p[1], p[0])
        a_rad = T[0, 2] * math.cos(th1_dir) + T[1, 2] * math.sin(th1_dir)
        phi0 = math.degrees(math.atan2(T[2, 2], a_rad))
        R = math.hypot(p[0], p[1])

        W = np.array([1.0, 5.0, 3.0, 1.0])
        lims = [self.limits[n] for n in ('th1', 'th2', 'th3', 'th4')]
        deltas = np.arange(-180.0, 180.0, phi_step)           # delta = 0 -> phi0
        wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi

        # --- węzły: wszystkie poprawne konfiguracje IK dla tego punktu (każde phi x każda gałąź) ---
        layers = []                                           # layers[m] = (Q[n,4], ids[n], branch[n])
        node_q, node_delta, node_branch = [], [], []
        for m, dlt in enumerate(deltas):
            phi = ((phi0 + dlt + 180.0) % 360.0) - 180.0
            Qm, Im, Bm = [], [], []
            for b in range(4):
                sol = self._ik_orbit(R, p[2], th1_dir, phi, b)
                if sol is None or any(not (lo <= v <= hi) for v, (lo, hi) in zip(sol, lims)):
                    continue
                if not self.check_constraints(sol, self.get_joint_positions(*sol))[0]:
                    continue
                Qm.append(sol); Im.append(len(node_q)); Bm.append(b)
                node_q.append(np.array(sol)); node_delta.append(dlt); node_branch.append(b)
            layers.append((np.array(Qm), Im, Bm))
        if not node_q:
            return None, "Brak poprawnych konfiguracji dla aktualnego punktu TCP."

        # --- krawędzie: sąsiednie phi, ciągłość w przestrzeni złączy ---
        gate = math.radians(node_gate_deg)
        adj = [[] for _ in node_q]
        for m in range(len(layers) - 1):
            Qa, Ia, _ = layers[m]; Qb, Ib, _ = layers[m + 1]
            if len(Qa) == 0 or len(Qb) == 0:
                continue
            diff = wrap(Qb[None, :, :] - Qa[:, None, :])
            ok = np.abs(diff).max(axis=2) <= gate
            cost = (np.abs(diff) * W).sum(axis=2)
            for ia, ib in zip(*np.nonzero(ok)):
                adj[Ia[ia]].append((Ib[ib], cost[ia, ib]))
                adj[Ib[ib]].append((Ia[ia], cost[ia, ib]))

        # --- węzeł startowy = rozwiązanie dla delta=0 najbliższe aktualnym kątom ---
        m0 = int(np.argmin(np.abs(deltas)))
        Q0, I0, _ = layers[m0]
        if len(Q0) == 0:
            return None, "Aktualna konfiguracja jest poza dopuszczalnymi limitami (brak rozwiązania IK)."
        d0 = np.abs(wrap(Q0 - q0[:4])).max(axis=1)
        start = I0[int(np.argmin(d0))]
        if d0.min() > math.radians(2.0):
            return None, f"Aktualne kąty nie pasują do żadnego rozwiązania IK (odchyłka {math.degrees(d0.min()):.1f}°)."

        def dijkstra(src):
            dist = {src: 0.0}; prev = {}; pq = [(0.0, src)]
            while pq:
                dcur, u = heapq.heappop(pq)
                if dcur > dist.get(u, 1e18):
                    continue
                for v, w in adj[u]:
                    nd = dcur + w
                    if nd < dist.get(v, 1e18):
                        dist[v] = nd; prev[v] = u; heapq.heappush(pq, (nd, v))
            return dist, prev

        def path_to(prev, src, dst):
            out = [dst]
            while out[-1] != src:
                out.append(prev[out[-1]])
            return out[::-1]

        dist_s, prev_s = dijkstra(start)                      # składowa spójna zawierająca konfigurację startową
        reach = list(dist_s.keys())
        up = max(reach, key=lambda i: (node_delta[i], -dist_s[i]))
        down = min(reach, key=lambda i: (node_delta[i], dist_s[i]))
        if node_delta[up] <= 0 and node_delta[down] >= 0:
            return None, "W tym punkcie nie ma swobody zmiany orientacji (phi)."

        dist_u, prev_u = dijkstra(up)
        seq = path_to(prev_s, start, up) + path_to(prev_u, up, down)[1:] + path_to(prev_s, start, down)[::-1][1:]

        # --- próbki: pierwszy i ostatni punkt = dokładnie aktualna konfiguracja ---
        pts = [np.append(node_q[i], q0[4]) for i in seq]
        pts[0] = q0.copy(); pts[-1] = q0.copy()

        # --- zagęszczenie: max krok złącza ~ max_step_deg; w obrębie jednej gałęzi każdy punkt
        #     pośredni to dokładne IK dla pośredniego phi (TCP zostaje w miejscu) ---
        step = math.radians(max_step_deg)
        traj = []
        for ia, ib, a, b in zip(seq[:-1], seq[1:], pts[:-1], pts[1:]):
            dq = wrap(b - a)
            same = node_branch[ia] == node_branch[ib]
            n = max(int(math.ceil(np.abs(dq[:4]).max() / step)), 1)
            for _ in range(4):                                   # dogęszczaj, aż każdy krok <= max_step_deg
                seg = []
                for k_ in range(1, n + 1):
                    f = k_ / n
                    q_k = None
                    if same and k_ < n:
                        phi_k = phi0 + node_delta[ia] + f * (node_delta[ib] - node_delta[ia])
                        sol = self._ik_orbit(R, p[2], th1_dir, ((phi_k + 180.0) % 360.0) - 180.0, node_branch[ia])
                        if sol is not None:
                            q_k = np.append(sol, q0[4])
                    seg.append(a + dq * f if q_k is None else q_k)
                chain = np.vstack([a] + seg)
                worst = np.abs(wrap(np.diff(chain, axis=0)))[:, :4].max()
                if worst <= step * 1.05:
                    break
                n = int(math.ceil(n * worst / step))
            traj.extend(tuple(q) for q in seg)
        traj[-1] = tuple(q0)                                     # powrót dokładnie do pozycji początkowej

        info = {
            "phi_max": phi0 + node_delta[up], "phi_min": phi0 + node_delta[down], "phi0": phi0,
            "tcp": tuple(p), "points": len(traj),
            "elbow_changed": len({node_branch[i] for i in seq}) > 1,
        }
        return traj, info

# -------------------------------- GUI APP ---------------------------------
class RobotControlGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Robot Control Panel")
        self.root.geometry("1350x700")

        # Inicjalizacja modelu
        self.kin = RobotKinematics()

        self.last_gui_update_time = 0.0  # Timestamp ostatniej aktualizacji GUI
        self.last_tcp_pos = np.array([0.0, 0.0, 0.0])  # Ostatnia znana pozycja TCP

        # Komunikacja z robotem
        self.robot = RobotSerial()
        self.robot.gui_callback = self.update_position_display

        # Dane do wizualizacji 3D
        self.plot_artists = []
        # Maksymalny zasięg robota (do wizualizacji)
        self.max_reach = self.kin.a2 + self.kin.a3 + math.atan2(self.kin.d5, self.kin.a4 + self.kin.d6)
        self.control_mode = tk.StringVar(value='position')

        # Sterowanie kątami
        self.angle_send_timer = None
        self.angle_send_active = False
        self._collision_warning_shown = False
        self._last_collision_state = False

        # Dane do sekwencji ruchów
        self.is_connected = False
        self.sequence_data = []
        self.sequence_list_frame = None
        self.canvas_window_seq = None
        self.current_sequence_index = 0
        self.sequence_playing = False
        self.sequence_timer = None
        self.play_button = None
        self.target_xyz = None
        self.POSITION_TOLERANCE = 10.0  # mm
        self.START_POSITION_DEG = [0.0, 135.0, 90.0, 90.0, 0.0]  # th1..th5
        self.ORBIT_DELAY_MS = 15
        self.trajectory_buffer = []
        self.trajectory_index = 0
        self._burst_size = 32
        self._update_sequence_ui = False
        self._trajectory_seq_map = []

        # Inicjalizacja GUI
        self.setup_ui()
        self.setup_3d_plot()
        self.update_3d_visualization()

        # Próba automatycznego połączenia z robotem po starcie aplikacji
        self.root.after(100, self.connect_robot)

    def setup_ui(self):
        # Kolory
        COLORS = {
            'BG': "#2f3347", 'FRAME': "#262a3e", 'BORDER': "#565a6c",
            'TEXT': "#c4cad0", 'ACCENT': "#101122", 'BTN': "#2f3347",
            'STOP': "#cb0000", 'PLAY': "#046D04", 'STOPHOV': "#cb0000", 'PLAYHOV': "#046D04"
        }

        # Podstawowe style dla elementów ttk
        style = ttk.Style()
        style.theme_use('clam')
        style.configure(".", background=COLORS['BG'], foreground=COLORS['TEXT'], fieldbackground=COLORS['FRAME'],
                        darkcolor=COLORS['FRAME'], lightcolor=COLORS['FRAME'], bordercolor=COLORS['BORDER'], font=('Arial', 10))
        style.configure("TLabelframe", background=COLORS['FRAME'], bordercolor=COLORS['BORDER'], relief="solid")
        style.configure("Header.TLabel", background=COLORS['FRAME'], foreground=COLORS['TEXT'], padding=2, font=('Arial', 10, 'bold'), anchor='center')
        style.configure("TLabel", background=COLORS['FRAME'], foreground=COLORS['TEXT'])
        style.configure("TEntry", fieldbackground=COLORS['FRAME'], foreground=COLORS['TEXT'], insertcolor=COLORS['TEXT'], bordercolor=COLORS['BORDER'])
        style.configure("TRadiobutton", background=COLORS['FRAME'], foreground=COLORS['TEXT'])
        style.map("TRadiobutton", background=[('active', COLORS['FRAME'])], foreground=[('active', COLORS['TEXT'])])

        # Przyciski
        btn_configs = [
            ("TButton", COLORS['BTN'], COLORS['ACCENT']),
            ("Play.TButton", COLORS['PLAY'], COLORS['PLAYHOV']),
            ("Stop.TButton", COLORS['STOP'], COLORS['STOPHOV'])
        ]
        for name, bg, active in btn_configs:
            style.configure(name, background=bg, foreground="white" if name != "TButton" else COLORS['TEXT'], bordercolor=COLORS['BORDER'])
            style.map(name, background=[('active', active)])

        # Główna ramka
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.grid(row=0, column=0, sticky="nswe")

        # Lewa kolumna - kontrolki
        scroll_canvas = tk.Canvas(main_frame, borderwidth=0, background=COLORS['BG'], highlightthickness=0)
        scroll_canvas.grid(row=0, column=0, sticky="nswe", padx=(0, 5))
        vscrollbar = ttk.Scrollbar(main_frame, orient="vertical", command=scroll_canvas.yview)
        vscrollbar.grid(row=0, column=0, sticky="nse")
        scroll_canvas.configure(yscrollcommand=vscrollbar.set)

        self.content_frame = tk.Frame(scroll_canvas, bg=COLORS['BG'])
        self.content_frame.grid_columnconfigure(0, weight=1)
        self.canvas_window = scroll_canvas.create_window((0, 0), window=self.content_frame, anchor="nw", width=1)

        # Zmiana rozmiaru zawartości dla scrollbara
        self.content_frame.bind("<Configure>", lambda e: scroll_canvas.configure(scrollregion=scroll_canvas.bbox("all")))
        scroll_canvas.bind("<Configure>", lambda e: scroll_canvas.itemconfig(self.canvas_window, width=e.width - vscrollbar.winfo_width()))

        # Prawa kolumna - wizualizacja 3D
        right_frame = ttk.Frame(main_frame)
        right_frame.grid(row=0, column=1, sticky="nswe", padx=(5, 0))

        # ================================================
        # ================= LEWA KOLUMNA =================
        # ================================================

        # 1. Status
        header_label = ttk.Label(self.content_frame, text="Status połączenia", style="Header.TLabel")
        status_frame = ttk.LabelFrame(self.content_frame, labelwidget=header_label, padding="5")
        status_frame.grid(row=0, column=0, sticky="ew", pady=5, padx=5)
        self.status_label = ttk.Label(status_frame, text="Rozłączony", foreground="red")
        self.status_label.grid(row=0, column=0, sticky="w")
        ttk.Button(status_frame, text="Połącz", command=self.connect_robot).grid(row=0, column=1, padx=5)

        # 2. Tryb sterowania
        mode_header = ttk.Label(self.content_frame, text="Tryb sterowania", style="Header.TLabel")
        mode_frame = ttk.LabelFrame(self.content_frame, labelwidget=mode_header, padding="5")
        mode_frame.grid(row=1, column=0, sticky="ew", pady=5, padx=5)
        ttk.Radiobutton(mode_frame, text="Sterowanie pozycją (XYZ)", variable=self.control_mode, value='position',
                        command=self.switch_control_mode, style="TRadiobutton").grid(row=0, column=0, sticky="w", pady=2)
        ttk.Radiobutton(mode_frame, text="Sterowanie kątami (ciągłe)", variable=self.control_mode, value='angles',
                        command=self.switch_control_mode, style="TRadiobutton").grid(row=0, column=1, sticky="w", pady=2)

        # 3. Aktualna pozycja
        pos_header = ttk.Label(self.content_frame, text="Aktualna pozycja", style="Header.TLabel")
        pos_frame = ttk.LabelFrame(self.content_frame, labelwidget=pos_header, padding="5")
        pos_frame.grid(row=2, column=0, sticky="ew", pady=5, padx=5)

        self.pos_labels = {}
        for i, axis in enumerate(['X', 'Y', 'Z', 'E', 'S', 'A']):
            ttk.Label(pos_frame, text=f"{axis}:").grid(row=0, column=i, sticky="w", pady=2)
            lbl = ttk.Label(pos_frame, text="0.00°", font=('Arial', 10))
            lbl.grid(row=0, column=i, sticky="w", padx=10)
            self.pos_labels[axis] = lbl

        ttk.Separator(pos_frame, orient='horizontal').grid(row=1, column=0, columnspan=5, sticky='ew', pady=5)

        self.tcp_labels = {}
        for i, axis in enumerate(['TCP_X', 'TCP_Y', 'TCP_Z']):
            col = i * 2
            ttk.Label(pos_frame, text=f"{axis.replace('TCP_', '')} [mm]:").grid(row=2, column=col, sticky="w", pady=2)
            lbl = ttk.Label(pos_frame, text="0.00", font=('Arial', 10, 'bold'), foreground="#377df0")
            lbl.grid(row=2, column=col + 1, sticky="w", padx=5)
            self.tcp_labels[axis] = lbl

        ttk.Button(pos_frame, text="POZYCJA STARTOWA",
                   command=self.go_to_start_position).grid(
                       row=3, column=0, columnspan=3, sticky="ew", padx=(0, 3), pady=(8, 2))
        ttk.Button(pos_frame, text="ORBITOWANIE",
                   command=self.orbit_tcp).grid(
                       row=3, column=3, columnspan=3, sticky="ew", padx=(3, 0), pady=(8, 2))

        # 4. Kąty docelowe (IK)
        angles_header = ttk.Label(self.content_frame, text="Kąty docelowe (wynik IK)", style="Header.TLabel")
        self.angles_frame = ttk.LabelFrame(self.content_frame, labelwidget=angles_header, padding="10")
        self.angles_frame.grid(row=3, column=0, sticky="ew", pady=5, padx=5)
        self.angle_labels = {}
        labels_map = ['θ1', 'θ2', 'θ3', 'θ4', 'θ5']
        for i, axis in enumerate(labels_map):
            ttk.Label(self.angles_frame, text=f"{axis}:").grid(row=0, column=i * 2, sticky="e", pady=2)
            lbl = ttk.Label(self.angles_frame, text="0.00°", font=('Arial', 10))
            lbl.grid(row=0, column=i * 2 + 1, sticky="w", padx=5, pady=2)
            self.angle_labels[axis] = lbl

        # 5. Sterowanie kątami (Suwaki)
        control_header = ttk.Label(self.content_frame, text="Sterowanie kątami [°]", style="Header.TLabel")
        self.angle_control_frame = ttk.LabelFrame(self.content_frame, labelwidget=control_header, padding="10")
        self.angle_control_frame.grid(row=4, column=0, sticky="ew", pady=5, padx=5)

        self.angle_sliders = {}
        self.angle_value_labels = {}
        joint_defs = [
            ('th1', 'θ1 (X - Baza)'),
            ('th2', 'θ2 (Y - Ramię L2)'),
            ('th3', 'θ3 (Z - Ramię L3)'),
            ('th4', 'θ4 (E - Nadgarstek)'),
            ('th5', 'θ5 (A - Obrót)')
        ]

        for i, (key, label) in enumerate(joint_defs):
            ttk.Label(self.angle_control_frame, text=label).grid(row=i, column=0, sticky="w", pady=5)
            min_rad, max_rad = self.kin.limits[key]

            slider = tk.Scale(self.angle_control_frame, from_=math.degrees(min_rad + math.pi / 180), to=math.degrees(max_rad - math.pi / 180),
                              orient=tk.HORIZONTAL, resolution=0.01, length=200,
                              bg=COLORS['FRAME'], fg=COLORS['TEXT'], troughcolor=COLORS['BG'], highlightthickness=0,
                              command=lambda val, k=key: self.on_angle_slider_change(k, val))
            slider.set(0.0)
            slider.grid(row=i, column=1, padx=5, pady=5)
            self.angle_sliders[key] = slider

            val_lbl = ttk.Label(self.angle_control_frame, text="0.0°")
            val_lbl.grid(row=i, column=2, padx=5)
            self.angle_value_labels[key] = val_lbl

        self.live_control_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(self.angle_control_frame, text="WŁĄCZ LIVE (Transmisja ciągła)", variable=self.live_control_var,
                        command=self.toggle_live_control, style="TRadiobutton").grid(row=len(joint_defs), column=0, columnspan=3, pady=10, sticky="w")

        ttk.Button(self.angle_control_frame, text="DODAJ AKTUALNE KĄTY (do sekwencji)",
                   command=self.add_current_angles_to_sequence).grid(row=len(joint_defs) + 1, column=0, columnspan=3, pady=5, sticky="ew")

        # 6. Pozycja docelowa (Input XYZ)
        target_header = ttk.Label(self.content_frame, text="Pozycja docelowa [mm]", style="Header.TLabel")
        self.target_frame = ttk.LabelFrame(self.content_frame, labelwidget=target_header, padding="10")
        self.target_frame.grid(row=5, column=0, sticky="ew", pady=5, padx=5)

        input_defs = [
            ("X:", "200", "x_entry"),
            ("Y:", "150", "y_entry"),
            ("Z:", "20", "z_entry"),
            ("Pitch φ [°]:", "-90", "phi_entry"),
            ("Roll [°]:", "0", "roll_entry")
        ]
        for i, (lbl_txt, def_val, attr_name) in enumerate(input_defs):
            ttk.Label(self.target_frame, text=lbl_txt).grid(row=i, column=0, sticky="w", pady=5)
            entry = ttk.Entry(self.target_frame, width=15)
            entry.grid(row=i, column=1, padx=5)
            entry.insert(0, def_val)
            setattr(self, attr_name, entry)

        self.auto_phi_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(self.target_frame, text="Orientacja automatyczna", variable=self.auto_phi_var,
                        command=self.toggle_phi_entry, style="TRadiobutton").grid(row=5, column=0, columnspan=2, pady=5, sticky="w")

        btn_row = ttk.Frame(self.target_frame)
        btn_row.grid(row=6, column=0, columnspan=2, sticky="ew", pady=5)
        btn_row.columnconfigure((0, 1), weight=1, uniform="seq_btns")

        ttk.Button(btn_row, text="DODAJ PUNKT", command=self.add_point_to_sequence).grid(
            row=0, column=0, padx=(0, 3), pady=(0, 3), sticky="ew"
        )
        ttk.Button(btn_row, text="DODAJ LINIE", command=self.add_linear_trajectory_to_sequence).grid(
            row=0, column=1, padx=(3, 0), pady=(0, 3), sticky="ew"
        )
        ttk.Button(btn_row, text="RUCH PTP", command=self.send_position).grid(
            row=1, column=0, padx=(0, 3), pady=(0, 3), sticky="ew"
        )
        ttk.Button(btn_row, text="RUCH LINIOWY", command=self.send_position_linear).grid(
            row=1, column=1, padx=(3, 0), pady=(0, 3), sticky="ew"
        )
        ttk.Button(btn_row, text="DODAJ ORBITOWANIE", command=self.add_orbit_to_sequence).grid(
            row=2, column=0, columnspan=2, pady=(2, 0), sticky="ew"
        )
        self.toggle_phi_entry()

        # 7. Log
        log_header = ttk.Label(self.content_frame, text="Log komunikacji", style="Header.TLabel")
        log_frame = ttk.LabelFrame(self.content_frame, labelwidget=log_header, padding="10")
        log_frame.grid(row=7, column=0, sticky="ew", pady=5, padx=5)
        self.log_text = tk.Text(log_frame, height=10, width=50, bg=COLORS['FRAME'], fg=COLORS['TEXT'],
                                insertbackground=COLORS['TEXT'], selectbackground=COLORS['ACCENT'],
                                highlightbackground=COLORS['BORDER'], highlightthickness=1)
        self.log_text.grid(row=0, column=0, sticky="nswe")
        sb = ttk.Scrollbar(log_frame, orient=tk.VERTICAL, command=self.log_text.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.log_text['yscrollcommand'] = sb.set
        log_frame.grid_columnconfigure(0, weight=1)

        # 8. Programowanie sekwencyjne
        self._create_sequence_frame(self.content_frame, 8)

        # ================================================
        # ================= PRAWA KOLUMNA ===============
        # ================================================

        viz_frame = ttk.LabelFrame(right_frame, text="Wizualizacja 3D", padding="10")
        viz_frame.grid(row=0, column=0, sticky="nswe")

        self.fig = Figure(figsize=(7, 6), dpi=100, facecolor=COLORS['BG'])
        self.ax = self.fig.add_subplot(111, projection='3d')

        # Konfiguracja kolorów wykresu
        self.ax.set_facecolor(COLORS['BG'])
        for axis in [self.ax.xaxis, self.ax.yaxis, self.ax.zaxis]:
            axis.label.set_color(COLORS['TEXT'])
            axis.set_pane_color((0.14, 0.16, 0.24, 1.0))
            axis.set_tick_params(colors=COLORS['TEXT'])

        self.canvas = FigureCanvasTkAgg(self.fig, master=viz_frame)

        view_bar = ttk.Frame(viz_frame)
        view_bar.pack(side=tk.TOP, anchor="nw", pady=5, padx=5)
        ttk.Button(view_bar, text="Resetuj widok", command=self.reset_3d_view).pack(side=tk.LEFT)
        ttk.Button(view_bar, text="Widok X-Z", command=self.set_view_xz).pack(side=tk.LEFT, padx=(5, 0))
        ttk.Button(view_bar, text="Widok Y-Z", command=self.set_view_yz).pack(side=tk.LEFT, padx=(5, 0))

        self.canvas.get_tk_widget().config(bg=COLORS['BG'])
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Konfiguracja wag grid
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        main_frame.columnconfigure(0, weight=1)
        main_frame.columnconfigure(1, weight=1)
        main_frame.rowconfigure(0, weight=1)
        right_frame.rowconfigure(0, weight=1)
        right_frame.columnconfigure(0, weight=1)

        self.switch_control_mode()

    def setup_3d_plot(self):
        L_COL = "#c4cad0"
        self.ax.set_xlabel('X [mm]', color=L_COL)
        self.ax.set_ylabel('Y [mm]', color=L_COL)
        self.ax.set_zlabel('Z [mm]', color=L_COL)
        self.ax.set_title('Pozycja robota', color=L_COL)

        self.ax.set_xlim([-self.max_reach, self.max_reach])
        self.ax.set_ylim([-self.max_reach, self.max_reach])
        self.ax.set_zlim([0, self.max_reach])
        self.ax.view_init(elev=20, azim=45)

        # Siatka
        r = np.arange(-300, 301, 100)
        X, Y = np.meshgrid(r, r)
        self.ax.plot_wireframe(X, Y, np.zeros_like(X), alpha=0.1, color='gray', linewidth=0.5)

    def reset_3d_view(self):
        self.ax.set_proj_type('persp')
        self.ax.set_xlim([-self.max_reach, self.max_reach])
        self.ax.set_ylim([-self.max_reach, self.max_reach])
        self.ax.set_zlim([0, self.max_reach])
        self.ax.view_init(elev=20, azim=45)
        self.canvas.draw()

    def set_view_xz(self):
        # Kamera patrzy wzdłuż osi Y: X w prawo, Z do góry
        self.ax.set_proj_type('ortho')
        self.ax.view_init(elev=0, azim=-90)
        self.canvas.draw()

    def set_view_yz(self):
        # Kamera patrzy wzdłuż osi X: Y w prawo, Z do góry
        self.ax.set_proj_type('ortho')
        self.ax.view_init(elev=0, azim=0)
        self.canvas.draw()

    def update_3d_visualization(self):
        try:
            # Usunięcie starych elementów (linii i strzałek)
            for artist in self.plot_artists:
                if isinstance(artist, list):
                    for i in artist:
                        i.remove()
                else:
                    artist.remove()
            self.plot_artists.clear()

            # Pobranie pozycji
            angles = self.robot.get_current_angles()
            rads = [math.radians(a) for a in angles[:5]]

            # Pozycje węzłów
            positions = self.kin.get_joint_positions(*rads)

            # Orientacja TCP
            Te = self.kin.get_tcp_matrix(*rads)
            R = Te[:3, :3]

            # Szkielet robota
            xs, ys, zs = positions[:, 0], positions[:, 1], positions[:, 2]
            lines = self.ax.plot(xs, ys, zs, 'o-', linewidth=2, markersize=6, color='#377df0', markerfacecolor='lightblue')
            tcp = self.ax.scatter([xs[-1]], [ys[-1]], [zs[-1]], c="#cb0000", s=50, edgecolors='darkred', linewidths=2)

            # Strzałki osi TCP
            len_vec = 40.0
            tcp_x, tcp_y, tcp_z = xs[-1], ys[-1], zs[-1]

            ax_x = self.ax.quiver(tcp_x, tcp_y, tcp_z, R[0, 0], R[1, 0], R[2, 0], length=len_vec, color='b')
            ax_y = self.ax.quiver(tcp_x, tcp_y, tcp_z, R[0, 1], R[1, 1], R[2, 1], length=len_vec, color='g')
            ax_z = self.ax.quiver(tcp_x, tcp_y, tcp_z, R[0, 2], R[1, 2], R[2, 2], length=len_vec, color='r')

            self.plot_artists.extend([lines, tcp, ax_x, ax_y, ax_z])

            # Etykiety
            labels = ['Base', 'T1', 'T2', 'T3', '', '', 'TE']
            for i, pos in enumerate(positions):
                if i < len(labels):
                    txt = self.ax.text(pos[0], pos[1], pos[2], f'  {labels[i]}', fontsize=8, color="#c4cad0")
                    self.plot_artists.append(txt)

            self.canvas.draw()

        except Exception as e:
            if not hasattr(self, '_viz_err'):
                self.log(f"Błąd wizualizacji: {e}")
                self._viz_err = True

        self.root.after(50, self.update_3d_visualization)

    def log(self, message):
        self.log_text.insert(tk.END, f"[{time.strftime('%H:%M:%S')}] {message}\n")
        self.log_text.see(tk.END)

    def update_position_display(self, angles=None, log_message=None):
        def _update_ui():
            if log_message:
                if log_message == "#CONNECTION_LOST#":
                    self.status_label.config(text="Rozłączony (Błąd I/O)", foreground="red")
                    self.log("BŁĄD KRYTYCZNY: Utracono połączenie")
                else:
                    self.log(log_message)

            if angles:
                # Aktualizacja etykiet kątów
                for i, axis in enumerate(['X', 'Y', 'Z', 'E', 'S', 'A']):
                    if i < len(angles):
                        self.pos_labels[axis].config(text=f"{angles[i]:.2f}°")

                # Obliczanie pozycji tcp
                current_rads = [math.radians(a) for a in angles[:5]]
                tcp_matrix = self.kin.get_tcp_matrix(*current_rads)
                current_xyz = tcp_matrix[:3, 3]
                self.last_tcp_pos = current_xyz
                for i, axis in enumerate(['TCP_X', 'TCP_Y', 'TCP_Z']):
                    self.tcp_labels[axis].config(text=f"{current_xyz[i]:.2f}")

        # Limitowanie częstotliwości odświeżania GUI
        now = time.time() * 1000.0
        if log_message or (now - self.last_gui_update_time >= 200.0):
            self.last_gui_update_time = now
            self.root.after(0, _update_ui)

    def toggle_phi_entry(self):
        state = 'disabled' if self.auto_phi_var.get() else 'normal'
        self.phi_entry.config(state=state)

    def connect_robot(self):
        success, msg = self.robot.connect()
        self.status_label.config(text="Połączono" if success else "Rozłączony",
                                 foreground="green" if success else "red")
        if not success:
            messagebox.showerror("Błąd", msg)
        self.log(msg)
        self.is_connected = success

    def send_position(self):
        try:
            def safe_float(entry, default=0.0):
                txt = entry.get().strip().replace(',', '.')
                return float(txt) if txt else default

            x = safe_float(self.x_entry)
            y = safe_float(self.y_entry)
            z = safe_float(self.z_entry)

            if self.auto_phi_var.get():
                phi = None
            else:
                phi = safe_float(self.phi_entry)

            roll = safe_float(self.roll_entry)

            self.log(f"IK dla: X={x}, Y={y}, Z={z}, R={roll}")
            cur_rads = [math.radians(a) for a in self.robot.get_current_angles()[:5]]

            sol, info_msg = self.kin.solve_ik(x, y, z, tuple(cur_rads), phi_deg=phi, roll_deg=roll)

            if sol is None:
                error_text = info_msg if info_msg else "Nieznany błąd IK"
                messagebox.showerror("Błąd IK", f"Nie znaleziono rozwiązania:\n{error_text}")
                self.log(f"Błąd IK: {error_text}")
                return

            pos = self.kin.get_joint_positions(*sol)
            if pos[5][2] < -0.01 or pos[6][2] < -0.01:
                messagebox.showerror("Kolizja", "Rozwiązanie koliduje z podłożem!")
                return

            labels = ['θ1', 'θ2', 'θ3', 'θ4', 'θ5']
            for i, (val, lbl) in enumerate(zip(sol, labels)):
                self.angle_labels[lbl].config(text=f"{math.degrees(val):.2f}°")

            ok, msg = self.robot.send_target_angles(*sol)
            if ok:
                self.log(f"Wysłano konfigurację: {info_msg}")
            else:
                messagebox.showerror("Błąd komunikacji", msg)

        except ValueError as e:
            messagebox.showerror("Błąd danych", str(e))
        except KeyError as e:
            messagebox.showerror("Błąd GUI", f"Brak klucza w słowniku etykiet: {e}")
            self.log(f"DEBUG: Dostępne klucze: {list(self.angle_labels.keys())}")
        except Exception as e:
            self.log(f"Nieoczekiwany błąd: {e}")
            messagebox.showerror("Błąd krytyczny", str(e))

    def execute_linear_trajectory(self, trajectory_joints, delay_ms=15, update_sequence_ui=False, burst_size=32):
        """
        Uruchamia nieblokujące strumieniowanie paczkowe punktów trajektorii
        z kontrolą przepływu opartą o liczbę wolnych slotów w kolejce ESP32.
        """
        if self.sequence_timer:
            self.root.after_cancel(self.sequence_timer)
            self.sequence_timer = None

        self.trajectory_buffer = list(trajectory_joints)
        self.trajectory_index = 0
        self.sequence_playing = True
        self._burst_size = max(1, int(burst_size))
        self._update_sequence_ui = update_sequence_ui

        self.log(
            f"Rozpoczęto strumieniowanie paczkowe: {len(self.trajectory_buffer)} punktów "
            f"(paczkami do {self._burst_size}, interwał {delay_ms} ms)."
        )
        self._stream_trajectory_point(delay_ms)

    def _stream_trajectory_point(self, delay_ms):
        """
        Wysyła paczkę punktów mieszczącą się w dostępnym marginesie kolejki FIFO
        na ESP32 i podświetla aktualny krok na liście sekwencji.
        """
        if not self.sequence_playing:
            return

        if self.trajectory_index >= len(self.trajectory_buffer):
            self.stop_sequence("Zakończono wysyłanie trajektorii do bufora ESP32")
            return

        queue_margin = 8
        sent_in_burst = 0
        last_sent_index = None

        while self.trajectory_index < len(self.trajectory_buffer) and sent_in_burst < self._burst_size:
            with self.robot.lock:
                available = self.robot.esp_queue_free - queue_margin

            if available <= 0:
                break

            target_angles = self.trajectory_buffer[self.trajectory_index]
            ok, _ = self.robot.send_target_angles(*target_angles)
            if not ok:
                break

            with self.robot.lock:
                self.robot.esp_queue_free = max(0, self.robot.esp_queue_free - 1)

            last_sent_index = self.trajectory_index
            self.trajectory_index += 1
            sent_in_burst += 1

            if sent_in_burst < self._burst_size and self.trajectory_index < len(self.trajectory_buffer):
                time.sleep(0.002)

        if self._update_sequence_ui and last_sent_index is not None:
            seq_map = getattr(self, '_trajectory_seq_map', None)
            if seq_map and last_sent_index < len(seq_map):
                self.current_sequence_index = seq_map[last_sent_index]
            else:
                self.current_sequence_index = last_sent_index
            self._update_sequence_display(self.current_sequence_index)

        next_delay = delay_ms if sent_in_burst > 0 else max(delay_ms, 25)
        self.sequence_timer = self.root.after(
            next_delay, lambda: self._stream_trajectory_point(delay_ms)
        )

    def send_position_linear(self):
        try:
            def safe_float(entry, default=0.0):
                txt = entry.get().strip().replace(',', '.')
                return float(txt) if txt else default

            x = safe_float(self.x_entry)
            y = safe_float(self.y_entry)
            z = safe_float(self.z_entry)
            phi = safe_float(self.phi_entry) if not self.auto_phi_var.get() else None
            roll = safe_float(self.roll_entry)

            cur_rads = [math.radians(a) for a in self.robot.get_current_angles()[:5]]

            T_tcp = self.kin.get_tcp_matrix(*cur_rads)
            pos = T_tcp[:3, 3]

            a_x, a_y, a_z = T_tcp[0, 2], T_tcp[1, 2], T_tcp[2, 2]
            th1_base = math.atan2(pos[1], pos[0])
            a_radial = a_x * math.cos(th1_base) + a_y * math.sin(th1_base)
            fi_rad = math.atan2(a_z, a_radial)

            start_pose = (pos[0], pos[1], pos[2], math.degrees(fi_rad), math.degrees(cur_rads[4]))
            end_pose = (x, y, z, phi, roll)

            self.log(f"Synteza trajektorii liniowej TCP: X={x}, Y={y}, Z={z}")

            trajectory, msg = self.kin.generate_linear_trajectory(start_pose, end_pose, tuple(cur_rads))

            if trajectory is None:
                messagebox.showerror("Niestabilność kinematyczna", f"Błąd solvera IK:\n{msg}")
                self.log(f"Przerwano procedurę: {msg}")
                return

            self.log(f"Strumieniowanie danych: {len(trajectory)} węzłów przestrzennych.")
            self.execute_linear_trajectory(trajectory, delay_ms=15, update_sequence_ui=False, burst_size=32)

        except ValueError as e:
            messagebox.showerror("Błąd preprocesingu", str(e))
        except Exception as e:
            self.log(f"Błąd algorytmu: {e}")
            messagebox.showerror("Błąd krytyczny", str(e))

    def on_angle_slider_change(self, key, val):
        angle = float(val)
        self.angle_value_labels[key].config(text=f"{angle:.1f}°")

        # Szybkie sprawdzenie kolizji dla suwaków przez FK
        rads = [math.radians(self.angle_sliders[k].get()) for k in ['th1', 'th2', 'th3', 'th4', 'th5']]
        pos = self.kin.get_joint_positions(*rads)
        min_z = np.min(pos[:, 2])

        is_collision = min_z < 0
        color = 'red' if is_collision else 'green'
        self.angle_value_labels[key].config(foreground=color)

        if is_collision and not self._last_collision_state:
            self.log(f"OSTRZEŻENIE: Kolizja Z={min_z:.1f}mm")
        self._last_collision_state = is_collision

    def switch_control_mode(self):
        mode = self.control_mode.get()
        self.stop_continuous_send()
        self.live_control_var.set(False)

        if mode == 'position':
            self.target_frame.grid()
            self.angle_control_frame.grid_remove()
            self.angles_frame.grid()
            self.log("Tryb: Pozycja (XYZ)")
        else:
            cur = self.robot.get_current_angles()
            for i, k in enumerate(['th1', 'th2', 'th3', 'th4']):
                self.angle_sliders[k].set(cur[i])

            self.target_frame.grid_remove()
            self.angle_control_frame.grid()
            self.angles_frame.grid_remove()
            self.log("Tryb: Kąty (Joints)")

    def start_continuous_send(self):
        self.angle_send_active = True
        self.send_angles_continuously()

    def stop_continuous_send(self):
        self.angle_send_active = False
        if self.angle_send_timer:
            self.root.after_cancel(self.angle_send_timer)
            self.angle_send_timer = None

    def go_to_start_position(self):
        if not self.is_connected:
            messagebox.showwarning("Info", "Brak połączenia")
            return

        if self.live_control_var.get():
            self.live_control_var.set(False)
        self.stop_continuous_send()
        if self.sequence_playing:
            self.stop_sequence("Przerwano: powrót do pozycji startowej")

        for key, deg in zip(['th1', 'th2', 'th3', 'th4', 'th5'], self.START_POSITION_DEG):
            self.angle_sliders[key].set(deg)

        rads = [math.radians(d) for d in self.START_POSITION_DEG]
        ok, msg = self.robot.send_target_angles(*rads)
        self.log("Pozycja startowa: " + msg)

    def orbit_tcp(self):
        if not self.is_connected:
            messagebox.showwarning("Info", "Brak połączenia")
            return

        if self.live_control_var.get():
            self.live_control_var.set(False)
        self.stop_continuous_send()
        if self.sequence_playing:
            self.stop_sequence("Przerwano: orbitowanie TCP")

        cur_rads = [math.radians(a) for a in self.robot.get_current_angles()[:5]]
        traj, info = self.kin.generate_orbit_trajectory(cur_rads)
        if traj is None:
            self.log(f"Orbitowanie: {info}")
            messagebox.showerror("Orbitowanie", info)
            return

        self.log(f"Orbitowanie: φ {info['phi0']:.1f}° → {info['phi_max']:.1f}° → "
                 f"{info['phi_min']:.1f}° → {info['phi0']:.1f}°, {info['points']} punktów"
                 + (", ze zmianą łokcia" if info['elbow_changed'] else ""))
        self.execute_linear_trajectory(traj, delay_ms=self.ORBIT_DELAY_MS)

    def send_angles_continuously(self):
        if not self.angle_send_active:
            return

        rads = [math.radians(self.angle_sliders[k].get()) for k in ['th1', 'th2', 'th3', 'th4', 'th5']]
        pos = self.kin.get_joint_positions(*rads)

        if np.min(pos[:, 2]) < 0:
            if not self._collision_warning_shown:
                self.log("KRYTYCZNE: Ruch zablokowany (Kolizja)")
                self._collision_warning_shown = True
        else:
            if self._collision_warning_shown:
                self.log("Strefa bezpieczna")
                self._collision_warning_shown = False

            t = time.time()
            if not hasattr(self, '_last_snd') or t - self._last_snd >= 0.2:
                self.robot.send_target_angles(*rads)
                self._last_snd = t

        self.angle_send_timer = self.root.after(50, self.send_angles_continuously)

    def on_closing(self):
        self.is_connected = False
        self.stop_continuous_send()
        self.stop_sequence("APP CLOSE")
        self.robot.close()
        self.root.destroy()

    # --- PROGRAMOWANIE SEKWENCYJNE ---

    def toggle_live_control(self):
        if self.live_control_var.get():
            if self.sequence_playing:
                self.live_control_var.set(False)
                return
            self.start_continuous_send()
        else:
            self.stop_continuous_send()

    def _create_sequence_frame(self, master, row):
        frame = ttk.LabelFrame(master, text="Rejestrator/Odtwarzacz sekwencji", padding="10")
        frame.grid(row=row, column=0, sticky="nsew", pady=5, padx=5)
        frame.columnconfigure(0, weight=1)

        ctrl = tk.Frame(frame, bg="#262a3e")
        ctrl.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 5))
        ctrl.columnconfigure((0, 5), weight=1)

        ttk.Button(ctrl, text="WCZYTAJ", command=self.load_sequence_from_json).grid(row=0, column=1, padx=4)
        ttk.Button(ctrl, text="ZAPISZ", command=self.save_sequence_to_json).grid(row=0, column=2, padx=4)
        ttk.Button(ctrl, text="WYCZYŚĆ", command=self.clear_sequence).grid(row=0, column=3, padx=4)
        self.play_button = ttk.Button(ctrl, text="START", command=self.play_sequence, style='Play.TButton')
        self.play_button.grid(row=0, column=4, padx=4)

        ttk.Separator(frame, orient='horizontal').grid(row=1, column=0, columnspan=2, sticky='ew', pady=5)

        cnv = tk.Canvas(frame, borderwidth=0, background="#262a3e", highlightthickness=0)
        vsb = ttk.Scrollbar(frame, orient="vertical", command=cnv.yview)

        self.sequence_list_frame = ttk.Frame(cnv, padding="5", style='TLabelframe')
        self.sequence_list_frame.columnconfigure(0, weight=1)

        self.canvas_window_seq = cnv.create_window((0, 0), window=self.sequence_list_frame, anchor="nw", width=1)
        cnv.configure(yscrollcommand=vsb.set)

        cnv.grid(row=2, column=0, sticky="nswe")
        vsb.grid(row=2, column=1, sticky="ns")
        frame.rowconfigure(2, weight=1)

        self.sequence_list_frame.bind("<Configure>", lambda e: cnv.configure(scrollregion=cnv.bbox("all")))
        cnv.bind("<Configure>", lambda e: cnv.itemconfig(self.canvas_window_seq, width=e.width - vsb.winfo_width()))

        self._update_sequence_display()

    def clear_sequence(self):
        if self.sequence_playing:
            self.stop_sequence("Przerwano: wyczyszczono sekwencję")
        self.sequence_data.clear()
        self.current_sequence_index = 0
        self._update_sequence_display()
        self.log("Wyczyszczono listę sekwencji.")

    def _get_sequence_reference_state(self):
        """
        Zwraca kąty [rad] oraz pozę (X, Y, Z, Phi_deg, Roll_deg) ostatniego punktu
        w sekwencji (lub aktualnego stanu robota, jeśli sekwencja jest pusta).
        """
        if not self.sequence_data:
            cur_rads = tuple(math.radians(a) for a in self.robot.get_current_angles()[:5])
            T_tcp = self.kin.get_tcp_matrix(*cur_rads)
            pos = T_tcp[:3, 3]
            a_x, a_y, a_z = T_tcp[0, 2], T_tcp[1, 2], T_tcp[2, 2]
            th1_base = math.atan2(pos[1], pos[0])
            a_radial = a_x * math.cos(th1_base) + a_y * math.sin(th1_base)
            fi_deg = math.degrees(math.atan2(a_z, a_radial))
            pose = (float(pos[0]), float(pos[1]), float(pos[2]), fi_deg, math.degrees(cur_rads[4]))
            return cur_rads, pose

        last_rads = tuple(math.radians(a) for a in self.robot.get_current_angles()[:5])
        for pt in self.sequence_data:
            move_type = pt.get('Move', 'PTP').upper()
            try:
                if pt.get('Joints'):
                    raw_joints = list(pt['Joints'])
                    if len(raw_joints) == 4:
                        raw_joints.append(0.0)
                    last_rads = tuple(math.radians(d) for d in raw_joints[:5])
                elif move_type == 'ORBIT':
                    orbit_traj, _ = self.kin.generate_orbit_trajectory(last_rads)
                    if orbit_traj:
                        last_rads = tuple(orbit_traj[-1])
                else:
                    phi = pt['Fi'] if not pt.get('Auto_Fi', False) else None
                    roll = pt.get('Rol', 0.0)
                    sol, _ = self.kin.solve_ik(pt['X'], pt['Y'], pt['Z'], last_rads, phi_deg=phi, roll_deg=roll)
                    if sol:
                        last_rads = sol
            except Exception:
                continue

        T_tcp = self.kin.get_tcp_matrix(*last_rads)
        pos = T_tcp[:3, 3]
        a_x, a_y, a_z = T_tcp[0, 2], T_tcp[1, 2], T_tcp[2, 2]
        th1_base = math.atan2(pos[1], pos[0])
        a_radial = a_x * math.cos(th1_base) + a_y * math.sin(th1_base)
        fi_deg = math.degrees(math.atan2(a_z, a_radial))
        pose = (float(pos[0]), float(pos[1]), float(pos[2]), fi_deg, math.degrees(last_rads[4]))
        return last_rads, pose

    def add_orbit_to_sequence(self):
        try:
            ref_rads, ref_pose = self._get_sequence_reference_state()
            traj, info = self.kin.generate_orbit_trajectory(ref_rads)
            if traj is None:
                messagebox.showerror("Orbitowanie", f"Nie można dodać kroku ORBIT:\n{info}")
                self.log(f"Odrzucono krok [ORBIT]: {info}")
                return

            tcp_x, tcp_y, tcp_z = info.get("tcp", ref_pose[:3])
            self.sequence_data.append({
                "X": round(float(tcp_x), 2),
                "Y": round(float(tcp_y), 2),
                "Z": round(float(tcp_z), 2),
                "Fi": round(float(info.get("phi0", ref_pose[3])), 2),
                "Auto_Fi": False,
                "Rol": round(float(ref_pose[4]), 2),
                "Move": "ORBIT"
            })
            self._update_sequence_display()
            self.log(
                f"Dodano krok [ORBIT] (φ {info['phi0']:.1f}° → {info['phi_max']:.1f}° → "
                f"{info['phi_min']:.1f}° → {info['phi0']:.1f}°, {info['points']} pkt)."
            )
        except Exception as e:
            self.log(f"Błąd dodawania kroku ORBIT: {e}")
            messagebox.showerror("Błąd", str(e))

    def add_point_to_sequence(self):
        try:
            x = float(self.x_entry.get().strip().replace(',', '.'))
            y = float(self.y_entry.get().strip().replace(',', '.'))
            z = float(self.z_entry.get().strip().replace(',', '.'))
            auto = self.auto_phi_var.get()
            phi = None if auto else float(self.phi_entry.get().strip().replace(',', '.'))
            roll = float(self.roll_entry.get().strip().replace(',', '.'))

            ref_rads, _ = self._get_sequence_reference_state()
            sol, info_msg = self.kin.solve_ik(x, y, z, ref_rads, phi_deg=phi, roll_deg=roll)

            if sol:
                self.sequence_data.append({
                    "X": x,
                    "Y": y,
                    "Z": z,
                    "Fi": phi if phi is not None else 0.0,
                    "Auto_Fi": auto,
                    "Rol": roll,
                    "Move": "PTP"
                })
                self._update_sequence_display()
                self.log(f"Dodano punkt [PTP]: {info_msg}")
            else:
                messagebox.showerror("Błąd", f"Pozycja nieosiągalna:\n{info_msg}")
        except ValueError:
            pass

    def add_linear_trajectory_to_sequence(self):
        try:
            def safe_float(entry, default=0.0):
                txt = entry.get().strip().replace(',', '.')
                return float(txt) if txt else default

            x = safe_float(self.x_entry)
            y = safe_float(self.y_entry)
            z = safe_float(self.z_entry)
            auto = self.auto_phi_var.get()
            phi = None if auto else safe_float(self.phi_entry)
            roll = safe_float(self.roll_entry)

            ref_rads, start_pose = self._get_sequence_reference_state()
            end_pose = (x, y, z, phi, roll)

            trajectory, msg = self.kin.generate_linear_trajectory(start_pose, end_pose, ref_rads)
            if trajectory is None:
                messagebox.showerror("Niestabilność kinematyczna", f"Błąd walidacji odcinka LIN:\n{msg}")
                self.log(f"Odrzucono odcinek [LIN]: {msg}")
                return

            self.sequence_data.append({
                "X": x,
                "Y": y,
                "Z": z,
                "Fi": phi if phi is not None else 0.0,
                "Auto_Fi": auto,
                "Rol": roll,
                "Move": "LIN"
            })
            self._update_sequence_display()
            self.log(f"Dodano odcinek [LIN] do: X={x}, Y={y}, Z={z}")

        except ValueError as e:
            messagebox.showerror("Błąd preprocesingu", str(e))
        except Exception as e:
            self.log(f"Błąd algorytmu: {e}")
            messagebox.showerror("Błąd krytyczny", str(e))

    def add_current_angles_to_sequence(self):
        rads = [math.radians(self.angle_sliders[k].get()) for k in ['th1', 'th2', 'th3', 'th4', 'th5']]
        pos = self.kin.get_joint_positions(*rads)[-1]
        fi_rad = math.atan2(math.sin(sum(rads[1:4])), math.cos(sum(rads[1:4])))
        roll_val = self.angle_sliders['th5'].get()

        self.sequence_data.append({
            "X": round(pos[0], 2),
            "Y": round(pos[1], 2),
            "Z": round(pos[2], 2),
            "Fi": round(math.degrees(fi_rad), 2),
            "Rol": round(roll_val, 2),
            "Auto_Fi": False,
            "Move": "PTP",
            "Joints": [math.degrees(r) for r in rads]
        })
        self._update_sequence_display()

    def play_sequence(self, min_joint_delta_deg=1.5, lin_step_mm=3.0):
        """
        Rozwija wysokopoziomową listę kroków sekwencji (PTP, LIN oraz ORBIT) do pełnej trajektorii
        złączowej, filtruje nadmiarowe węzły pośrednie i wysyła ją paczkowo do ESP32.
        """
        if not self.is_connected:
            messagebox.showwarning("Info", "Brak połączenia")
            return

        if self.live_control_var.get():
            self.live_control_var.set(False)
            self.stop_continuous_send()

        if self.sequence_playing:
            self.stop_sequence()
            return

        if not self.sequence_data:
            return

        self.current_sequence_index = 0
        self.play_button.config(text="STOP SEKWENCJI", style='Stop.TButton')

        raw_points = []
        point_seq_indices = []
        point_protected = []
        last_rads = tuple(math.radians(a) for a in self.robot.get_current_angles()[:5])

        for seq_idx, pt in enumerate(self.sequence_data):
            move_type = pt.get('Move', 'PTP').upper()
            try:
                if pt.get('Joints'):
                    raw_joints = list(pt['Joints'])
                    if len(raw_joints) == 4:
                        raw_joints.append(0.0)
                    rads = tuple(math.radians(d) for d in raw_joints[:5])
                    raw_points.append(rads)
                    point_seq_indices.append(seq_idx)
                    point_protected.append(True)
                    last_rads = rads

                elif move_type == 'ORBIT':
                    orbit_traj, info = self.kin.generate_orbit_trajectory(last_rads)
                    if orbit_traj is None:
                        self.stop_sequence(f"Błąd odcinka ORBIT w kroku {seq_idx + 1}: {info}")
                        return

                    start_k = 1 if raw_points and len(orbit_traj) > 1 else 0
                    for q in orbit_traj[start_k:]:
                        raw_points.append(tuple(q))
                        point_seq_indices.append(seq_idx)
                        point_protected.append(True)
                    last_rads = tuple(orbit_traj[-1])

                elif move_type == 'LIN':
                    T_tcp = self.kin.get_tcp_matrix(*last_rads)
                    pos = T_tcp[:3, 3]
                    a_x, a_y, a_z = T_tcp[0, 2], T_tcp[1, 2], T_tcp[2, 2]
                    th1_base = math.atan2(pos[1], pos[0])
                    a_radial = a_x * math.cos(th1_base) + a_y * math.sin(th1_base)
                    fi_deg = math.degrees(math.atan2(a_z, a_radial))

                    start_pose = (float(pos[0]), float(pos[1]), float(pos[2]), fi_deg, math.degrees(last_rads[4]))
                    phi = pt['Fi'] if not pt.get('Auto_Fi', False) else None
                    roll = pt.get('Rol', 0.0)
                    end_pose = (pt['X'], pt['Y'], pt['Z'], phi, roll)

                    seg_traj, msg = self.kin.generate_linear_trajectory(
                        start_pose, end_pose, last_rads, step_size_mm=lin_step_mm
                    )
                    if seg_traj is None:
                        self.stop_sequence(f"Błąd odcinka LIN w kroku {seq_idx + 1}: {msg}")
                        return

                    start_k = 1 if raw_points and len(seg_traj) > 1 else 0
                    for q in seg_traj[start_k:]:
                        raw_points.append(tuple(q))
                        point_seq_indices.append(seq_idx)
                        point_protected.append(False)
                    last_rads = tuple(seg_traj[-1])

                else:  # PTP
                    phi = pt['Fi'] if not pt.get('Auto_Fi', False) else None
                    roll = pt.get('Rol', 0.0)
                    sol, msg = self.kin.solve_ik(
                        pt['X'], pt['Y'], pt['Z'], last_rads, phi_deg=phi, roll_deg=roll
                    )
                    if sol is None:
                        self.stop_sequence(f"Błąd IK (PTP) w kroku {seq_idx + 1}: {msg}")
                        return
                    raw_points.append(tuple(sol))
                    point_seq_indices.append(seq_idx)
                    point_protected.append(True)
                    last_rads = tuple(sol)

            except Exception as e:
                self.stop_sequence(f"Błąd przetwarzania kroku {seq_idx + 1}: {e}")
                return

        if not raw_points:
            self.stop_sequence("Błąd: Pusta lub niepoprawna sekwencja")
            return

        min_delta_rad = math.radians(min_joint_delta_deg)
        filtered_points = [raw_points[0]]
        filtered_seq_map = [point_seq_indices[0]]

        for idx in range(1, len(raw_points) - 1):
            is_step_boundary = (
                point_seq_indices[idx] != point_seq_indices[idx - 1]
                or point_seq_indices[idx] != point_seq_indices[idx + 1]
            )
            candidate = raw_points[idx]
            prev = filtered_points[-1]
            max_diff = max(
                abs((candidate[j] - prev[j] + math.pi) % (2 * math.pi) - math.pi)
                for j in range(5)
            )
            if is_step_boundary or point_protected[idx] or max_diff >= min_delta_rad:
                filtered_points.append(candidate)
                filtered_seq_map.append(point_seq_indices[idx])

        if len(raw_points) > 1:
            filtered_points.append(raw_points[-1])
            filtered_seq_map.append(point_seq_indices[-1])

        self._trajectory_seq_map = filtered_seq_map
        self.log(
            f"Odtwarzanie sekwencji ({len(self.sequence_data)} kroków -> "
            f"{len(filtered_points)} węzłów sterujących)."
        )
        self.execute_linear_trajectory(
            filtered_points, delay_ms=15, update_sequence_ui=True, burst_size=32
        )

    def load_sequence_from_json(self):
        f = filedialog.askopenfilename(filetypes=[("JSON", "*.json")])
        if f:
            try:
                with open(f, 'r', encoding='utf-8') as fp:
                    self.sequence_data = json.load(fp)
                self._update_sequence_display()
                self.log(f"Wczytano {len(self.sequence_data)} pkt")
            except Exception as e:
                messagebox.showerror("Błąd", str(e))

    def save_sequence_to_json(self):
        f = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("JSON", "*.json")])
        if f:
            try:
                with open(f, 'w', encoding='utf-8') as fp:
                    json.dump(self.sequence_data, fp, indent=4)
                self.log("Zapisano sekwencję")
            except Exception as e:
                messagebox.showerror("Błąd zapisu", str(e))

    def stop_sequence(self, msg="Stop"):
        self.sequence_playing = False
        if self.sequence_timer:
            self.root.after_cancel(self.sequence_timer)
            self.sequence_timer = None
        if self.play_button:
            self.play_button.config(text="START", style='Play.TButton')
        self.log(msg)
        self._update_sequence_display()

    def remove_point(self, idx):
        del self.sequence_data[idx]
        self._update_sequence_display()

    def _update_sequence_display(self, highlight_idx=None):
        for w in self.sequence_list_frame.winfo_children():
            w.destroy()

        if not self.sequence_data:
            ttk.Label(self.sequence_list_frame, text="Brak punktów").grid(row=0, column=0, padx=5)
            return

        for i, pt in enumerate(self.sequence_data):
            is_hl = (i == highlight_idx and self.sequence_playing)
            fg = "#FFD700" if is_hl else "#c4cad0"
            style = 'TButton' if is_hl else 'TLabelframe'
            move_tag = pt.get('Move', 'PTP').upper()

            f = ttk.Frame(self.sequence_list_frame, padding="5", relief=tk.SOLID, borderwidth=1, style=style)
            f.grid(row=i, column=0, sticky="ew", pady=2)
            f.columnconfigure(1, weight=1)

            ttk.Label(
                f, text=f"PKT {i + 1} [{move_tag}]", font=('Arial', 10, 'bold'), foreground=fg
            ).grid(row=0, column=0, sticky="w")
            txt = f"X:{pt['X']:.1f} Y:{pt['Y']:.1f} Z:{pt['Z']:.1f}"
            ttk.Label(f, text=txt, foreground=fg).grid(row=1, column=0, sticky="w")
            ttk.Button(f, text="✕", width=2, command=lambda x=i: self.remove_point(x)).grid(
                row=0, column=1, rowspan=2, sticky="e"
            )

def main():
    root = tk.Tk()
    app = RobotControlGUI(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    root.mainloop()

if __name__ == "__main__":
    main()