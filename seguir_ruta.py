import math
from carla.client import make_carla_client, VehicleControl
from carla.settings import CarlaSettings

def normalizar_angulo(angulo):
    while angulo > 180: angulo -= 360
    while angulo < -180: angulo += 360
    return angulo

def conduccion_autonoma():
    waypoints = []
    try:
        with open("mis_waypoints.txt", "r") as f:
            for linea in f:
                linea = linea.strip()
                if not linea or linea.lower().startswith('x'):
                    continue
                datos = linea.split(',')
                if len(datos) >= 2: 
                    waypoints.append((float(datos[0]), float(datos[1])))
    except Exception as e:
        print("Error:", e)
        return

    with make_carla_client('localhost', 2000, timeout=15) as client:
        settings = CarlaSettings()
        # ACTIVADO: Obliga a que la física del carro avance al mismo tiempo que el código
        settings.set(SynchronousMode=True) 
        settings.set(NumberOfVehicles=0)    
        settings.set(NumberOfPedestrians=0)
        client.load_settings(settings)
        client.start_episode(0)

        measurements, _ = client.read_data()
        loc_inicial = measurements.player_measurements.transform.location
        
        distancia_minima = float('inf')
        indice_wp = 0
        for i, wp in enumerate(waypoints):
            dist = math.hypot(wp[0] - loc_inicial.x, wp[1] - loc_inicial.y)
            if dist < distancia_minima:
                distancia_minima = dist
                indice_wp = i
        
        indice_wp = min(indice_wp + 2, len(waypoints) - 1)
        print(f"\n--- REPORTE INICIAL ---")
        print(f"Mi posición actual: X={loc_inicial.x:.1f}, Y={loc_inicial.y:.1f}")
        print(f"Buscando waypoint {indice_wp}: X={waypoints[indice_wp][0]:.1f}, Y={waypoints[indice_wp][1]:.1f}")
        print(f"-----------------------\n")
        
        velocidad_objetivo = 40.0  
        Kp_direccion = 0.05        
        Kp_velocidad = 0.15        
        distancia_lookahead = 4.0  
        contador_prints = 0
        
        try:
            while True:
                measurements, _ = client.read_data()
                loc = measurements.player_measurements.transform.location
                rot = measurements.player_measurements.transform.rotation
                vel_actual = measurements.player_measurements.forward_speed * 3.6 

                target_x, target_y = waypoints[indice_wp]
                distancia_al_wp = math.hypot(target_x - loc.x, target_y - loc.y)
                
                if distancia_al_wp < distancia_lookahead:
                    indice_wp += 1 
                    if indice_wp >= len(waypoints):
                        print("¡Circuito completado con éxito!")
                        break
                    target_x, target_y = waypoints[indice_wp]

                dx = target_x - loc.x
                dy = target_y - loc.y
                angulo_deseado = math.degrees(math.atan2(dy, dx))
                error_angulo = normalizar_angulo(angulo_deseado - rot.yaw)
                
                steer_cmd = max(-1.0, min(1.0, Kp_direccion * error_angulo)) 
                error_velocidad = velocidad_objetivo - vel_actual
                throttle_cmd = max(0.0, min(1.0, Kp_velocidad * error_velocidad))
                
                brake_cmd = 0.0
                if error_velocidad < -3.0: 
                    brake_cmd = 0.5
                    throttle_cmd = 0.0
                elif abs(error_angulo) > 40.0 and vel_actual > 15.0: 
                    brake_cmd = 0.6
                    throttle_cmd = 0.0

                control = VehicleControl()
                control.steer = steer_cmd
                control.throttle = throttle_cmd
                control.brake = brake_cmd
                
                # ¡SEGUROS MECÁNICOS DESACTIVADOS! (La clave para que arranque)
                control.hand_brake = False
                control.reverse = False

                client.send_control(control)
                
                # Telemetría en vivo (imprime datos cada cierto tiempo)
                contador_prints += 1
                if contador_prints % 15 == 0:
                    print(f"Vel: {vel_actual:.1f} km/h | Accel: {throttle_cmd:.1f} | Freno: {brake_cmd:.1f} | Volante: {steer_cmd:.1f} | Dist. objetivo: {distancia_al_wp:.1f}m")

        except KeyboardInterrupt:
            print("\nConducción autónoma detenida manualmente.")

if __name__ == '__main__':
    conduccion_autonoma()