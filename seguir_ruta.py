import math
from carla.client import make_carla_client, VehicleControl
from carla.settings import CarlaSettings

def normalizar_angulo(angulo):
    """ Mantiene el error del ángulo entre -180 y 180 grados para evitar giros bruscos """
    while angulo > 180: angulo -= 360
    while angulo < -180: angulo += 360
    return angulo

def conduccion_autonoma():
    # Cargar los puntos grabados
    waypoints = []
    try:
        with open("mis_waypoints.txt", "r") as f:
            for linea in f:
                x, y = linea.strip().split(',')
                waypoints.append((float(x), float(y)))
        print(f"Cargados {len(waypoints)} waypoints. Encendiendo motores...")
    except FileNotFoundError:
        print("Error: No se encontró el archivo 'mis_waypoints.txt'. Graba la ruta primero.")
        return

    with make_carla_client('localhost', 2000) as client:
        settings = CarlaSettings()
        settings.set(SynchronousMode=True)
        client.load_settings(settings)
        client.start_episode(0)

        indice_wp = 0 # Empezamos buscando el primer punto
        
        # --- PARÁMETROS DE SINTONIZACIÓN (TUNING) ---
        # Modifica estos valores para mejorar tu tiempo
        velocidad_objetivo = 20.0  # Velocidad deseada en km/h
        Kp_direccion = 0.05        # Constante Proporcional para el volante
        Kp_velocidad = 0.08        # Constante Proporcional para el acelerador
        distancia_lookahead = 7.0  # Distancia mínima para saltar al siguiente waypoint
        
        try:
            while True:
                measurements, _ = client.read_data()
                loc = measurements.player_measurements.transform.location
                rot = measurements.player_measurements.transform.rotation
                
                # Velocidad actual (viene en m/s, se pasa a km/h)
                vel_actual = measurements.player_measurements.forward_speed * 3.6 

                # 1. ACTUALIZAR EL OBJETIVO (Lookahead)
                target_x, target_y = waypoints[indice_wp]
                distancia_al_wp = math.hypot(target_x - loc.x, target_y - loc.y)
                
                if distancia_al_wp < distancia_lookahead:
                    indice_wp += 1 # Pasar al siguiente punto
                    if indice_wp >= len(waypoints):
                        print("¡Circuito completado!")
                        break
                    target_x, target_y = waypoints[indice_wp]

                # 2. CONTROL LATERAL (Dirección / Volante)
                dx = target_x - loc.x
                dy = target_y - loc.y
                angulo_deseado = math.degrees(math.atan2(dy, dx))
                
                # Diferencia entre a dónde miro (rot.yaw) y a dónde debo ir
                error_angulo = normalizar_angulo(angulo_deseado - rot.yaw)
                
                # Calcular movimiento del volante
                steer_cmd = Kp_direccion * error_angulo
                steer_cmd = max(-1.0, min(1.0, steer_cmd)) # Limitar hardware de -1 a 1

                # 3. CONTROL LONGITUDINAL (Acelerador / Freno)
                error_velocidad = velocidad_objetivo - vel_actual
                
                throttle_cmd = Kp_velocidad * error_velocidad
                throttle_cmd = max(0.0, min(1.0, throttle_cmd))
                
                brake_cmd = 0.0
                # Si va muy rápido (o hay que dar una curva cerrada), frenar
                if error_velocidad < -3.0 or abs(error_angulo) > 30.0: 
                    brake_cmd = 0.6
                    throttle_cmd = 0.0

                # 4. ENVIAR COMANDOS
                control = VehicleControl()
                control.steer = steer_cmd
                control.throttle = throttle_cmd
                control.brake = brake_cmd
                
                client.send_control(control)

        except KeyboardInterrupt:
            print("\nConducción autónoma detenida.")

if __name__ == '__main__':
    conduccion_autonoma()