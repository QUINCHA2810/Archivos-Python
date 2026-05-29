import pygame
import math
from carla.client import make_carla_client
from carla.settings import CarlaSettings
from carla.client import VehicleControl

def grabar_waypoints():
    pygame.init()
    pantalla = pygame.display.set_mode((350, 200))
    pygame.display.set_caption("WASD para manejar. ESC para guardar")

    archivo = open("mis_waypoints.txt", "w")
    ultimo_x, ultimo_y = 0.0, 0.0
    puntos_guardados = 0

    print("Conectando al servidor para GRABAR...")
    try:
        with make_carla_client('localhost', 2000, timeout=100) as client:
            settings = CarlaSettings()
            # VOLVEMOS A TRUE: Esto engancha tu teclado con el motor físico del carro
            settings.set(SynchronousMode=False) 
            settings.set(NumberOfVehicles=0)    
            settings.set(NumberOfPedestrians=0) 
            client.load_settings(settings)
            client.start_episode(0)
            
            print("¡Conectado! Haz clic en la ventana negra, mantén presionada la 'W' y maneja.")
            corriendo = True

            while corriendo:
                pantalla.fill((0, 0, 0)) 
                pygame.display.flip()    

                for event in pygame.event.get():
                    if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                        corriendo = False

                keys = pygame.key.get_pressed()
                throttle = 0.45 if keys[pygame.K_w] else 0.0
                brake = 1.0 if keys[pygame.K_s] else 0.0
                steer = 0.0
                if keys[pygame.K_a]: steer = -0.7 
                if keys[pygame.K_d]: steer = 0.7  

                control = VehicleControl()
                control.throttle = throttle
                control.brake = brake
                control.steer = steer
                client.send_control(control)
                
                # Al estar en modo síncrono, esto obliga al servidor a avanzar
                measurements, _ = client.read_data()
                loc = measurements.player_measurements.transform.location
                
                distancia = math.hypot(loc.x - ultimo_x, loc.y - ultimo_y)
                
                # Obligamos a guardar el punto 0 y luego cada 2 metros
                if puntos_guardados == 0 or distancia >= 4.0:
                    archivo.write(f"{loc.x},{loc.y}\n")
                    ultimo_x, ultimo_y = loc.x, loc.y
                    puntos_guardados += 1
                    if puntos_guardados % 10 == 0:
                        print(f"Puntos grabados: {puntos_guardados}")
                
    except Exception as e:
        print(f"Desconectado del simulador: {e}")
        
    finally:
        archivo.close()
        pygame.quit()
        print(f"\n--- RUTA GUARDADA EXITOSAMENTE: {puntos_guardados} puntos ---")

if __name__ == '__main__':
    grabar_waypoints()