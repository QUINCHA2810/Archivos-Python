# Sistema de Navegación Autónoma Basada en Waypoints para Simulador CARLA

Este proyecto implementa una solución modular y robusta para la generación de trayectorias y el guiado autónomo de un vehículo dentro del simulador CARLA (enfoque de robótica móvil). El desarrollo se divide en dos fases consecutivas de lazo cerrado: **Mapeo e Interpolación Espacial de Ruta** y **Seguimiento de Trayectoria Mediante Controladores Geométricos y Proporcionales (P)**.

---

## 🛠 Archivos Desarrollados

El sistema se compone de dos scripts principales de Python ejecutados del lado del cliente:

1. **`grabar_ruta.py`**: Módulo de teleoperación manual y captura inteligente de puntos espaciales.
2. **`seguir_ruta.py`**: Módulo de control autónomo de lazo cerrado que gobierna la dirección, aceleración y frenado.
3. **`mis_waypoints.txt`**: Base de datos generada de forma intermedia que contiene el arreglo de coordenadas globales `(X, Y)` de la pista de carreras.

---

## 🏎 Arquitectura del Sistema y Funcionamiento

El enfoque adoptado se basa en el seguimiento de un mapa discreto de waypoints previamente recolectados. La lógica matemática e ingeniería detrás de cada fase se detalla a continuación:

### Fase 1: Grabación e Interpolación de Waypoints (`grabar_ruta.py`)
El propósito de este script es almacenar las coordenadas de la "línea ideal" de carrera trazada manualmente para que sirva de base al sistema guiado.
* **Sincronización del Entorno:** Se establece una comunicación síncrona (`SynchronousMode=True`) entre el cliente de Python y el servidor de CARLA. Esto asegura que la física del simulador avance de manera coordinada con la lectura del teclado de la interfaz gráfica desarrollada en `pygame`.
* **Muestreo por Criterio Espacial:** Para evitar la acumulación de datos redundantes (por ejemplo, si el vehículo frena o se detiene), el script implementa un cálculo basado en **distancia euclidiana** en lugar de intervalos de tiempo.
* **Fórmula de Adquisición:** Un nuevo waypoint se escribe en el archivo `mis_waypoints.txt` únicamente si se cumple la condición:
  $$\Delta d = \sqrt{(X_{actual} - X_{anterior})^2 + (Y_{actual} - Y_{anterior})^2} \geq 2.0\text{ metros}$$
* **Volcado de Datos Seguro:** Al presionar la tecla `ESC`, el script rompe el bucle de captura, cierra los buffers de almacenamiento y exporta la matriz completa sin pérdidas.

### Fase 2: Conducción Autónoma por Lazo Cerrado (`seguir_ruta.py`)
El módulo autónomo toma el control absoluto de los actuadores del hardware del vehículo procesando las variables de estado por separado:

#### 1. Estrategia de Punto Objetivo (Lookahead)
El sistema carga el arreglo de coordenadas y realiza un escaneo inicial para encontrar el punto más cercano frente al capó del vehículo, evitando retrocesos. Define un radio de anticipación (`distancia_lookahead = 4.0 metros`). Cuando el vehículo ingresa dentro de este radio con respecto al waypoint objetivo activo (`indice_wp`), el puntero avanza de forma automática al siguiente nodo de la trayectoria.

#### 2. Control Lateral (Guiado de Dirección / Steering)
* Determina el ángulo objetivo respecto al marco de referencia global utilizando la función trigonométrica arcotangente de dos variables: 
  $$\theta_{deseado} = \text{atan2}(\Delta Y, \Delta X)$$
* Calcula el **error de orientación** ($\text{error\_angulo}$) restando la orientación actual del vehículo (`rot.yaw`). Este valor se normaliza estrictamente entre $[-180^{\circ}, 180^{\circ}]$ para mitigar giros inversos abruptos.
* Aplica un **Controlador Proporcional (P)** para la dirección:
  $$\text{steer\_cmd} = K_p\_direccion \times \text{error\_angulo}$$
  El comando final se satura mediante software en el rango $[-1.0, 1.0]$ para acoplarse a las restricciones del actuador del volante.

#### 3. Control Longitudinal (Velocidad y Frenado Dinámico)
* Calcula el error de velocidad respecto a la consigna fijada: $\text{error\_velocidad} = \text{velocidad\_objetivo} - \text{velocidad\_actual}$.
* Aplica un **Controlador Proporcional (P)** para regular la dosificación del acelerador:
  $$\text{throttle\_cmd} = K_p\_velocidad \times \text{error\_velocidad}$$
* **Lógica de Frenado Predictivo:** Incorpora un umbral de desaceleración activa. Si el error de velocidad es fuertemente negativo o si el error de orientación lateral supera los $35^{\circ}$ mientras el vehículo circula a alta velocidad, el acelerador se anula y se aplica una consigna de freno continuo (`0.5` o `0.6`) para estabilizar el centro de gravedad del monoplaza y mitigar el subviraje en curvas cerradas.

---

## 🚀 Procedimiento de Ejecución Paso a Paso

### 1. Iniciar el Servidor (Entorno Virtual)
Abra una terminal de comandos (CMD) en la ruta raíz del simulador y cargue el mapa de la pista de carreras en modo servidor:
```cmd
CarlaUE4.exe /Game/Maps/RaceTrack -windowed -ResX=640 -ResY=480 -carla-server -quality-level=Low