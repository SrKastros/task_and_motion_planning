# FADAR bartender

FADAR recoge un vaso de la estantería con la mano izquierda, lo deja en la estación de preparación, vuelve a recogerlo y lo entrega en la mesa 2. Pyperplan resuelve la tarea PDDL. Kautham calcula las trayectorias con el modelo de FADAR y OMPL RRTConnect. MuJoCo y Gazebo ejecutan esas trayectorias con el robot y el vaso en la misma escena.

La adaptación conserva el pedido activo del bartender de MADAR y la malla original del vaso. El mobiliario se ha reducido a las tres estaciones que intervienen en ese pedido y sus alturas se han recalibrado para la Franka Duo. La preparación marca el vaso como lleno cuando está suelto en la estación. La simulación física cubre la manipulación y el transporte del vaso. [Escenario MADAR](https://github.com/SrKastros/task_and_motion_planning/tree/3f3290cda8b8266d67e83ae334e236732569dcd3/ktmpb/ktmpb_interfaces/demos/OMPL_geo_demos/madar_bar) · [Malla original](https://github.com/SrKastros/task_and_motion_planning/blob/3f3290cda8b8266d67e83ae334e236732569dcd3/ktmpb/ktmpb_interfaces/demos/models/obstacles/madar_bar/Glass.stl)

![FADAR ante la estantería, la estación de preparación y la mesa 2 en Kautham](docs/kautham-bartender.png)

## Preparar el entorno

Desde el host, abre el entorno de [FADAR](https://gitioc.upc.edu/robots/fadar/fadar_ws_setup/-/tree/bringup). El setup importa este paquete en `src/external/fadar_bartender` y lo compila.

```bash
cd ~/ws_fadar/src/fadar_ws_setup
source ship.sh jazzy
```

Ejecuta los pasos siguientes **dentro de Terminator**. Si la terminal ya estaba abierta al compilar, vuelve a cargar el entorno con `source "$FADAR_WORKSPACE/install/setup.bash"` en Jazzy. En cada terminal de la demostración usa el mismo dominio ROS local. Así el tráfico de control se queda en esta PC.

```bash
unset CYCLONEDDS_URI ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=71
```

## Ver el plan en Kautham

```bash
ros2 run fadar_bartender plan
kautham-gui
```

1. Pulsa **Ctrl+O** y abre `~/fadar-bartender-plan/problem.xml`. Aparecen FADAR, el vaso y las tres superficies.
2. Selecciona **WSpace** y la pestaña vertical **ompl RRTConnect Planner**. Pulsa **Load TaskFile** y abre `~/fadar-bartender-plan/task.xml`. Pulsa **Start Move** para reproducir los recorridos y los dos transportes del vaso.

Los XML se generan en la propia máquina porque resuelven las mallas de la descripción de FADAR instalada. El directorio también contiene `symbolic.json` con las acciones PDDL, `geometry.json` con los objetivos de los controladores en unidades físicas y las consultas geométricas por movimiento. Puedes cambiar el directorio con `ros2 run fadar_bartender plan --output RUTA`.

## Ejecutar el pedido en MuJoCo o Gazebo

Genera el plan una vez. Elige un simulador y ejecuta el lanzamiento en la **terminal 1**. El visor se abre por defecto.

| Simulador | Terminal 1 | Terminal 2 |
|---|---|---|
| MuJoCo | `ros2 launch fadar_bartender bar.launch.py backend:=mujoco` | `ros2 run fadar_bartender execute --backend mujoco` |
| Gazebo | `ros2 launch fadar_bartender bar.launch.py backend:=gazebo` | `ros2 run fadar_bartender execute --backend gazebo` |

Al terminar, el vaso queda en la mesa 2. El ejecutor imprime el error de entrega en metros y guarda las posiciones medidas en `~/fadar-bartender-plan/mujoco-kautham.json` o `gazebo-kautham.json`. Para repetir el pedido o cambiar de simulador, cierra el lanzamiento con **Ctrl+C** y abre una escena nueva con el vaso en la estantería. Para trabajar sin visor añade `gui:=false`. Si elegiste otro directorio al planificar, pasa `--plan RUTA/geometry.json` al ejecutor. La opción `--output ARCHIVO.json` elige el informe.

![Visor de MuJoCo con FADAR y el vaso azul en la estantería](docs/mujoco-bartender.png)

## Variante MoveIt

MoveIt usa las mismas estaciones, objeto y objetivos articulares. El ejecutor incorpora el mobiliario y el vaso a la escena de planificación, actualiza el objeto adjunto y vigila su pose durante el transporte. Arranca una escena nueva y elige el mismo backend en ambas terminales.

```bash
# Terminal 1
ros2 launch fadar_bartender bar.launch.py backend:=mujoco moveit:=true
# Terminal 2
ros2 run fadar_bartender execute --backend mujoco --planner moveit
```

Para Gazebo sustituye `mujoco` por `gazebo` en ambos comandos. Añade `rviz:=true` al lanzamiento de MoveIt para inspeccionar su escena además del visor del simulador.

## Escena, agarre y control

| Archivo | Qué controla |
|---|---|
| [config/bar.json](config/bar.json) | Centros de objetos y superficies en `odom`, alturas, dimensiones, poses de estacionamiento y punto de contacto del vaso. Las longitudes están en metros. |
| [pddl](pddl) | Dominio STRIPS, pedido de la mesa 2 y problemas simbólicos adicionales de tres y cuatro pedidos. La escena ejecutable corresponde a `serve-table2.pddl`. |
| [geometry.py](fadar_bartender/geometry.py) | Cinemática directa e inversa del URDF instalado, consultas de colisión, trayectorias y exportación al visor de Kautham. |
| [scene.py](fadar_bartender/scene.py) | Generación de MJCF y SDF sobre los modelos mantenidos por FADAR. La colisión del vaso usa un cilindro y su aspecto procede de la malla original. |
| [execution.py](fadar_bartender/execution.py) | Envío de trayectorias, comprobación de articulaciones y odometría, apertura y cierre de la mano, seguimiento y entrega medida. |

La plataforma usa `planar_base/x`, `planar_base/y` y `planar_base/theta` en metros, metros y radianes. El giro positivo sigue la convención ROS alrededor de +Z. Los siete valores del brazo se envían por nombre como `left_fr3v2_joint1` a `left_fr3v2_joint7` en radianes. La anchura de la mano es la apertura total entre dedos. Las coordenadas normalizadas de Kautham se convierten antes de enviar una orden a ROS.

El vaso mide 50 mm de diámetro y 100 mm de altura. La pinza toma el vaso 25 mm por encima de su centro. MuJoCo activa una restricción de soldadura y Gazebo crea una unión fija desmontable cuando el TCP medido llega a la banda de agarre. Al soltarlo, el vaso vuelve a quedar libre bajo gravedad. El informe compara el centro publicado por el motor en `/bartender/glass_pose` con el centro de entrega en `odom`. La base usa el modo cinemático del simulador con odometría realimentada. Ambos brazos y la mano utilizan los controladores de trayectoria y de pinza simulados.

Las [pruebas y mediciones en Jazzy](test/README.md) incluyen las cuatro entregas y los comandos para repetir la validación.
