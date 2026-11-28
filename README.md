# FADAR bartender en el bar de MADAR

FADAR sirve de uno a cuatro pedidos en el escenario original de Blender. Hay cuatro mesas con dos secciones por mesa, dos alturas de estantería, cuatro vasos y una estación de preparación. Cada pedido recibe un vaso distinto. El plan acaba con todos los vasos pedidos sobre sus respectivas mesas.

![Distribución del bar en coordenadas de odometría y secciones de entrega](docs/bar-layout.png)

Por ejemplo, `1L` corresponde a `table1-left`, y `4R` a `table4-right`. En la estantería, los vasos 1 y 2 comienzan en la balda superior y los vasos 3 y 4 en la inferior. Las superficies de servicio siguen el contorno del mobiliario original.

## Preparar el entorno

En el host abre el entorno Jazzy desde el setup de FADAR.

```bash
cd ~/ws_fadar/src/fadar_ws_setup
source ship.sh jazzy
```

En cada terminal de la demostración carga el workspace y elige el mismo dominio local.

```bash
source "$FADAR_WORKSPACE/install/setup.bash"
unset CYCLONEDDS_URI ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=71
```

## Elegir las mesas y ver el plan

```bash
ros2 run fadar_bartender plan --serve table1-left table4-right
```

Puedes combinar hasta cuatro destinos distintos entre `table1-left`, `table1-right`, `table2-left`, `table2-right`, `table3-left`, `table3-right`, `table4-left` y `table4-right`. El orden de los argumentos es el orden de servicio. Sin `--serve` se conserva el pedido original de un vaso en `table2-left`.

La planificación termina antes de abrir el visor y comprueba las colisiones con el mobiliario, los demás vasos y el vaso transportado. Cada tramo usa un proceso de Kautham que se cierra antes de comenzar el siguiente para liberar la memoria del modelo. Puedes reutilizar el plan generado cada vez que quieras reproducir esos pedidos.

```bash
kautham-gui
```

1. Pulsa **Ctrl+O** y abre `~/fadar-bartender-plan/problem.xml`.
2. Selecciona **WSpace** y la pestaña vertical **ompl RRTConnect Planner**.
3. Pulsa **Load TaskFile**, abre `~/fadar-bartender-plan/task.xml` y pulsa **Start Move**.

El directorio contiene el PDDL concreto de los pedidos (`orders.pddl`), las acciones simbólicas (`symbolic.json`), las consultas geométricas y los puntos de trayectoria (`geometry.json`). Puedes elegir otro directorio con `--output RUTA`. Regenera el plan tras cambiar la distribución o las coordenadas.

## Ejecutarlo en un simulador

Cierra el visor de Kautham cuando termines de comprobar el plan. Elige una fila y usa dos terminales del contenedor.

| Simulador | Terminal 1, abrir el escenario | Terminal 2, servir los pedidos |
|---|---|---|
| MuJoCo | `ros2 launch fadar_bartender bar.launch.py backend:=mujoco` | `ros2 run fadar_bartender execute --backend mujoco` |
| Gazebo | `ros2 launch fadar_bartender bar.launch.py backend:=gazebo` | `ros2 run fadar_bartender execute --backend gazebo` |

El visor se abre por defecto. Para ejecutar sin ventana usa `gui:=false`. Cuando cambies de simulador o quieras repetir los pedidos, cierra el lanzamiento con **Ctrl+C** y abre una escena nueva con los cuatro vasos en sus baldas. Para ejecutar un plan guardado en otra ruta añade `--plan RUTA/geometry.json`.

El ejecutor compara la posición publicada por el motor físico con la sección solicitada para cada vaso y comprueba al final que los pedidos anteriores siguen en sus mesas. El informe JSON se guarda junto a `geometry.json`. La opción `--output ARCHIVO.json` permite elegir su ubicación.

## Variante MoveIt

Abre una escena nueva e indica el mismo backend en ambas terminales.

```bash
# Terminal 1
ros2 launch fadar_bartender bar.launch.py backend:=mujoco moveit:=true
# Terminal 2
ros2 run fadar_bartender execute --backend mujoco --planner moveit
```

Para Gazebo sustituye `mujoco` por `gazebo` en ambos comandos. MoveIt recibe las superficies y los cuatro vasos, adjunta a la mano el vaso recogido y actualiza su pose al soltarlo.

## Escenario, secciones y control

- **Fuentes de Blender.** Se conservan los archivos de la sala y de la botella del proyecto MADAR. Desde la raíz de este paquete puedes regenerar la malla visual con `blender -b --python blender/export_bar.py` en Blender 4.2 o posterior. Las copias están en [blender](blender). [Proyecto original](https://github.com/SrKastros/task_and_motion_planning/tree/3f3290cda8b8266d67e83ae334e236732569dcd3)
- **Poses y colisiones.** El mobiliario conserva su distribución y escala en metros. Kautham, MuJoCo y Gazebo muestran la misma malla. Los planificadores y los motores comparten los volúmenes de colisión de los tableros, paredes, patas y separadores. Las posiciones de servicio y estacionamiento se han calculado para que FADAR alcance cada sección con su mano izquierda. [Configuración del bar](config/bar.json)
- **Pedidos.** El PDDL conserva las estaciones y sus conexiones. El vaso vacío pasa de su balda a `prep-section1`, se prepara y se transporta a la sección elegida. El llenado es un cambio de estado simbólico. La recogida, el transporte y la liberación se ejecutan en el simulador. [Dominio y problemas PDDL](pddl)
- **Control.** La base se controla en `odom` con `planar_base/x`, `planar_base/y` y `planar_base/theta` (metros, metros y radianes). El brazo usa los siete nombres `left_fr3v2_joint1` a `left_fr3v2_joint7` en radianes. El punto de agarre está 25 mm por encima del centro del vaso. MuJoCo utiliza una restricción de soldadura y Gazebo una unión fija desmontable. Cada vaso publica su pose independiente en `/bartender/glassN/pose`. [Ejecución](fadar_bartender/execution.py)

La [validación en Jazzy](test/README.md) detalla las pruebas de la geometría y de las entregas.
