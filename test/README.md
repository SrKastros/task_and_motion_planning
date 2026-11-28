# Validación del bartender en Jazzy

En esta ejecución local, el pedido de la mesa 2 produjo 17 acciones PDDL y 20 segmentos de ejecución. La GUI de Kautham 5.4 reprodujo las dos recogidas y las dos liberaciones con el modelo FADAR. La comprobación geométrica recorrió 980 puntos y midió una inclinación máxima de 0,285° con el vaso sujeto.

| Simulador | Planificador | Segmentos completados | Error del centro del vaso al soltarlo |
|---|---|---:|---:|
| MuJoCo | Kautham | 20 | 1.47 mm |
| Gazebo | Kautham | 20 | 2.45 mm |
| MuJoCo | MoveIt | 20 | 1.37 mm |
| Gazebo | MoveIt | 20 | 3.36 mm |

El error es la distancia 3D entre la última pose publicada por el motor físico y el objetivo de la mesa 2, `[0.62, -0.92, 1.20]` m en `odom`. Cada prueba comenzó con el vaso libre en la estantería. El ejecutor verificó agarre, separación de los dedos, transporte, liberación en preparación y entrega final. Estos resultados corresponden a una ejecución por combinación. Los informes JSON de nuevas ejecuciones incluyen la trayectoria medida por segmento.

Para repetir la prueba completa, abre una escena nueva del backend, ejecuta el pedido y elige un archivo para los resultados. La [guía de ejecución](../README.md) incluye los comandos de las cuatro combinaciones.

Para repetir las pruebas PDDL desde la raíz del workspace en el contenedor Jazzy:

```bash
colcon build --packages-select fadar_bartender --symlink-install --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select fadar_bartender
colcon test-result --test-result-base build/fadar_bartender --verbose
```

La comprobación PDDL incluye el pedido de mesa 2, la retracción del brazo y el llenado obligatorios, una mesa inaccesible y las variantes simbólicas de tres y cuatro pedidos. Para inspeccionar uno de esos planes:

```bash
python3 -m fadar_bartender.task --problem "$(ros2 pkg prefix --share fadar_bartender)/pddl/serve-3-tables.pddl"
```
