# Validación del bar original en ROS 2 Jazzy

La referencia geométrica es la sala de `blender/madar_case.blend`. Las pruebas comparan la altura del mobiliario visible con la superficie de colisión en las ocho secciones de servicio, cuatro posiciones de preparación y cuatro posiciones de estantería. Verifican que la base de cada vaso cabe en el soporte físico. Las pruebas PDDL comprueban la secuencia de servicio de hasta cuatro vasos distintos. El ejecutor comprueba que la geometría corresponde a la distribución actual antes de enviar un movimiento.

## Plan de dos pedidos

El pedido `table1-left table4-right` envía el primer vaso a la mesa sur y el segundo a la mesa norte. En una ejecución local, Kautham produjo 39 acciones PDDL refinadas en 80 segmentos, con 5 567 puntos de trayectoria comprobados y una inclinación geométrica máxima del vaso transportado de 1,81°. El proceso nativo de planificación se cierra al terminar cada tramo. El contenedor de validación alcanzó 693 MiB de memoria durante la generación del plan.

Para repetir las pruebas, desde la raíz del workspace dentro del contenedor Jazzy ejecuta lo siguiente.

```bash
colcon build --packages-select fadar_bartender --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select fadar_bartender
colcon test-result --test-result-base build/fadar_bartender --verbose
ros2 run fadar_bartender plan --serve table1-left table4-right
```

Los resultados simbólicos y geométricos quedan en `~/fadar-bartender-plan`. Para examinar solo el ejemplo simbólico de cuatro pedidos puedes ejecutar `python3 -m fadar_bartender.task --problem "$(ros2 pkg prefix --share fadar_bartender)/pddl/serve-4-tables.pddl"`.

## Comprobar las entregas físicas

Arranca una escena nueva por prueba y sigue los comandos de la [guía de ejecución](../README.md). Añade `gui:=false` para probar sin ventana. El ejecutor comprueba el agarre, la inclinación durante el transporte y la posición medida de cada vaso al soltarlo. Tras servir el último pedido vuelve a medir los vasos anteriores. El JSON contiene `passed`, la lista de `deliveries` con el error de posición en metros y los resultados por segmento. Por defecto se guarda junto al plan.
