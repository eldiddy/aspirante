# Aspirante: planificación de cobertura para una aspiradora robot simulada (ROS 1)

*English version: [README.md](README.md)*

Este es mi proyecto final individual del curso **EL5206-2 Laboratorio de Inteligencia Computacional y Robótica** (DIE, FCFM, Universidad de Chile), entregado el 13 de julio de 2025. El informe completo está en [`Proyecto_Final_EL5206.pdf`](Proyecto_Final_EL5206.pdf).

Es un paquete catkin para ROS Noetic. Un TurtleBot3 en Gazebo navega con GMapping, AMCL y `move_base` (DWA). Un planificador de cobertura propio ([`scripts/coverage_path_planning_test.py`](scripts/coverage_path_planning_test.py)) hace lo siguiente:

1. Reduce el mapa a una grilla de 0,4 m.
2. Asigna pesos con BFS desde la celda inicial.
3. Construye un recorrido voraz en zig-zag.
4. Envía cada punto como meta a `move_base`.

El nodo C++ [`src/rviz_path_visualizer.cpp`](src/rviz_path_visualizer.cpp) dibuja en RViz la trayectoria recorrida.

```bash
catkin_make && source devel/setup.bash
roslaunch aspirante aspirante_test.launch    # habitación rectangular
roslaunch aspirante aspirante_test2.launch   # dos ambientes
```

Estos comandos no se verificaron en un entorno ROS. En el [README en inglés](README.md#build-and-run) están las dependencias y las advertencias.

## Resultados (según el informe)

- **Habitación rectangular:** al reducir el tamaño de celda de la grilla se logró una cobertura completa y ordenada (Fig. 6, §5.2 y §6.1).
- **Dos ambientes:** la cobertura quedó incompleta. Algunas metas cayeron sobre la pared divisoria y la grilla no representó bien la conexión entre las habitaciones (Figs. 7 y 8, §6.2).

## Versión 2

Después del curso reescribí la búsqueda en [`scripts/coverage_core.py`](scripts/coverage_core.py), sin dependencias de ROS. Trata el espacio desconocido como bloqueado, planifica solo las celdas alcanzables desde el robot y, cuando el barrido se encierra, va a la celda pendiente más cercana por un camino a través del espacio libre, de modo que cruza la puerta en lugar de saltar la pared. En los dos mapas guardados, el plan original tiene más de 2.000 celdas en espacio desconocido y entre 8 y 11 saltos entre celdas no adyacentes; la versión 2 no tiene ninguno y cubre todas las celdas alcanzables (`scripts/simulate_coverage.py`). **Falta probarla en Gazebo:** el nodo ROS solo se revisó sintácticamente.

En el README en inglés están las limitaciones, los problemas conocidos del código, el trabajo futuro y los créditos (curso, profesores y archivos TurtleBot3 de ROBOTIS bajo Apache-2.0).

**Licencia:** la licencia del código propio está pendiente; `package.xml` dice `TODO`.
