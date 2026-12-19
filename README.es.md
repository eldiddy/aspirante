# Aspirante: una aspiradora robot que limpia casas completas (ROS 2, Nav2, Gazebo)

*English version: [README.md](README.md) · Versión ROS 1 del proyecto del curso: rama [`ros1`](https://github.com/eldiddy/aspirante/tree/ros1)*

Un TurtleBot3 hace de aspiradora en casas simuladas. Planifica carriles de ida y vuelta sobre todo el piso alcanzable, los recorre con Nav2, termina con una pasada a lo largo de paredes y muebles, y un nodo monitor mide cuánto piso barrió realmente.

Empezó como mi proyecto final de **EL5206-2 Laboratorio de Inteligencia Computacional y Robótica** (FCFM, Universidad de Chile, julio de 2025), en ROS 1. Esa versión barría una habitación, pero nunca logró dos habitaciones unidas por una puerta (informe: [`Proyecto_Final_EL5206.pdf`](Proyecto_Final_EL5206.pdf)). Esta rama lo porta a ROS 2 Jazzy y lo prueba en cinco casas de dificultad creciente.

## Resultados

**v4: todas las casas con 00e92a4, una corrida cada una**, sin repetir ni descartar ninguna (`ros2 launch aspirante coverage_sim.launch.py house:=<casa>`). Las cifras salen del archivo `runs/<casa>.json` que escribe el monitor.

| Nivel | Casa | Piso alcanzable | **Barrido, pose real** | Barrido, pose localizada | Mayor error de localización | Carriles (fallidos) | Tiempo simulado |
|:-:|---|--:|--:|--:|--:|--:|--:|
| 1 | Estudio | 18,8 m² | **86,8%** | 89,3% | 0,17 m | 78 (1) | 15 min |
| 2 | Dos piezas, una puerta | 21,7 m² | **86,7%** | 90,5% | 0,20 m | 77 (5) | 18 min |
| 3 | Departamento, pasillo + 4 piezas | 39,6 m² | **84,4%** | 86,7% | 0,24 m | 224 (11) | 43 min |
| 4 | Casa familiar, pasillo + 7 piezas | 70,4 m² | **81,2%** | 84,5% | 0,39 m | 333 (25) | 73 min |
| 5 | Loft denso, pasillos angostos | 60,1 m² | **80,1%** | 82,9% | 0,24 m | 276 (16) | 49 min |

*Pose real*: el cepillo se pinta donde Gazebo dice que está el robot. *Pose localizada*: donde AMCL cree que está; cuando AMCL se equivoca, pinta piso que el robot no tocó.

**Por qué se perdía AMCL.** En v3 la casa familiar barrió 39,8% y el loft 78,7%, porque AMCL se perdió junto al escritorio de la oficina y entre patas de sillas. Grabé odometría, AMCL y la pose real en una corrida y las comparé con [`tools/odom_vs_truth.py`](tools/odom_vs_truth.py): a 0,12 m de una pata del escritorio, el robot giró −88° en un segundo mientras la odometría registraba +22°. El robot chocaba con las patas. El controlador MPPI tenía `consider_footprint: false` y solo mantenía el centro del robot fuera de una zona de 0,077 m, mientras las esquinas traseras llegan a 0,257 m. Con `consider_footprint: true` (00e92a4) la odometría y la pose real no discreparon en ningún segundo y el error de AMCL no superó 0,4 m. Detalle y figura en el [README en inglés](README.md#why-amcl-got-lost).

**Historial.** La v2 informaba 85,3 / 87,3 / 78,1 / 80,6% medidos con la pose localizada, que en estas corridas queda 2–4 puntos sobre la real. La v3 (tras 7c9ef1f, a6ad1c0 y 0b100a4) dio 87,5 / 87,1 / 83,9 / 39,8 / 78,7% con la pose real. Todos los intentos perdidos, con su causa y el cambio aplicado, están en el [README en inglés](README.md#every-run-since-v3-including-the-ones-that-were-lost).

*Piso alcanzable*: piso libre que un cepillo de 0,30 m alcanza con el centro del robot a 0,20 m o más de paredes y muebles, en la parte de la casa conectada con el inicio.

## Cómo funciona

1. **Grilla:** se engrosan paredes, muebles y espacio desconocido por el radio del robot (0,20 m) y se muestrea el mapa cada 0,25 m. Una celda es libre si su centro es un lugar donde cabe el robot; así las puertas quedan abiertas sin importar cómo calce la grilla.
2. **Orden:** el planificador del curso (BFS desde la celda del robot y paso al vecino no visitado más lejano), pero cuando queda encerrado salta a la celda no visitada más cercana *por camino*, nunca a través de una pared.
3. **Carriles:** cada tramo recto se envía al controlador de Nav2 como una trayectoria recta explícita (`FollowPath`), con 5 cm de traslape entre carriles.
4. **Bordes:** una pasada final sigue el contorno de la zona donde cabe el robot, a 0,27 m de paredes y muebles.
5. **Repaso:** se vuelve a las celdas que siguen más de la mitad sin barrer, la más cercana primero.
6. **Medición:** el monitor pinta el cepillo sobre el mapa a 10 Hz con la pose real de Gazebo (cifra principal) y con la de AMCL, y escribe los resultados.

Las casas se generan con [`src/aspirante/worlds.py`](src/aspirante/worlds.py): la misma descripción produce el mundo de Gazebo y el mapa, con muebles hechos de formas simples.

## Uso

```bash
cd ~/aspirante_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch aspirante coverage_sim.launch.py house:=two_rooms
pytest -q tests   # pruebas sin ROS
```

Las dependencias, la arquitectura, las limitaciones y los créditos están en el [README en inglés](README.md).

**Licencia:** pendiente; `package.xml` dice `TODO`.
