# Aspirante: una aspiradora robot que limpia casas completas (ROS 2, Nav2, Gazebo)

*English version: [README.md](README.md) · Versión ROS 1 del proyecto del curso: rama [`ros1`](https://github.com/eldiddy/aspirante/tree/ros1)*

Un TurtleBot3 hace de aspiradora en casas simuladas. Planifica carriles de ida y vuelta sobre todo el piso alcanzable, los recorre con Nav2, termina con una pasada a lo largo de paredes y muebles, y un nodo monitor mide cuánto piso barrió realmente.

Empezó como mi proyecto final de **EL5206-2 Laboratorio de Inteligencia Computacional y Robótica** (FCFM, Universidad de Chile, julio de 2025), en ROS 1. Esa versión barría una habitación, pero nunca logró dos habitaciones unidas por una puerta (informe: [`Proyecto_Final_EL5206.pdf`](Proyecto_Final_EL5206.pdf)). Esta rama lo porta a ROS 2 Jazzy y lo prueba en cuatro casas de dificultad creciente.

## Resultados

Una corrida por casa (`ros2 launch aspirante coverage_sim.launch.py house:=<casa> record:=true`). Las cifras salen del archivo `runs/<casa>.json` que escribe el monitor.

| Casa | Piso libre | Piso alcanzable | **Cobertura del piso alcanzable** | Cobertura del piso libre | Tiempo simulado | Recorrido |
|---|--:|--:|--:|--:|--:|--:|
| Estudio | 22,8 m² | 18,8 m² | **85,3%** | 73,6% | 14 min | 111 m |
| Dos piezas, una puerta | 26,8 m² | 21,7 m² | **87,3%** | 73,7% | 16 min | 138 m |
| Departamento, pasillo + 4 piezas | 51,2 m² | 39,6 m² | **78,1%** | 63,6% | 30 min | 187 m |
| Casa familiar, pasillo + 7 piezas | 93,4 m² | 70,4 m² | **80,6%** | 63,3% | 52 min | 408 m |

Las cuatro corridas usan la configuración de esta rama. La casa familiar la necesitó: con la configuración anterior de AMCL (60 haces láser) el robot se perdió entre los muebles y barrió el 48,6% del piso alcanzable; con 180 haces y actualizaciones más frecuentes se mantuvo localizado. El mismo cambio redujo a la mitad los carriles fallidos del departamento (de 119 a 59 de 224). Algunos carriles fallan (Nav2 deja de avanzar, sobre todo junto a paredes o muebles): los conteos están en el README en inglés.

*Piso alcanzable*: piso libre que un cepillo de 0,30 m alcanza con el centro del robot a 0,20 m o más de paredes y muebles, en la parte de la casa conectada con el inicio.

## Cómo funciona

1. **Grilla:** se engrosan paredes, muebles y espacio desconocido por el radio del robot (0,20 m) y se muestrea el mapa cada 0,25 m. Una celda es libre si su centro es un lugar donde cabe el robot; así las puertas quedan abiertas sin importar cómo calce la grilla.
2. **Orden:** el planificador del curso (BFS desde la celda del robot y paso al vecino no visitado más lejano), pero cuando queda encerrado salta a la celda no visitada más cercana *por camino*, nunca a través de una pared.
3. **Carriles:** cada tramo recto se envía al controlador de Nav2 como una trayectoria recta explícita (`FollowPath`), con 5 cm de traslape entre carriles.
4. **Bordes:** una pasada final sigue el contorno de la zona donde cabe el robot, a 0,27 m de paredes y muebles.
5. **Medición:** el monitor pinta el cepillo sobre el mapa a 10 Hz y escribe los resultados.

Las casas se generan con [`src/aspirante/worlds.py`](src/aspirante/worlds.py): la misma descripción produce el mundo de Gazebo y el mapa, con muebles hechos de formas simples.

## Uso

```bash
cd ~/aspirante_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch aspirante coverage_sim.launch.py house:=two_rooms
pytest -q tests   # pruebas sin ROS
```

Las dependencias, la arquitectura, las limitaciones y los créditos están en el [README en inglés](README.md).

**Licencia:** pendiente; `package.xml` dice `TODO`.
