# Aspirante: una aspiradora robot que limpia casas completas (ROS 2, Nav2, Gazebo)

*English version: [README.md](README.md) · Versión ROS 1 del proyecto del curso: rama [`ros1`](https://github.com/eldiddy/aspirante/tree/ros1)*

Un TurtleBot3 hace de aspiradora en casas simuladas. Planifica carriles de ida y vuelta sobre todo el piso alcanzable, los recorre con Nav2, termina con una pasada a lo largo de paredes y muebles, y un nodo monitor mide cuánto piso barrió realmente.

Empezó como mi proyecto final de **EL5206-2 Laboratorio de Inteligencia Computacional y Robótica** (FCFM, Universidad de Chile, julio de 2025), en ROS 1. Esa versión barría una habitación, pero nunca logró dos habitaciones unidas por una puerta (informe: [`Proyecto_Final_EL5206.pdf`](Proyecto_Final_EL5206.pdf)). Esta rama lo porta a ROS 2 Jazzy y lo prueba en cinco casas de dificultad creciente.

## Resultados

**Una corrida por casa, tras los cambios 7c9ef1f, a6ad1c0 y 0b100a4 (v3)**, las cinco en una misma tanda, sin repetir ni descartar ninguna (`ros2 launch aspirante coverage_sim.launch.py house:=<casa> record:=true`). Las cifras salen del archivo `runs/<casa>.json` que escribe el monitor.

| Nivel | Casa | Piso alcanzable | **Barrido, pose real** | Barrido, pose localizada | Mayor error de localización | Carriles (fallidos) | Tiempo simulado |
|:-:|---|--:|--:|--:|--:|--:|--:|
| 1 | Estudio | 18,8 m² | **87,5%** | 89,4% | 0,54 m | 78 (2) | 16 min |
| 2 | Dos piezas, una puerta | 21,7 m² | **87,1%** | 90,4% | 0,62 m | 77 (4) | 20 min |
| 3 | Departamento, pasillo + 4 piezas | 39,6 m² | **83,9%** | 87,6% | 5,84 m | 224 (12) | 46 min |
| 4 | Casa familiar, pasillo + 7 piezas | 70,4 m² | **39,8%** | 52,9% | 5,91 m | 333 (213) | 65 min |
| 5 | Loft denso, pasillos angostos | 60,1 m² | **78,7%** | 84,2% | 7,91 m | 276 (13) | 49 min |

*Pose real*: el cepillo se pinta donde Gazebo dice que está el robot. *Pose localizada*: donde AMCL cree que está; cuando AMCL se equivoca, pinta piso que el robot no tocó.

En la casa familiar AMCL se perdió en la oficina a los 17 minutos simulados y no se recuperó; en el loft, junto a la mesa infantil y sus cuatro sillas, a los 34 minutos. Es la principal limitación pendiente: AMCL se perdió junto al escritorio de la oficina en tres de los cuatro intentos v3 de la casa familiar y entre patas de sillas en las dos corridas del loft. No he establecido la causa.

**v2 → v3.** La versión anterior de este README (v2) informaba estudio 85,3%, dos piezas 87,3%, departamento 78,1% y casa familiar 80,6%, **medidos con la pose localizada**; no son comparables con la columna de pose real (en v3 la cifra localizada queda 2–4 puntos sobre la real aun donde AMCL no se perdió). Los carriles fallidos sí son comparables: de 20 a 2 (estudio), de 20 a 4 (dos piezas) y de 59 a 12 (departamento).

**Intentos perdidos.** Casa familiar: v3a (detenido en el carril 200 de 333, robot atascado contra una pared; corregido en a6ad1c0), v3b (detenido en el carril 260, AMCL perdido en la oficina; se probaron partículas de recuperación, 64ede1d), v3c (detenido en el carril 160, con esas partículas la estimación saltó 2,9 y 3,6 m; revertido en d0ed47c). Loft: v3d (completo, 81,6% con la pose localizada, pero AMCL saltó 1,9 m a través de una pared; llevó a medir con la pose real, 0b100a4). Departamento: v3d detenido por mí a los 5 minutos para aplicar 0b100a4. Detalle en el [README en inglés](README.md#every-v3-run-including-the-ones-that-were-lost).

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
