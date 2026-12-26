# Surfers Train (PS2)

Endless runner para PS2 con ps2sdk + gsKit.

## Controles
| Boton | Accion |
|---|---|
| Cruceta izquierda / derecha | Cambiar de carril |
| Cruceta abajo | Deslizarse (pasar bajo techos) |
| X | Saltar (solo en el suelo) |
| R1 doble toque | Subir / bajar del patinete |
| X (game over) | Reiniciar |

## Obstaculos
- Barrera roja: saltala.
- Tren azul: cambia de carril.
- Techo naranja: deslizate.
- Monedas amarillas: suman 10 puntos.

## Compilar
Con la imagen de GitHub Actions (ps2dev/ps2dev) o tu entorno ps2dev:
    make

Prueba de logica en PC (sin hardware):
    gcc -DPC_TEST -Wall main.c -o test -lm && ./test

## Notas
- Pensado para NTSC (60 Hz). En PAL (50 Hz) el juego va mas lento, hay que ajustar DT.
- El nombre "Surfers" puede tener problemas de marca; cambialo antes de publicar.
