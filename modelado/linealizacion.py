
import numpy as np
from pathlib import Path

# Parametros del robot obtenidos del URDF
r = 0.033
L = 0.160

# Punto de equilibrio seleccionado
x_e = 0.0
y_e = 0.0
theta_e = 0.0

v_e = 0.0
w_e = 0.0

# Matriz A
A = np.array([
    [0, 0, -v_e * np.sin(theta_e)],
    [0, 0,  v_e * np.cos(theta_e)],
    [0, 0, 0]
])

# Matriz B
B = np.array([
    [np.cos(theta_e), 0],
    [np.sin(theta_e), 0],
    [0, 1]
])

# Matriz de controlabilidad
C = np.hstack([
    B,
    A @ B,
    A @ A @ B
])

# Rango de controlabilidad
rango = np.linalg.matrix_rank(C)
n = A.shape[0]

# Valores propios
autovalores = np.linalg.eigvals(A)

# Resultados
resultado = f"""
ANALISIS DEL MODELO CINEMATICO
TURTLEBOT3 BURGER

Radio de rueda: {r} m
Separacion entre ruedas: {L} m

Punto de equilibrio:
x = {x_e}
y = {y_e}
theta = {theta_e}

Entradas de equilibrio:
v = {v_e}
omega = {w_e}

Matriz A:
{A}

Matriz B:
{B}

Matriz de controlabilidad:
{C}

Valores propios de A:
{autovalores}

Orden del sistema: {n}
Rango de controlabilidad: {rango}
"""

if rango == n:
    resultado += "\nEl sistema linealizado es controlable."
else:
    resultado += "\nEl sistema linealizado no es completamente controlable."

print(resultado)

# Guardar resultados
carpeta = Path(__file__).resolve().parent.parent
archivo = carpeta / "resultados" / "linealizacion.txt"

archivo.write_text(resultado, encoding="utf-8")

print("\nResultados guardados en:", archivo)
