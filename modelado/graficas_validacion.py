
import csv
import matplotlib.pyplot as plt
from pathlib import Path

# Directorio de resultados
carpeta = Path(__file__).resolve().parent.parent / "resultados"

# Buscar el CSV mas reciente
archivos = sorted(carpeta.glob("validacion_gazebo_*.csv"))

if not archivos:
    raise FileNotFoundError("No se encontraron resultados CSV")

archivo = archivos[-1]

with open(archivo, newline="") as f:
    datos = {
        fila["prueba"]: fila
        for fila in csv.DictReader(f)
    }

# Grafica 1: desplazamiento rectilineo
recta = datos["Recta"]

valores = [
    float(recta["distancia_teorica_m"]),
    float(recta["distancia_medida_m"])
]

plt.figure(figsize=(7, 5))

barras = plt.bar(
    ["Modelo cinematico", "Gazebo"],
    valores,
    color=["steelblue", "seagreen"],
    width=0.5
)

plt.bar_label(barras, fmt="%.3f", padding=4)
plt.ylabel("Desplazamiento [m]")
plt.title("Validacion del movimiento rectilineo")
plt.ylim(0, max(valores) * 1.2)
plt.grid(axis="y", alpha=0.3)
plt.tight_layout()

plt.savefig(
    carpeta / "validacion_recta.png",
    dpi=300
)

# Grafica 2: rotacion
giro = datos["Giro"]

valores = [
    float(giro["giro_teorico_rad"]),
    float(giro["giro_medido_rad"])
]

plt.figure(figsize=(7, 5))

barras = plt.bar(
    ["Modelo cinematico", "Gazebo"],
    valores,
    color=["steelblue", "seagreen"],
    width=0.5
)

plt.bar_label(barras, fmt="%.3f", padding=4)
plt.ylabel("Desplazamiento angular [rad]")
plt.title("Validacion del giro sobre el propio eje")
plt.ylim(0, max(valores) * 1.2)
plt.grid(axis="y", alpha=0.3)
plt.tight_layout()

plt.savefig(
    carpeta / "validacion_giro.png",
    dpi=300
)

print("Archivo utilizado:", archivo.name)
print("Graficas guardadas en:", carpeta)

plt.show()
