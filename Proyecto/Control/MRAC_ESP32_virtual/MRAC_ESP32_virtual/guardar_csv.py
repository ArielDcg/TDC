import serial
import csv

# ===== CONFIGURACION =====
PUERTO = "/dev/ttyUSB0"  # Cambiar por el puerto de tu ESP32
BAUDIOS = 460800
ARCHIVO = "resultados_MRAC.csv"
# =========================

ser = serial.Serial(PUERTO, BAUDIOS, timeout=1)

print("Esperando datos. Reinicia la ESP32.")
inicio = False
contador = 0

with open(ARCHIVO, "w", newline="") as archivo:

    writer = csv.writer(archivo)

    try:
        while True:

            linea = ser.readline().decode(
                "utf-8", errors="ignore"
            ).strip()

            if not linea:
                continue

            # Detectar encabezado del CSV
            if linea.startswith("t_s,"):
                if not inicio:
                    writer.writerow(linea.split(","))
                    inicio = True
                continue

            # Esperar el comienzo del registro
            if not inicio:
                continue

            # Detectar final de la simulacion
            if linea.startswith("#"):
                print(linea)
                break

            datos = linea.split(",")

            if len(datos) == 13:
                try:
                    fila = [float(valor) for valor in datos]
                except ValueError:
                    continue

                writer.writerow(fila)
                contador += 1
                archivo.flush()

                print(f"Muestras guardadas: {contador}", end="\r")

    except KeyboardInterrupt:
        print("\nRegistro detenido.")

    finally:
        ser.close()

print(f"\nArchivo generado: {ARCHIVO}")
print(f"Total de muestras: {contador}")