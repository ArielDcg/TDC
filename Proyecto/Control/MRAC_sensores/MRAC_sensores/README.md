# MRAC: registro de sensores y reconstruccion offline

Proyecto independiente de PlatformIO para ESP32. No contiene llamadas al motor,
configuracion PWM ni modo de actuacion. Mantener motor desconectado y sin alimentacion.

1. Extraer al lado de Código_proyecto, dentro de Proyecto/Control.
2. Copiar del repositorio original include/Sensores.h y src/Sensores.cpp a las carpetas correspondientes de este proyecto. No reemplazar el main original.
3. Abrir MRAC_sensores en VS Code, compilar y registrar por serial a 460800 baudios.
4. Las referencias del modelo virtual estan en la parte superior de src/main.cpp.
   Cambiarlas no mueve el motor. Se registra posicion AS5600 y velocidad BMI160.
5. Guardar el CSV desde su encabezado, excluyendo mensajes previos y lineas que comienzan por #, como registro.csv junto a analisis/replay_MRAC.m.
6. Ejecutar replay_MRAC.m para reconstruir hipoteticamente la adaptacion.
   Como la planta no recibe la salida del controlador, la evolucion de las
   ganancias no demuestra estabilidad ni seguimiento fisico. Puede divergir.

Ts=5 ms (200 Hz). El registro termina al detectar una lectura no finita, fallo
reportado del giroscopio o atraso de muestreo de al menos un periodo completo.
La API readAngle() original no informa explicitamente todos los errores del encoder.
No se ha validado el tiempo de ejecucion real ni compilado con PlatformIO.
