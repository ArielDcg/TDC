# MRAC: ensayo numerico en ESP32
Proyecto independiente. No usa sensores, GPIO, PWM ni actuadores. Mantener motor desconectado y sin alimentacion. Reproduce la simulacion de validacion_MRAC_discreto.m: ZOH del modelo, RK4 de planta virtual, Euler de adaptacion. No es firmware de control fisico. Tiempo virtual de 5 ms, no prueba de ejecucion en tiempo real.

Abrir esta carpeta en PlatformIO, compilar para esp32dev, cargar en una ESP32 aislada del actuador, abrir monitor a 460800 y reiniciar para obtener un CSV. Cambiar referencias e inicializacion virtual al comienzo de src/main.cpp. No sustituir archivos de Codigo_proyecto ni MRAC_sensores. El codigo genera 4000 filas y una linea final con resumen. Guardar el encabezado y todas las filas, excluir mensajes de arranque y la linea #.

Prueba de escritorio con g++ realizada; no se ha compilado con el toolchain de ESP32. No demuestra estabilidad fisica, respuesta de sensores, ni cumplimiento temporal en el montaje.
