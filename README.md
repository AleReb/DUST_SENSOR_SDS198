# Sensor de Polvo DUST_SENSOR_SDS198 con ESP32

Este proyecto implementa un sensor de partículas de polvo SDS198 en un microcontrolador ESP32 para medir la concentración de partículas PM100 (TSP - Partículas Totales en Suspensión).

## Descripción

El código lee los datos del sensor SDS198 a través de una comunicación serie por software y los procesa para obtener la concentración de PM100 en μg/m³. Los valores medidos se imprimen en el monitor serie.

### Hardware

*   **Microcontrolador:** ESP32
*   **Sensor:** DUST SENSOR SDS198

### Conexiones

*   El pin **RX (GPIO 39)** del ESP32 se conecta al pin **TX** del sensor SDS198.
*   El pin **TX (GPIO 0)** del ESP32 no se utiliza en este caso, ya que solo se recibe información del sensor.

## Código

El archivo `DUST_SENSOR_SDS198.ino` contiene el código fuente para el ESP32.

### Características del Código

*   **SoftwareSerial:** Se utiliza la librería `SoftwareSerial` para establecer una comunicación serie en pines que no son los pines hardware UART por defecto. Esto proporciona flexibilidad a la hora de elegir los pines de conexión.
*   **Lectura de Trama:** El código implementa la función `readFrame()` que se encarga de leer y validar la trama de datos enviada por el sensor. La validación incluye la comprobación de la cabecera, el byte de comando, la cola y el checksum.
*   **Medición de PM100:** El sensor SDS198 en este modo de operación (`CMD = 0xCF`) proporciona únicamente la medición de PM100. El valor se extrae de la trama de datos y se imprime en el monitor serie.

## Uso

1.  Conecte el sensor SDS198 al ESP32 como se indica en la sección de "Conexiones".
2.  Cargue el código `DUST_SENSOR_SDS198.ino` en su ESP32 utilizando el Arduino IDE o su entorno de desarrollo preferido.
3.  Abra el monitor serie a una velocidad de **115200 baudios** para ver las lecturas de PM100.

## Descargo de Responsabilidad

El código se ofrece "tal cual", sin garantías de ningún tipo, y el usuario lo utiliza bajo su propio riesgo.

## Licencia

Este proyecto está bajo la licencia Creative Commons Attribution-NonCommercial 4.0 International (CC BY-NC 4.0).

---
*Hecho por Alejandro Rebolledo (arebolledo@udd.cl)*
