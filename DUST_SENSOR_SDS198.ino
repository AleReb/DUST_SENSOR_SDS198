// Incluye la librería SoftwareSerial para permitir la comunicación serie en otros pines digitales.
#include <SoftwareSerial.h>

// Define los pines para la comunicación serie por software.
#define RX_PIN 39 // Pin RX del ESP32 conectado al TX del sensor.
#define TX_PIN 0  // Pin TX del ESP32 (no se usa para recibir datos del sensor).
// Crea una instancia de SoftwareSerial para la comunicación con el sensor.
SoftwareSerial sdsSerial(RX_PIN, TX_PIN); // RX, TX

// Define los bytes de la trama de datos del sensor.
const byte HEADER = 0xAA; // Cabecera de la trama.
const byte CMD    = 0xCF; // Byte de comando.
const byte TAIL   = 0xAB; // Cola de la trama.

// Función para leer una trama de datos del sensor.
bool readFrame(byte* buf) {
  // Sincroniza con la cabecera de la trama.
  int b;
  while ((b = sdsSerial.read()) != -1) {
    if ((byte)b == HEADER) {
      buf[0] = HEADER;
      break;
    }
  }
  if (b == -1) return false; // No se encontró la cabecera.

  // Lee los 9 bytes restantes de la trama.
  if (sdsSerial.readBytes(buf + 1, 9) != 9) return false;

  // Verifica el byte de comando y la cola de la trama.
  if (buf[1] != CMD || buf[9] != TAIL) return false;

  // Calcula el checksum sumando los bytes de datos (DATA1 a DATA6).
  byte sum = 0;
  for (int i = 2; i <= 7; i++) {
    sum += buf[i];
  }
  // Compara el checksum calculado con el recibido.
  return (sum == buf[8]);
}

// Configuración inicial del programa.
void setup() {
  // Inicia la comunicación serie con el ordenador.
  Serial.begin(115200);
  // Inicia la comunicación serie con el sensor SDS198.
  sdsSerial.begin(9600);
  Serial.println("SDS198 (CF) -> PM100 only");
}

// Bucle principal del programa.
void loop() {
  byte frame[10]; // Buffer para almacenar la trama de datos.
  // Si se lee una trama válida...
  if (readFrame(frame)) {
    // Extrae el valor de PM100 de la trama.
    // El valor de PM100 se forma con los bytes 5 (MSB) y 4 (LSB) de la trama.
    uint16_t pm100 = (uint16_t)((frame[5] << 8) | frame[4]); // en μg/m3
    // Imprime el valor de PM100 en el monitor serie.
    Serial.print("PM100 (TSP): ");
    Serial.print(pm100);
    Serial.println(" ug/m3");
  }
  // Espera un segundo antes de la siguiente lectura.
  delay(1000);
}
