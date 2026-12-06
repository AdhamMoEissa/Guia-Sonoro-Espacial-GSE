
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <math.h>

// Pinos do LCD (exemplo)
#define TFT_SCLK 6
#define TFT_MOSI 7
#define TFT_CS   12
#define TFT_DC   11
#define TFT_RST  14

Adafruit_ST7789 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);

#define NUM_SENSORES 6
#define MAX_DIST_MM 1800

#define CENTRO_X 120
#define CENTRO_Y 120
#define RAIO 95

unsigned long previousTime = 0;

// Distancias dos seis sensores em mm
uint16_t distancias[NUM_SENSORES];

// Angulos dos sensores
const int angulos[NUM_SENSORES] = {
    0, -45, 45, -90, 90, 180
};


// 1. SIMULAR VALORES DOS SENSORES

void simularLeituras() {

    for (int i = 0; i < NUM_SENSORES; i++) {

        // Valores aleatorios entre 100 e 2200 mm
        distancias[i] = random(100, 2201);
    }
}


// 2. DESENHAR A ESTRUTURA DO RADAR

void desenharRadar() {

    tft.fillScreen(ST77XX_BLACK);

    // Circulos de referencia
    tft.drawCircle(CENTRO_X, CENTRO_Y,
                   RAIO / 3, ST77XX_WHITE);

    tft.drawCircle(CENTRO_X, CENTRO_Y,
                   2 * RAIO / 3, ST77XX_WHITE);

    tft.drawCircle(CENTRO_X, CENTRO_Y,
                   RAIO, ST77XX_WHITE);

    // Linhas dos seis setores
    for (int i = 0; i < NUM_SENSORES; i++) {

        float theta = angulos[i] * PI / 180.0;

        int x = CENTRO_X + RAIO * sin(theta);
        int y = CENTRO_Y - RAIO * cos(theta);

        tft.drawLine(CENTRO_X, CENTRO_Y,
                     x, y, ST77XX_WHITE);
    }

    // Ponto central
    tft.fillCircle(CENTRO_X, CENTRO_Y,
                   4, ST77XX_WHITE);

    tft.drawCircle(CENTRO_X, CENTRO_Y,
                   8, ST77XX_WHITE);
}


// 3. DESENHAR UM OBSTACULO

void desenharObstaculo(uint16_t distancia,
                       int angulo) {

    // Ignorar obstaculos fora do alcance
    if (distancia == 0 || distancia > MAX_DIST_MM)
        return;

    // Converter distancia em pixeis
    float r = distancia * (float)RAIO / MAX_DIST_MM;

    // Converter graus em radianos
    float theta = angulo * PI / 180.0;

    // Calcular coordenadas
    int x = CENTRO_X + r * sin(theta);
    int y = CENTRO_Y - r * cos(theta);

    // Representar obstaculo
    tft.fillCircle(x, y, 4, ST77XX_WHITE);
}


// 4. ATUALIZAR O LCD

void atualizarLCD() {

    desenharRadar();

    for (int i = 0; i < NUM_SENSORES; i++) {

        desenharObstaculo(distancias[i],
                          angulos[i]);
    }

    tft.setTextSize(1);
    tft.setTextColor(ST77XX_WHITE);

    tft.setCursor(102, 8);
    tft.print("FRENTE");

    tft.setCursor(108, 225);
    tft.print("TRAS");

    tft.setCursor(10, 116);
    tft.print("E");

    tft.setCursor(225, 116);
    tft.print("D");
}


void setup() {

    Serial.begin(115200);

    SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);

    tft.init(240, 240);
    tft.setRotation(0);

    simularLeituras();
    atualizarLCD();

    previousTime = millis();
}


void loop() {

    unsigned long currentTime = millis();

    if (currentTime - previousTime >= 1000) {

        previousTime = currentTime;

        simularLeituras();
        atualizarLCD();
    }
}
