
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <math.h>

#define TFT_SCLK 6
#define TFT_MOSI 7
#define TFT_CS   12
#define TFT_DC   13
#define TFT_RST  0

Adafruit_ST7735 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);

#define NUM_SENSORES 6
#define MAX_DIST_MM 1800

int centroX;
int centroY;
int raio;

unsigned long previousTime = 0;

// Distancias dos sensores em mm
uint16_t distancias[NUM_SENSORES];

// Angulos dos sensores
const int angulos[NUM_SENSORES] = {
    0, -45, 45, -90, 90, 180
};

// 1. SIMULAR LEITURAS

void simularLeituras() {

    for (int i = 0; i < NUM_SENSORES; i++) {

        distancias[i] = random(100, 2201);
    }
}

// 2. DESENHAR RADAR

void desenharRadar() {

    tft.fillScreen(ST77XX_BLACK);

    // Desenhar os tres circulos
    for (int i = 1; i <= 3; i++) {

        tft.drawCircle(centroX, centroY,
                       i * raio / 3,
                       ST77XX_WHITE);
    }

    // Desenhar as linhas dos seis setores
    for (int i = 0; i < NUM_SENSORES; i++) {

        float theta = angulos[i] * PI / 180.0;

        int x = centroX + raio * sin(theta);
        int y = centroY - raio * cos(theta);

        tft.drawLine(centroX, centroY,
                     x, y, ST77XX_WHITE);
    }
}

// 3. DESENHAR OBSTACULOS

void desenharObstaculo(uint16_t distancia,
                       int angulo) {

    // Ignorar obstaculos fora do alcance
    if (distancia == 0 || distancia > MAX_DIST_MM)
        return;

    // Converter distancia em pixeis
    float r = distancia * (float)raio / MAX_DIST_MM;

    // Converter graus em radianos
    float theta = angulo * PI / 180.0;

    // Calcular coordenadas do obstaculo
    int x = centroX + round(r * sin(theta));
    int y = centroY - round(r * cos(theta));

    // Desenhar ponto branco
    tft.fillCircle(x, y, 3, ST77XX_WHITE);
}

// 4. MOSTRAR VALORES NO LCD

void mostrarValoresNoEcra() {

    tft.setFont(NULL);
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextWrap(false);

    int largura = tft.width();
    int altura = tft.height();

    // Posicoes horizontais
    int x1 = 2;
    int x2 = largura / 3 + 2;
    int x3 = 2 * largura / 3 + 2;

    // Posicoes verticais
    int y1 = 2;
    int y2 = altura - 18;

    // SUPERIOR ESQUERDO
    tft.setCursor(x1, y1);
    tft.print("FE:");

    tft.setCursor(x1, y1 + 9);
    tft.print(distancias[1] / 10);
    tft.print("cm");

    // SUPERIOR CENTRAL
    tft.setCursor(x2, y1);
    tft.print("F:");

    tft.setCursor(x2, y1 + 9);
    tft.print(distancias[0] / 10);
    tft.print("cm");

    // SUPERIOR DIREITO
    tft.setCursor(x3, y1);
    tft.print("FD:");

    tft.setCursor(x3, y1 + 9);
    tft.print(distancias[2] / 10);
    tft.print("cm");

    // INFERIOR ESQUERDO
    tft.setCursor(x1, y2);
    tft.print("E:");

    tft.setCursor(x1, y2 + 9);
    tft.print(distancias[3] / 10);
    tft.print("cm");

    // INFERIOR CENTRAL
    tft.setCursor(x2, y2);
    tft.print("T:");

    tft.setCursor(x2, y2 + 9);
    tft.print(distancias[5] / 10);
    tft.print("cm");

    // INFERIOR DIREITO
    tft.setCursor(x3, y2);
    tft.print("D:");

    tft.setCursor(x3, y2 + 9);
    tft.print(distancias[4] / 10);
    tft.print("cm");
}

// 5. ATUALIZAR LCD

void atualizarLCD() {

    desenharRadar();

    // Desenhar os obstaculos
    for (int i = 0; i < NUM_SENSORES; i++) {

        desenharObstaculo(distancias[i],
                          angulos[i]);
    }

    // Representar o utilizador
    tft.fillCircle(centroX, centroY,
                   3, ST77XX_WHITE);

    tft.drawCircle(centroX, centroY,
                   5, ST77XX_WHITE);

    // Mostrar as seis distancias
    mostrarValoresNoEcra();
}

// SETUP

void setup() {

    Serial.begin(115200);

    // Inicializar SPI
    SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);

    // Inicializar LCD ST7735
    tft.initR(INITR_BLACKTAB);
    tft.setRotation(0);

    // Impedir quebra automatica de texto
    tft.setTextWrap(false);

    // Calcular centro do ecra
    centroX = tft.width() / 2;
    centroY = tft.height() / 2;

    // Reservar espaco para os valores
    raio = min(tft.width() / 2 - 5,
               tft.height() / 2 - 25);

    simularLeituras();
    atualizarLCD();

    previousTime = millis();
}

// LOOP

void loop() {

    unsigned long currentTime = millis();

    if (currentTime - previousTime >= 1000) {

        previousTime = currentTime;

        simularLeituras();
        atualizarLCD();
    }
}
