#include "Spatial_Nav.h"

#define trigPin 18
#define echoPin 19
#define trigPin2 20
#define echoPin2 21

unsigned long previousTime = 0;

// Sensor ultrassónico 1
long measureDistance() {
    long duration, distance;

    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    duration = pulseIn(echoPin, HIGH, 30000);

    if (duration == 0)
        return -1;

    distance = duration / 58;

    return distance;
}

// Sensor ultrassónico 2
long measureDistance2() {
    long duration2, distance2;

    digitalWrite(trigPin2, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin2, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin2, LOW);

    duration2 = pulseIn(echoPin2, HIGH, 30000);

    if (duration2 == 0)
        return -1;

    distance2 = duration2 / 58;

    return distance2;
}

void setup() {
    Serial.begin(9600);

    while (!Serial && millis() < 3000);

    // Inicialização dos ultrassónicos
    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);
    pinMode(trigPin2, OUTPUT);
    pinMode(echoPin2, INPUT);

    // Inicialização dos quatro sensores ToF
    initSpatialSensors();
}

void loop() {

    // Leitura dos quatro sensores ToF
    SpatialData data = readSpatialSensors();

    // Apresentação das distâncias
    printSpatialDebug(data);

    // Leitura dos sensores ultrassónicos
    unsigned long currentTime = millis();

    //if (currentTime - previousTime >= 600) {
        previousTime = currentTime;

        long distance = measureDistance();
        long distance2 = measureDistance2();

        Serial.print("[Ultrassonico 1]: ");
        Serial.print(distance);
        Serial.print(" cm");

        Serial.print("\tUltrassonico 2]: ");
        Serial.print(distance2);
        Serial.println(" cm");
    //}

    delay(100);
}
