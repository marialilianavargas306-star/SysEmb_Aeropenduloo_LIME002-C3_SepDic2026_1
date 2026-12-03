#ifndef DISPLAY_GC9A01A_H
#define DISPLAY_GC9A01A_H

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>

class DisplayGC9A01A {
public:
    DisplayGC9A01A(uint8_t csPin, uint8_t dcPin, uint8_t rstPin);
    
    void begin();
    void dibujarBocetoEstatico();
    void actualizarSetpoint(float sp);
    void actualizarAnguloReal(float ang);
    void mostrarValoresPIDArco(float kp, float ki, float kd, int modo);

private:
    Adafruit_GC9A01A _tft;
    
    int _spAnterior;
    float _angAnterior;
    float _kpAnt, _kiAnt, _kdAnt;
    int _modoAnt;
};

#endif // DISPLAY_GC9A01A_H