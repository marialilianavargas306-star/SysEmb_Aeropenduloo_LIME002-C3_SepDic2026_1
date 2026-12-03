#include "DisplayGC9A01A.h"

DisplayGC9A01A::DisplayGC9A01A(uint8_t csPin, uint8_t dcPin, uint8_t rstPin) 
    : _tft(csPin, dcPin, rstPin), 
      _spAnterior(-1), 
      _angAnterior(-1.0), 
      _kpAnt(-1.0), 
      _kiAnt(-1.0), 
      _kdAnt(-1.0), 
      _modoAnt(-1) {}

void DisplayGC9A01A::begin() {
    _tft.begin();
    _tft.setRotation(0);
    dibujarBocetoEstatico();
}

void DisplayGC9A01A::dibujarBocetoEstatico() {
    _tft.fillScreen(GC9A01A_BLACK);
    _tft.setFont();

    _tft.drawCircle(120, 120, 119, GC9A01A_CYAN);
    _tft.drawCircle(120, 120, 117, GC9A01A_DARKCYAN);

    _tft.drawFastHLine(35, 90, 170, GC9A01A_WHITE);

    _tft.setTextSize(2);
    _tft.setTextColor(GC9A01A_WHITE);
    _tft.setCursor(70, 22);
    _tft.print("SETPOINT");

    _tft.setCursor(50, 100);
    _tft.print("ANGULO REAL");
}

void DisplayGC9A01A::actualizarSetpoint(float sp) {
    int spEnt = (int)sp;
    if (spEnt != _spAnterior) {
        _tft.fillRect(40, 42, 160, 43, GC9A01A_BLACK);
        
        _tft.setFont(); 
        _tft.setTextSize(5); 
        _tft.setTextColor(GC9A01A_GREEN);

        if (spEnt < 10)       _tft.setCursor(95, 45);
        else if (spEnt < 100) _tft.setCursor(78, 45);
        else                  _tft.setCursor(62, 45);

        _tft.print(spEnt);

        _tft.setTextSize(2);
        _tft.print((char)247);

        _spAnterior = spEnt;
    }
}

void DisplayGC9A01A::actualizarAnguloReal(float ang) {
    if (abs(ang - _angAnterior) >= 0.2) {
        _tft.fillRect(30, 122, 180, 38, GC9A01A_BLACK);

        _tft.setFont(); 
        _tft.setTextSize(4); 
        _tft.setTextColor(GC9A01A_CYAN);

        if (ang < 10.0)        _tft.setCursor(82, 125);
        else if (ang < 100.0)  _tft.setCursor(62, 125);
        else                   _tft.setCursor(48, 125);

        _tft.print(ang, 1);

        _tft.setTextSize(2);
        _tft.print((char)247);

        _angAnterior = ang;
    }
}

void DisplayGC9A01A::mostrarValoresPIDArco(float kp, float ki, float kd, int modo) {
    if (kp != _kpAnt || ki != _kiAnt || kd != _kdAnt || modo != _modoAnt) {
        _tft.setFont(); 
        _tft.setTextSize(2);

        // --- P=0.00 ---
        _tft.fillRect(35, 170, 80, 18, GC9A01A_BLACK);
        _tft.setCursor(40, 172);
        if (modo == 1) _tft.setTextColor(GC9A01A_YELLOW); 
        else           _tft.setTextColor(GC9A01A_GREENYELLOW);
        _tft.print("P=");
        _tft.print(kp, 2);

        // --- I=0.00 ---
        _tft.fillRect(80, 198, 80, 18, GC9A01A_BLACK);
        _tft.setCursor(85, 200);
        if (modo == 2) _tft.setTextColor(GC9A01A_YELLOW); 
        else           _tft.setTextColor(GC9A01A_WHITE);
        _tft.print("I=");
        _tft.print(ki, 2);

        // --- D=0.00 ---
        _tft.fillRect(130, 170, 80, 18, GC9A01A_BLACK);
        _tft.setCursor(135, 172);
        if (modo == 3) _tft.setTextColor(GC9A01A_YELLOW); 
        else           _tft.setTextColor(GC9A01A_MAGENTA);
        _tft.print("D=");
        _tft.print(kd, 2);

        _kpAnt = kp; 
        _kiAnt = ki; 
        _kdAnt = kd; 
        _modoAnt = modo;
    }
}