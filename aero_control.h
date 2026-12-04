/*
 * aero_control.h  -  Control del aeropendulo: sensor, encoder, PID y datos a LabVIEW
 *
 * Pines (tabla de conexiones ESP32 -> STM32F407 Discovery):
 *   PE9 PWM al ESC (TIM1_CH1) | PA1 sensor WTH118 (ADC canal 1)
 *   PC1 potenciometro setpoint (ADC canal 11) | PA2 USART2_TX a LabVIEW
 *   PD9 encoder CLK (EXTI9) | PD8 encoder DT | PB14 encoder SW
 *   PB4 / PB5 / PB0 LED RGB (rojo/verde/azul): estado del error, como en Arduino
 *   PD12 / PD13 / PD14 LEDs de la placa: ganancia en edicion (Kp / Ki / Kd)
 *   Pantalla GC9A01A: CS PB12, SCK PB13, MOSI PB15, DC PD1, RST PD0 (ver gc9a01a.h)
 * Se incluye UNA sola vez, desde main.c (despues de aero_periph.h).
 */
#ifndef AERO_CONTROL_H_
#define AERO_CONTROL_H_

#include "aero_periph.h"
#include "gc9a01a.h"          /* pantalla circular GC9A01A (SPI2) */

/* SEGURIDAD: el codigo original calcula usFinal pero NO lo manda al ESC.
 *   0 = el ESC recibe siempre 1000 us (motor parado, solo se arma el ESC)
 *   1 = el ESC recibe usFinal (la helice gira). Activar solo con la helice
 *       protegida y despues de validar los datos en LabVIEW. */
#define ESC_ENVIAR_CONTROL   1

/* Pantalla GC9A01A: 1 = usarla, 0 = apagarla (por si se desconecta o para depurar) */
#define USAR_PANTALLA        1

/* LED RGB: 1 si enciende con nivel alto (catodo comun), 0 si es anodo comun */
#define LED_RGB_ACTIVO_ALTO  1

/* ====================================================================== */
/*  VARIABLES DEL AEROPENDULO                                             */
/* ====================================================================== */

/* Ganancias iniciales: las MISMAS del programa de Arduino que ya funciono.
 * (La propuesta experimental Kp=1.5, Ki=0.2, Kd=0.05 de la version en HAL
 * no esta probada; se pueden ajustar con el encoder.) */
float Kp = 3.00f;
float Ki = 1.50f;
float Kd = 1.00f;

/* Limite del termino integral: debe alcanzar para sostener el brazo */
#define I_MAXIMO             400.0f
float anguloAnterior = 0.0f;

/* Maximo que suma el PID: pulso maximo = 1145 + PID_MAXIMO = 1600 us */
#define PID_MAXIMO           455.0f

float setpoint = 0.0f;
float setpointFiltrado = 0.0f;

float anguloReal = 0.0f;
float anguloFiltradoAnterior = 0.0f;

float error = 0.0f;
float lastError = 0.0f;

float pTerm = 0.0f;
float iTerm = 0.0f;
float dTerm = 0.0f;

float usFinal = 1000.0f;

int modoEdicion = 0;                 /* 0 = nada, 1 = Kp, 2 = Ki, 3 = Kd */

volatile int encoderPos = 0;         /* la modifica la interrupcion */
int lastEncoderPos = 0;
int estadoSWAnterior = 1;

uint32_t ultimoDebounceBoton = 0;
uint32_t lastPIDTime = 0;
uint32_t lastDisplayTime = 0;

const uint32_t pidSampleTimeMs = 10;
const uint32_t displayRefreshMs = 100;

#define NUM_PUNTOS 3

/* Calibracion medida: raw 3480 = 0, 2751 = 45, 1877 = 90 grados */
float x_puntos[NUM_PUNTOS] = {
    76.48f, 60.46f, 41.25f
};

float y_grados[NUM_PUNTOS] = {
    0.0f, 45.0f, 90.0f
};

char mensajeUART[120];

/* Lectura cruda promedio del sensor (0-4095), para verla en Live Expressions */
volatile uint32_t rawSensor = 0;

/* Falla del sensor: lectura fuera del rango fisico en 3 ciclos seguidos.
 * Queda enclavada (motor parado) hasta reiniciar la placa. */
#define RAW_MINIMO          1650U
#define RAW_MAXIMO          3700U
#define MUESTRAS_FALLA      3
volatile int fallaSensor = 0;
int contadorFalla = 0;

/* ====================================================================== */
/*  INTERPOLACION DEL SENSOR WTH118                                       */
/* ====================================================================== */

float InterpolarAngulo(float x)
{
    int i;

    if (x >= x_puntos[0])
        return y_grados[0];

    if (x <= x_puntos[NUM_PUNTOS - 1])
        return y_grados[NUM_PUNTOS - 1];

    for (i = 0; i < NUM_PUNTOS - 1; i++)
    {
        if (x <= x_puntos[i] && x >= x_puntos[i + 1])
        {
            float m = (y_grados[i + 1] - y_grados[i]) /
                      (x_puntos[i + 1] - x_puntos[i]);

            return y_grados[i] + m * (x - x_puntos[i]);
        }
    }

    return 0.0f;
}

/* ====================================================================== */
/*  LECTURA DEL SENSOR Y FILTROS                                          */
/* ====================================================================== */

float LeerAnguloReal(void)
{
    uint32_t sumaRaw = 0;
    int i;

    /* Promedio de cinco lecturas ADC */
    for (i = 0; i < 5; i++)
        sumaRaw += LeerADC(1);               /* canal 1 = PA1 */

    rawSensor = sumaRaw / 5U;

    float rawPromedio = (float)sumaRaw / 5.0f;

    /* Escalado utilizado en el programa original */
    float x = (rawPromedio / 4095.0f) * 90.0f;

    float anguloSinFiltrar = InterpolarAngulo(x);

    /* Filtro exponencial pasa-bajas, alfa = 0.20 */
    float alfa = 0.20f;

    float anguloFiltrado = alfa * anguloSinFiltrar +
                           (1.0f - alfa) * anguloFiltradoAnterior;

    anguloFiltradoAnterior = anguloFiltrado;

    return anguloFiltrado;
}

/* ====================================================================== */
/*  INTERRUPCION DEL ENCODER (PD9 = CLK)                                  */
/*  Reemplaza a HAL_GPIO_EXTI_Callback. El nombre del handler debe ser    */
/*  EXTI9_5_IRQHandler (es el de las lineas 5 a 9).                       */
/* ====================================================================== */

void EXTI9_5_IRQHandler(void)
{
    static uint32_t ultimoFlanco = 0;

    if (ADDR_EXTI_PR->pr9)
    {
        /* Limpiar la bandera: se escribe 1 SOLO en el bit 9 */
        *(volatile uint32_t *)(ADDR_EXTI_BASE + EXTI_OFFSET_PR) = (1UL << 9);

        /* Antirrebote simple: ignora flancos separados menos de 2 ms */
        uint32_t ahora = millis();
        if (ahora - ultimoFlanco < 2U)
            return;
        ultimoFlanco = ahora;

        if (ADDR_GPIOD_IDR->idr8)            /* DT (PD8) en alto -> un sentido */
            encoderPos++;
        else                                 /* DT en bajo -> el otro */
            encoderPos--;
    }
}

/* ====================================================================== */
/*  LED RGB (igual que actualizarLED() del programa de Arduino)           */
/*    modo de edicion -> naranja/amarillo                                 */
/*    error <= 2 grados -> verde | <= 8 grados -> cian | mas -> rojo      */
/*  (En Arduino se usaba PWM para el naranja; aqui los colores son        */
/*   encendido/apagado, por eso se ve amarillo.)                          */
/* ====================================================================== */

static void LedRGB_Escribir(int r, int g, int b)
{
#if !LED_RGB_ACTIVO_ALTO
    r = !r; g = !g; b = !b;
#endif
    ADDR_GPIOB_ODR->odr4 = r;                /* PB4 rojo  */
    ADDR_GPIOB_ODR->odr5 = g;                /* PB5 verde */
    ADDR_GPIOB_ODR->odr0 = b;                /* PB0 azul  */
}

static void ActualizarLedRGB(float sp, float ang, int modo)
{
    if (modo != 0)
    {
        LedRGB_Escribir(1, 1, 0);
    }
    else
    {
        float diff = absf(sp - ang);

        if (diff <= 2.0f)       LedRGB_Escribir(0, 1, 0);
        else if (diff <= 8.0f)  LedRGB_Escribir(0, 1, 1);
        else                    LedRGB_Escribir(1, 0, 0);
    }
}

/* LEDs de la tarjeta Discovery: sustituyen a la pantalla para saber que
 * ganancia se esta editando (verde PD12 = Kp, naranja PD13 = Ki, rojo PD14 = Kd). */
static void ActualizarLedsPlaca(void)
{
    ADDR_GPIOD_ODR->odr12 = (modoEdicion == 1);
    ADDR_GPIOD_ODR->odr13 = (modoEdicion == 2);
    ADDR_GPIOD_ODR->odr14 = (modoEdicion == 3);
}

/* ====================================================================== */
/*  ACTUALIZACION DE GANANCIAS PID                                        */
/* ====================================================================== */

void ActualizarEncoder(void)
{
    int posicion;

    /* Lectura segura de la variable modificada por la interrupcion */
    IRQ_DESACTIVAR();
    posicion = encoderPos;
    IRQ_ACTIVAR();

    if (posicion != lastEncoderPos)
    {
        int cambio = posicion - lastEncoderPos;

        lastEncoderPos = posicion;

        if (modoEdicion == 1)
        {
            Kp += cambio * 0.10f;

            if (Kp < 0.0f)  Kp = 0.0f;
            if (Kp > 20.0f) Kp = 20.0f;
        }
        else if (modoEdicion == 2)
        {
            Ki += cambio * 0.01f;

            if (Ki < 0.0f) Ki = 0.0f;
            if (Ki > 15.0f) Ki = 15.0f;
        }
        else if (modoEdicion == 3)
        {
            Kd += cambio * 0.05f;

            if (Kd < 0.0f)  Kd = 0.0f;
            if (Kd > 10.0f) Kd = 10.0f;
        }
    }
}

/* ====================================================================== */
/*  BOTON DEL ENCODER (PB14)                                               */
/* ====================================================================== */

void LeerBotonEncoder(void)
{
    uint32_t ahora = millis();

    int estadoActual = ADDR_GPIOB_IDR->idr14;

    if (estadoSWAnterior == 1 && estadoActual == 0)
    {
        if (ahora - ultimoDebounceBoton > 200)
        {
            modoEdicion = (modoEdicion + 1) % 4;
            ActualizarLedsPlaca();

            ultimoDebounceBoton = ahora;
        }
    }

    estadoSWAnterior = estadoActual;
}

/* ====================================================================== */
/*  LECTURA DEL SETPOINT (PC1)                                            */
/* ====================================================================== */

void LeerSetpoint(void)
{
    uint32_t rawPerilla = LeerADC(11);       /* canal 11 = PC1 */

    /* Conversion de 0-4095 a 0-80 grados.
     * Igual que map(raw, 0, 4095, 0, 80) de Arduino: division ENTERA (trunca). */
    float setpointCalc = (float)((rawPerilla * 80U) / 4095U);

    /* Filtro de referencia original (histeresis de 1.2 grados) */
    if (absf(setpointCalc - setpointFiltrado) >= 1.2f)
    {
        setpointFiltrado = setpointCalc;
    }

    setpoint = setpointFiltrado;
}

/* ====================================================================== */
/*  CONTROLADOR PID                                                       */
/* ====================================================================== */

void ControlPID(void)
{
    uint32_t ahora = millis();

    if (ahora - lastPIDTime >= pidSampleTimeMs)
    {
        float dt = (ahora - lastPIDTime) / 1000.0f;

        lastPIDTime = ahora;

        /* Lectura angular filtrada */
        anguloReal = LeerAnguloReal();

        /* Calculo del error */
        error = setpoint - anguloReal;

        /* PROPORCIONAL */
        pTerm = Kp * error;

        /* INTEGRAL CON ANTI-WINDUP */
        if (setpoint <= 2.0f)
        {
            iTerm = 0.0f;
        }
        else
        {
            iTerm += Ki * error * dt;

            if (iTerm > I_MAXIMO) iTerm = I_MAXIMO;
            if (iTerm < 0.0f)   iTerm = 0.0f;
        }

        /* DERIVATIVO */
        if (dt > 0.0f)
        {
            /* Derivada del angulo (no del error): sin golpe al mover la perilla */
            dTerm = -Kd * (anguloReal - anguloAnterior) / dt;
        }

        lastError = error;
        anguloAnterior = anguloReal;

        /* SUMA DE LOS TRES TERMINOS */
        float sumaPID = pTerm + iTerm + dTerm;

        if (sumaPID > PID_MAXIMO) sumaPID = PID_MAXIMO;
        if (sumaPID < 0.0f)   sumaPID = 0.0f;

        /* SALIDA CALCULADA.
         * Se conserva el calculo original.
         * No se transmite al ESC en esta version. */
        usFinal = 1000.0f;

        if (setpoint > 2.0f)
        {
            usFinal = 1145.0f + sumaPID;
        }

        /* PROTECCION: sensor desconectado o fuera de rango */
        if (rawSensor < RAW_MINIMO || rawSensor > RAW_MAXIMO)
        {
            if (contadorFalla < MUESTRAS_FALLA)
                contadorFalla++;
        }
        else
        {
            contadorFalla = 0;
        }

        if (contadorFalla >= MUESTRAS_FALLA)
            fallaSensor = 1;

        if (fallaSensor)
        {
            iTerm = 0.0f;
            usFinal = 1000.0f;
        }
    }
}

/* ====================================================================== */
/*  SALIDA AL ESC (PE9, PWM 50 Hz)                                        */
/* ====================================================================== */

void ActualizarESC(void)
{
#if ESC_ENVIAR_CONTROL
    PWM_SetUs(usFinal);
#else
    PWM_SetUs(1000.0f);                      /* motor parado */
#endif
}

/* ====================================================================== */
/*  ENVIO DE DATOS A LABVIEW                                              */
/*  Formato CSV:  Setpoint, Angulo, Error(%), Salida PID                  */
/* ====================================================================== */

void EnviarDatosUART(void)
{
    uint32_t ahora = millis();

    if (ahora - lastDisplayTime >= displayRefreshMs)
    {
#if USAR_PANTALLA
        Pantalla_ActualizarSetpoint(setpoint);
        Pantalla_ActualizarAnguloReal(anguloReal);
        Pantalla_MostrarValoresPID(Kp, Ki, Kd, modoEdicion);
#endif
        ActualizarLedRGB(setpoint, anguloReal, modoEdicion);

        float errPct;
        int n = 0;

        if (setpoint > 0.0f)
            errPct = (absf(error) / setpoint) * 100.0f;
        else
            errPct = absf(error);

        n += AgregarFloat2(&mensajeUART[n], setpoint);
        mensajeUART[n++] = ',';
        n += AgregarFloat2(&mensajeUART[n], anguloReal);
        mensajeUART[n++] = ',';
        n += AgregarFloat2(&mensajeUART[n], errPct);
        mensajeUART[n++] = ',';
        n += AgregarFloat2(&mensajeUART[n], usFinal);
        mensajeUART[n++] = '\r';
        mensajeUART[n++] = '\n';

        UART_EnviarBuffer(mensajeUART, n);

        lastDisplayTime = ahora;
    }
}


#endif /* AERO_CONTROL_H_ */
