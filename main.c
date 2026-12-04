/*
 * main.c  -  AEROPENDULO con STM32F407 (bare metal, libreria de clase stm32f407g.h)
 *
 * Proyecto: Aeropendulo_SE (STM32CubeIDE, proyecto vacio, SIN HAL)
 * Archivos en Inc/: stm32f407g.h (profe), aero_periph.h, gc9a01a.h, aero_control.h
 *
 * Equivalencias con el codigo en HAL:
 *   HAL_GetTick -> millis() | HAL_ADC_* -> LeerADC() | HAL_UART_Transmit -> UART_Enviar*()
 *   HAL_GPIO_EXTI_Callback -> EXTI9_5_IRQHandler() | snprintf("%.2f") -> AgregarFloat2()
 */

#include "stm32f407g.h"
#include "aero_periph.h"
#include "aero_control.h"

/* El programa de Arduino NO mandaba ningun texto antes de los datos. Dejalo en 0
 * para que LabVIEW reciba solo lineas "sp,ang,err,us". Ponlo en 1 solo para
 * comprobar a mano en una terminal que el UART vive. */
#define ENVIAR_SALUDO  0

/*  MAIN                                                                  */
/* ====================================================================== */

int main(void)
{
    FPU_Enable();
    SystemClock_Config_168MHz();   /* de la libreria del profe */
    SysTick_Init();

    GPIO_Init();
    ADC_Init();
    UART_Init();
    EXTI_Init();
    PWM_Init();
#if USAR_PANTALLA
    Pantalla_Begin();              /* inicializa la GC9A01A y dibuja el fondo (~1 s) */
#endif

    /* ARMADO OBLIGATORIO DEL ESC: 1000 us durante 4 s
     * (equivale al delay(4000) del programa de Arduino). PWM_Init() ya dejo 1000 us. */
    {
        uint32_t t0 = millis();
        while (millis() - t0 < 4000U) { }
    }

    /* Inicializacion del filtro con la posicion actual */
    uint32_t rawInicial = LeerADC(1);
    float xInicial = ((float)rawInicial / 4095.0f) * 90.0f;
    anguloFiltradoAnterior = InterpolarAngulo(xInicial);

    lastPIDTime     = millis();
    lastDisplayTime = millis();

    LedRGB_Escribir(0, 0, 0);
    ActualizarLedsPlaca();

#if ENVIAR_SALUDO
    UART_EnviarTexto("AEROPENDULO STM32F407\r\n");
#endif

    while (1)
    {
        LeerBotonEncoder();
      //  ActualizarEncoder();
        LeerSetpoint();
        ControlPID();
        ActualizarESC();
        EnviarDatosUART();
    }
}
