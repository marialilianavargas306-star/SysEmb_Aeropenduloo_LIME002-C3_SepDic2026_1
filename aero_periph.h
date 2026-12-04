/*
 * aero_periph.h  -  Drivers de perifericos del aeropendulo (bare metal)
 *
 * Usa la libreria de clase stm32f407g.h. Contiene:
 *   SysTick (millis), FPU, GPIO, ADC1, USART2 (TX), EXTI9, PWM del ESC (TIM1), LeerADC(),
 *   envio de texto por UART y formateo de floats.
 *
 * IMPORTANTE: es un header con funciones (igual que la libreria del profe),
 * asi que se incluye UNA sola vez, desde main.c.
 */
#ifndef AERO_PERIPH_H_
#define AERO_PERIPH_H_

#include <stdint.h>
#include "stm32f407g.h"

/* Si el proyecto no trae SystemInit (proyecto vacio), esta version debil evita
 * el error de linker. Si existe una real, esa tiene prioridad. */
__attribute__((weak)) void SystemInit(void) { }

/* ====================================================================== */
/*  TIEMPO: SysTick cada 1 ms (reemplaza a HAL_GetTick)                   */
/* ====================================================================== */

static volatile uint32_t msTicks = 0;

/* El nombre debe ser EXACTAMENTE este: es el que usa la tabla de vectores
 * del archivo startup (.s). */
void SysTick_Handler(void)
{
    msTicks++;
}

static uint32_t millis(void)
{
    return msTicks;
}

static void SysTick_Init(void)
{
    ADDR_STK_LOAD->reload = 168000U - 1U;   /* 168 MHz / 1000 = 1 ms */
    ADDR_STK_VAL->current = 0;
    ADDR_STK_CTRL->clksource = 1;           /* reloj del procesador (168 MHz) */
    ADDR_STK_CTRL->tickint   = 1;           /* genera interrupcion */
    ADDR_STK_CTRL->enable    = 1;
}

/* ====================================================================== */
/*  UTILIDADES                                                            */
/* ====================================================================== */

#define IRQ_DESACTIVAR()   __asm volatile ("cpsid i" ::: "memory")
#define IRQ_ACTIVAR()      __asm volatile ("cpsie i" ::: "memory")

static float absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

/* Habilita la unidad de punto flotante (FPU) del Cortex-M4 */
static void FPU_Enable(void)
{
    *(volatile uint32_t *)0xE000ED88UL |= (0xFUL << 20);   /* CPACR: CP10 y CP11 */
    __asm volatile ("dsb" ::: "memory");
    __asm volatile ("isb" ::: "memory");
}

/* ====================================================================== */
/*  INICIALIZACION DE PERIFERICOS                                         */
/* ====================================================================== */

static void GPIO_Init(void)
{
    /* Reloj de los puertos A, B, C, D y E */
    ADDR_RCC_AHB1ENR->gpioa_en = 1;
    ADDR_RCC_AHB1ENR->gpiob_en = 1;
    ADDR_RCC_AHB1ENR->gpioc_en = 1;
    ADDR_RCC_AHB1ENR->gpiod_en = 1;
    ADDR_RCC_AHB1ENR->gpioe_en = 1;

    /* --- Sensores (analogico = 11) --- */
    ADDR_GPIOA_MODER->moder1 = 3;            /* PA1 = ADC1_IN1  : sensor WTH118  */
    ADDR_GPIOC_MODER->moder1 = 3;            /* PC1 = ADC1_IN11 : setpoint       */

    /* --- UART hacia LabVIEW: PA2 = USART2_TX (funcion alterna AF7) --- */
    ADDR_GPIOA_MODER->moder2 = 2;
    ADDR_GPIOA_AFRL->AFRL2   = 7;

    /* --- Motor: PE9 = TIM1_CH1 (funcion alterna AF1) --- */
    ADDR_GPIOE_MODER->moder9 = 2;
    ADDR_GPIOE_AFRH->AFRH9   = 1;

    /* --- Encoder: PD9 = CLK, PD8 = DT, PB14 = SW (entradas con pull-up) --- */
    ADDR_GPIOD_MODER->moder9  = 0;
    ADDR_GPIOD_MODER->moder8  = 0;
    ADDR_GPIOB_MODER->moder14 = 0;
    ADDR_GPIOD_PUPDR->pupdr9  = 1;
    ADDR_GPIOD_PUPDR->pupdr8  = 1;
    ADDR_GPIOB_PUPDR->pupdr14 = 1;

    /* --- LED RGB: PB4 = rojo, PB5 = verde, PB0 = azul (salidas) --- */
    ADDR_GPIOB_MODER->moder4 = 1;
    ADDR_GPIOB_MODER->moder5 = 1;
    ADDR_GPIOB_MODER->moder0 = 1;

    /* --- LEDs de la placa: PD12, PD13, PD14 (modo de edicion) --- */
    ADDR_GPIOD_MODER->moder12 = 1;
    ADDR_GPIOD_MODER->moder13 = 1;
    ADDR_GPIOD_MODER->moder14 = 1;

    /* La pantalla (PB12 CS, PB13 SCK, PB15 MOSI, PD1 DC, PD0 RST) se configura
     * dentro de gc9a01a.h (gc_hw_init). */
}

static void ADC_Init(void)
{
    volatile uint32_t *ADC1_SMPR1 = (volatile uint32_t *)(ADDR_ADC1_BASE + 0x0CUL);
    volatile uint32_t *ADC1_SMPR2 = (volatile uint32_t *)(ADDR_ADC1_BASE + 0x10UL);
    volatile uint32_t i;

    ADDR_RCC_APB2ENR->adc1_en = 1;

    /* Prescaler: PCLK2 (84 MHz) / 4 = 21 MHz (el maximo permitido es 36 MHz) */
    ADDR_ADC_CCR->adcpre = 1;

    ADDR_ADC1_CR1->res   = 0;                /* 12 bits */
    ADDR_ADC1_CR2->align = 0;                /* alineado a la derecha */
    ADDR_ADC1_CR2->cont  = 0;                /* una conversion por disparo */
    ADDR_ADC1_SQR1->l    = 0;                /* secuencia de 1 conversion */

    /* Tiempo de muestreo = 56 ciclos (011) en los canales 1 y 11.
     * (Equivale a ADC_SAMPLETIME_56CYCLES del codigo HAL.)
     * La libreria no trae SMPR1/SMPR2, por eso se accede directo.
     *   SMPR2: canal 1  -> bits [5:3]
     *   SMPR1: canal 11 -> bits [5:3]  (canal 10 = [2:0], 11 = [5:3]) */
    *ADC1_SMPR2 = (3UL << 3);
    *ADC1_SMPR1 = (3UL << 3);

    ADDR_ADC1_CR2->adon = 1;                 /* enciende el ADC */
    for (i = 0; i < 10000; i++) { }          /* tiempo de estabilizacion */
}

static void UART_Init(void)
{
    ADDR_RCC_APB1ENR->usart2en = 1;

    /* 115200 baudios con PCLK1 = 42 MHz:
     * USARTDIV = 42e6 / (16 * 115200) = 22.786
     * Mantisa = 22, Fraccion = 0.786 * 16 = 12.58 -> 13 */
    ADDR_USART2_BRR->DIV_Mantissa = 22;
    ADDR_USART2_BRR->DIV_Fraction = 13;

    ADDR_USART2_CR1->TE = 1;                 /* transmisor */
    ADDR_USART2_CR1->UE = 1;                 /* habilita USART2 */
}

static void EXTI_Init(void)
{
    /* EXTICR3 controla las lineas EXTI8..EXTI11. La libreria solo trae EXTICR1,
     * por eso se accede directo. Linea 9 = bits [7:4]; puerto D = 0b0011. */
    volatile uint32_t *SYSCFG_EXTICR3 = (volatile uint32_t *)(ADDR_SYSCFG_BASE + 0x10UL);

    ADDR_RCC_APB2ENR->syscfg_en = 1;

    *SYSCFG_EXTICR3 = (*SYSCFG_EXTICR3 & ~(0xFUL << 4)) | (3UL << 4);

    ADDR_EXTI_IMR->mr9   = 1;                /* desenmascara la linea 9 */

    ADDR_EXTI_FTSR->tr9  = 1;                /* flanco de bajada */

    ADDR_NVIC_ISER0->exti9_5 = 1;            /* habilita EXTI9_5 en el NVIC */
}

/* ====================================================================== */
/*  PWM DEL ESC: PE9 = TIM1_CH1, 50 Hz, pulso en microsegundos            */
/*  La libreria no trae TIM1, por eso se usan registros directos.         */
/* ====================================================================== */

#define TIM1_BASE_ADDR   0x40010000UL
#define TIM1_CR1         (*(volatile uint32_t *)(TIM1_BASE_ADDR + 0x00UL))
#define TIM1_EGR         (*(volatile uint32_t *)(TIM1_BASE_ADDR + 0x14UL))
#define TIM1_CCMR1       (*(volatile uint32_t *)(TIM1_BASE_ADDR + 0x18UL))
#define TIM1_CCER        (*(volatile uint32_t *)(TIM1_BASE_ADDR + 0x20UL))
#define TIM1_PSC         (*(volatile uint32_t *)(TIM1_BASE_ADDR + 0x28UL))
#define TIM1_ARR         (*(volatile uint32_t *)(TIM1_BASE_ADDR + 0x2CUL))
#define TIM1_CCR1        (*(volatile uint32_t *)(TIM1_BASE_ADDR + 0x34UL))
#define TIM1_BDTR        (*(volatile uint32_t *)(TIM1_BASE_ADDR + 0x44UL))
//Con el reloj de 168 MHz, PSC = 50 (divide entre 51) y ARR = 65535,
//el periodo queda en unos 19.9 ms, o sea ≈ 50 Hz. PWM_SetUs() convierte microsegundos en cuentas para CCR1
//y limita el valor entre 1000 y 2000 para que nunca mande algo peligroso.
static void PWM_SetUs(float us)
{
    if (us < 1000.0f) us = 1000.0f;          /* limites seguros del ESC */
    if (us > 2000.0f) us = 2000.0f;
    /* 16 bits: 65536 cuentas = 19894.4 us */
    TIM1_CCR1 = (uint32_t)(us * 65536.0f / 19894.4f + 0.5f);
}

static void PWM_Init(void)
{
    ADDR_RCC_APB2ENR->tim1_en = 1;

    /* Reloj de TIM1 = 168 MHz (APB2 /2 con timer x2).
     * 16 bits: PSC = 50 y ARR = 65535 -> periodo 19.89 ms (50.27 Hz) */
    TIM1_PSC = 51U - 1U;
    TIM1_ARR = 65536U - 1U;

    TIM1_CCMR1 = (6UL << 4) | (1UL << 3);    /* OC1M = PWM modo 1, OC1PE = 1 */
    TIM1_CCER  = (1UL << 0);                 /* CC1E: habilita la salida CH1 */
    TIM1_BDTR  = (1UL << 15);                /* MOE: obligatorio en TIM1 */

    PWM_SetUs(1000.0f);                      /* ESC en minimo (armado, motor parado) */

    TIM1_CR1  |= (1UL << 7);                 /* ARPE */
    TIM1_EGR   = 1UL;                        /* UG: carga PSC/ARR */
    TIM1_CR1  |= 1UL;                        /* CEN: arranca el timer */
}

/* ====================================================================== */
/*  UART: ENVIO DE TEXTO                                                  */
/* ====================================================================== */

static void UART_EnviarByte(uint8_t dato)
{
    while (!ADDR_USART2_SR->TXE) { }         /* espera registro de transmision vacio */
    ADDR_USART2_DR->DR = dato;
}

static void UART_EnviarBuffer(const char *buf, int longitud)
{
    int i;
    for (i = 0; i < longitud; i++)
        UART_EnviarByte((uint8_t)buf[i]);
    while (!ADDR_USART2_SR->TC) { }          /* espera a que termine el ultimo byte */
}

static inline void UART_EnviarTexto(const char *texto)
{
    int n = 0;
    while (texto[n] != '\0')
        n++;
    UART_EnviarBuffer(texto, n);
}

/* Escribe un float con 2 decimales en dst. Devuelve cuantos caracteres escribio. */
static int AgregarFloat2(char *dst, float v)
{
    int n = 0;
    int t = 0;
    char tmp[12];
    uint32_t x, ent, dec;

    if (v < 0.0f)
    {
        dst[n++] = '-';
        v = -v;
    }

    x   = (uint32_t)(v * 100.0f + 0.5f);
    ent = x / 100U;
    dec = x % 100U;

    if (ent == 0U)
        tmp[t++] = '0';
    while (ent > 0U)
    {
        tmp[t++] = (char)('0' + (ent % 10U));
        ent /= 10U;
    }
    while (t > 0)
        dst[n++] = tmp[--t];

    dst[n++] = '.';
    dst[n++] = (char)('0' + (dec / 10U));
    dst[n++] = (char)('0' + (dec % 10U));

    return n;
}

/* ====================================================================== */
/*  LECTURA ADC                                                           */
/* ====================================================================== */

uint32_t LeerADC(uint32_t canal)
{
    uint32_t timeout = 100000;

    ADDR_ADC1_SQR3->sq1 = canal;             /* canal de la 1a (y unica) conversion */
    ADDR_ADC1_CR2->swstart = 1;              /* inicia conversion por software */

    while (!ADDR_ADC1_SR->eoc)               /* espera fin de conversion */
    {
        if (--timeout == 0)
            return 0;
    }

    return ADDR_ADC1_DR->data;               /* leer DR limpia la bandera EOC */
}


#endif /* AERO_PERIPH_H_ */
