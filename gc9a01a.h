/*
 * gc9a01a.h  -  Pantalla circular GC9A01A 240x240 por SPI2 (bare metal, sin HAL)
 *
 * Reemplaza a la clase DisplayGC9A01A (.h/.cpp) del programa de Arduino,
 * pero sin ninguna libreria externa: todo esta en este archivo. Dibuja EXACTAMENTE la misma pantalla:
 *   - dos circulos, una linea, textos "SETPOINT" y "ANGULO REAL"
 *   - setpoint (verde, tamano 5), angulo real (cian, tamano 4)
 *   - P / I / D con colores (amarillo = ganancia en edicion)
 *   - redibujado parcial con memoria de valores anteriores (sin parpadeo)
 *
 * Conexiones (tabla ESP32 -> STM32):
 *   CS  = PB12 (GPIO)      SCK = PB13 (SPI2_SCK, AF5)
 *   DC  = PD1  (GPIO)      MOSI = PB15 (SPI2_MOSI, AF5)
 *   RST = PD0  (GPIO)      VCC = 3V, GND = GND
 *
 * La secuencia de inicializacion es la de referencia del fabricante del
 * controlador GC9A01A (muchos de sus registros no estan documentados).
 * La fuente es una de 5x7 puntos (solo mayusculas, digitos y . - = y el simbolo de grado).
 *
 * Es un header con funciones (como la libreria del profe): se incluye UNA vez,
 * despues de aero_periph.h.
 */
#ifndef GC9A01A_H_
#define GC9A01A_H_

#include <stdint.h>
#include "aero_periph.h"

/* Divisor del reloj SPI2 (APB1 = 42 MHz):
 *   0 -> /2 = 21 MHz (rapido)   1 -> /4 = 10.5 MHz   2 -> /8 = 5.25 MHz
 * Si la pantalla muestra basura o puntos al azar, sube este numero (cables largos). */
#define GC_SPI_BR   0

#define GC_W        240
#define GC_H        240

/* Colores RGB565 (formato de 16 bits: 5 rojo, 6 verde, 5 azul) */
#define GC_BLACK        0x0000
#define GC_WHITE        0xFFFF
#define GC_CYAN         0x07FF
#define GC_DARKCYAN     0x03EF
#define GC_GREEN        0x07E0
#define GC_YELLOW       0xFFE0
#define GC_GREENYELLOW  0xAFE5
#define GC_MAGENTA      0xF81F

/* ====================================================================== */
/*  CAPA DE HARDWARE (SPI2 + pines). Se puede sustituir para pruebas en   */
/*  PC definiendo GC_HW_OVERRIDE antes de incluir este archivo.           */
/* ====================================================================== */
#ifndef GC_HW_OVERRIDE

#define GC_SPI2_BASE   0x40003800UL
#define GC_SPI2_CR1    (*(volatile uint32_t *)(GC_SPI2_BASE + 0x00UL))
#define GC_SPI2_SR     (*(volatile uint32_t *)(GC_SPI2_BASE + 0x08UL))
#define GC_SPI2_DR8    (*(volatile uint8_t  *)(GC_SPI2_BASE + 0x0CUL))

/* BSRR: escribir bit n pone el pin en 1; bit n+16 lo pone en 0 (operacion atomica) */
#define GC_BSRR(base)  (*(volatile uint32_t *)((base) + GPIO_OFFSET_BSRR))
#define GC_CS_LOW()    (GC_BSRR(ADDR_GPIOB_BASE) = (1UL << (12 + 16)))
#define GC_CS_HIGH()   (GC_BSRR(ADDR_GPIOB_BASE) = (1UL << 12))
#define GC_DC_LOW()    (GC_BSRR(ADDR_GPIOD_BASE) = (1UL << (1 + 16)))
#define GC_DC_HIGH()   (GC_BSRR(ADDR_GPIOD_BASE) = (1UL << 1))
#define GC_RST_LOW()   (GC_BSRR(ADDR_GPIOD_BASE) = (1UL << (0 + 16)))
#define GC_RST_HIGH()  (GC_BSRR(ADDR_GPIOD_BASE) = (1UL << 0))

static void GC_DELAY_MS(uint32_t ms)
{
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { }
}

static void gc_spi_send(uint8_t b)
{
    while (!(GC_SPI2_SR & (1UL << 1))) { }   /* espera TXE (buffer de TX vacio) */
    GC_SPI2_DR8 = b;
}

static void gc_spi_wait(void)
{
    while (!(GC_SPI2_SR & (1UL << 1))) { }   /* TXE */
    while (GC_SPI2_SR & (1UL << 7)) { }      /* BSY: espera a que termine el ultimo bit */
}

static void gc_hw_init(void)
{
    /* Los pines se configuran aqui para que el driver sea independiente. */
    volatile uint32_t *GPIOB_OSPEEDR = (volatile uint32_t *)(ADDR_GPIOB_BASE + GPIO_OFFSET_OSPEEDR);
    volatile uint32_t *GPIOD_OSPEEDR = (volatile uint32_t *)(ADDR_GPIOD_BASE + GPIO_OFFSET_OSPEEDR);

    ADDR_RCC_AHB1ENR->gpiob_en = 1;
    ADDR_RCC_AHB1ENR->gpiod_en = 1;

    /* Salidas GPIO: CS = PB12, RST = PD0, DC = PD1 */
    ADDR_GPIOB_MODER->moder12 = 1;
    ADDR_GPIOD_MODER->moder0  = 1;
    ADDR_GPIOD_MODER->moder1  = 1;

    /* Funcion alterna AF5 (SPI2): SCK = PB13, MOSI = PB15 */
    ADDR_GPIOB_MODER->moder13 = 2;
    ADDR_GPIOB_MODER->moder15 = 2;
    ADDR_GPIOB_AFRH->AFRH13   = 5;
    ADDR_GPIOB_AFRH->AFRH15   = 5;

    /* Velocidad "muy alta" (11) en los pines del SPI y de control.
     * La libreria no trae OSPEEDR, por eso se accede directo. */
    *GPIOB_OSPEEDR |= (3UL << (2 * 12)) | (3UL << (2 * 13)) | (3UL << (2 * 15));
    *GPIOD_OSPEEDR |= (3UL << (2 * 0))  | (3UL << (2 * 1));

    GC_CS_HIGH();
    GC_DC_HIGH();
    GC_RST_HIGH();

    /* SPI2: maestro, modo 0 (CPOL=0, CPHA=0), 8 bits, MSB primero,
     * NSS por software, solo transmision en una linea (BIDIMODE + BIDIOE). */
    ADDR_RCC_APB1ENR->spi2en = 1;
    GC_SPI2_CR1 = 0;
    GC_SPI2_CR1 = (1UL << 15) | (1UL << 14)          /* BIDIMODE = 1, BIDIOE = 1 (solo TX) */
                | (1UL << 9)  | (1UL << 8)           /* SSM = 1, SSI = 1 */
                | ((uint32_t)GC_SPI_BR << 3)         /* BR: divisor de reloj */
                | (1UL << 2);                        /* MSTR */
    GC_SPI2_CR1 |= (1UL << 6);                       /* SPE: habilita el SPI */
}

#endif /* GC_HW_OVERRIDE */

/* ====================================================================== */
/*  COMANDOS Y VENTANA DE PIXELES                                         */
/* ====================================================================== */

#define GC_CASET   0x2A
#define GC_RASET   0x2B
#define GC_RAMWR   0x2C

/* Envia un comando con n bytes de datos (CS bajo durante toda la operacion) */
static void gc_write_reg(uint8_t cmd, const uint8_t *data, uint8_t n)
{
    uint8_t i;

    GC_CS_LOW();
    GC_DC_LOW();
    gc_spi_send(cmd);
    gc_spi_wait();
    GC_DC_HIGH();
    for (i = 0; i < n; i++)
        gc_spi_send(data[i]);
    gc_spi_wait();
    GC_CS_HIGH();
}

/* Abre la ventana x0..x1, y0..y1 y deja la pantalla lista para recibir pixeles.
 * CS queda en bajo y DC en alto hasta llamar a gc_end_pixels(). */
static void gc_begin_pixels(int x0, int y0, int x1, int y1)
{
    GC_CS_LOW();

    GC_DC_LOW();   gc_spi_send(GC_CASET);  gc_spi_wait();
    GC_DC_HIGH();
    gc_spi_send((uint8_t)(x0 >> 8)); gc_spi_send((uint8_t)x0);
    gc_spi_send((uint8_t)(x1 >> 8)); gc_spi_send((uint8_t)x1);
    gc_spi_wait();

    GC_DC_LOW();   gc_spi_send(GC_RASET);  gc_spi_wait();
    GC_DC_HIGH();
    gc_spi_send((uint8_t)(y0 >> 8)); gc_spi_send((uint8_t)y0);
    gc_spi_send((uint8_t)(y1 >> 8)); gc_spi_send((uint8_t)y1);
    gc_spi_wait();

    GC_DC_LOW();   gc_spi_send(GC_RAMWR);  gc_spi_wait();
    GC_DC_HIGH();
}

static void gc_end_pixels(void)
{
    gc_spi_wait();
    GC_CS_HIGH();
}

/* ====================================================================== */
/*  INICIALIZACION DEL GC9A01A (secuencia de referencia del fabricante) */
/*  Formato: comando, numero de argumentos (bit 7 = espera 150 ms), datos */
/* ====================================================================== */

static const uint8_t gc_init_cmd[] = {
    0xEF, 0,
    0xEB, 1, 0x14,
    0xFE, 0,
    0xEF, 0,
    0xEB, 1, 0x14,
    0x84, 1, 0x40,
    0x85, 1, 0xFF,
    0x86, 1, 0xFF,
    0x87, 1, 0xFF,
    0x88, 1, 0x0A,
    0x89, 1, 0x21,
    0x8A, 1, 0x00,
    0x8B, 1, 0x80,
    0x8C, 1, 0x01,
    0x8D, 1, 0x01,
    0x8E, 1, 0xFF,
    0x8F, 1, 0xFF,
    0xB6, 2, 0x00, 0x00,
    0x36, 1, 0x48,                    /* MADCTL: MX | BGR  (rotacion 0) */
    0x3A, 1, 0x05,                    /* COLMOD: 16 bits por pixel (RGB565) */
    0x90, 4, 0x08, 0x08, 0x08, 0x08,
    0xBD, 1, 0x06,
    0xBC, 1, 0x00,
    0xFF, 3, 0x60, 0x01, 0x04,
    0xC3, 1, 0x13,
    0xC4, 1, 0x13,
    0xC9, 1, 0x22,
    0xBE, 1, 0x11,
    0xE1, 2, 0x10, 0x0E,
    0xDF, 3, 0x21, 0x0C, 0x02,
    0xF0, 6, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A,
    0xF1, 6, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F,
    0xF2, 6, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A,
    0xF3, 6, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F,
    0xED, 2, 0x1B, 0x0B,
    0xAE, 1, 0x77,
    0xCD, 1, 0x63,
    0xE8, 1, 0x34,                    /* frame rate */
    0x62, 12, 0x18, 0x0D, 0x71, 0xED, 0x70, 0x70,
              0x18, 0x0F, 0x71, 0xEF, 0x70, 0x70,
    0x63, 12, 0x18, 0x11, 0x71, 0xF1, 0x70, 0x70,
              0x18, 0x13, 0x71, 0xF3, 0x70, 0x70,
    0x64, 7, 0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07,
    0x66, 10, 0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00, 0x00, 0x00,
    0x67, 10, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10, 0x32, 0x98,
    0x74, 7, 0x10, 0x85, 0x80, 0x00, 0x00, 0x4E, 0x00,
    0x98, 2, 0x3E, 0x07,
    0x35, 0,                          /* TEON */
    0x21, 0,                          /* INVON (inversion de color: necesaria en este panel) */
    0x11, 0x80,                       /* SLPOUT + espera 150 ms */
    0x29, 0x80,                       /* DISPON + espera 150 ms */
    0x00                              /* fin de la lista */
};

static void gc_init(void)
{
    const uint8_t *p = gc_init_cmd;
    uint8_t cmd, x, n;

    gc_hw_init();

    /* Reset por hardware (100 ms alto, 100 ms bajo, 200 ms alto) */
    GC_RST_HIGH();  GC_DELAY_MS(100);
    GC_RST_LOW();   GC_DELAY_MS(100);
    GC_RST_HIGH();  GC_DELAY_MS(200);

    while ((cmd = *p++) != 0)
    {
        x = *p++;
        n = x & 0x7F;
        gc_write_reg(cmd, p, n);
        p += n;
        if (x & 0x80)
            GC_DELAY_MS(150);
    }
}

/* ====================================================================== */
/*  PRIMITIVAS DE DIBUJO                                                  */
/* ====================================================================== */

static void gc_fill_rect(int x, int y, int w, int h, uint16_t color)
{
    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)(color & 0xFF);
    uint32_t n;

    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > GC_W) w = GC_W - x;
    if (y + h > GC_H) h = GC_H - y;
    if (w <= 0 || h <= 0) return;

    gc_begin_pixels(x, y, x + w - 1, y + h - 1);
    n = (uint32_t)w * (uint32_t)h;
    while (n--)
    {
        gc_spi_send(hi);
        gc_spi_send(lo);
    }
    gc_end_pixels();
}

static void gc_fill_screen(uint16_t color)
{
    gc_fill_rect(0, 0, GC_W, GC_H, color);
}

static void gc_hline(int x, int y, int w, uint16_t color)
{
    gc_fill_rect(x, y, w, 1, color);
}

static void gc_pixel(int x, int y, uint16_t color)
{
    gc_fill_rect(x, y, 1, 1, color);
}

/* Circulo (algoritmo del punto medio), solo contorno */
static void gc_circle(int cx, int cy, int r, uint16_t color)
{
    int x = 0, y = r, d = 1 - r;

    while (x <= y)
    {
        gc_pixel(cx + x, cy + y, color);  gc_pixel(cx - x, cy + y, color);
        gc_pixel(cx + x, cy - y, color);  gc_pixel(cx - x, cy - y, color);
        gc_pixel(cx + y, cy + x, color);  gc_pixel(cx - y, cy + x, color);
        gc_pixel(cx + y, cy - x, color);  gc_pixel(cx - y, cy - x, color);

        if (d < 0)
        {
            d += 2 * x + 3;
        }
        else
        {
            d += 2 * (x - y) + 5;
            y--;
        }
        x++;
    }
}

/* ====================================================================== */
/*  FUENTE 5x7 (columnas; el bit 0 es la fila de arriba)                  */
/* ====================================================================== */

static const uint8_t gc_font[59][5] = {      /* ASCII 32 (' ') a 90 ('Z') */
    [' ' - 32] = {0x00, 0x00, 0x00, 0x00, 0x00},
    ['-' - 32] = {0x08, 0x08, 0x08, 0x08, 0x08},
    ['.' - 32] = {0x00, 0x60, 0x60, 0x00, 0x00},
    ['=' - 32] = {0x14, 0x14, 0x14, 0x14, 0x14},
    ['0' - 32] = {0x3E, 0x51, 0x49, 0x45, 0x3E},
    ['1' - 32] = {0x00, 0x42, 0x7F, 0x40, 0x00},
    ['2' - 32] = {0x42, 0x61, 0x51, 0x49, 0x46},
    ['3' - 32] = {0x21, 0x41, 0x45, 0x4B, 0x31},
    ['4' - 32] = {0x18, 0x14, 0x12, 0x7F, 0x10},
    ['5' - 32] = {0x27, 0x45, 0x45, 0x45, 0x39},
    ['6' - 32] = {0x3C, 0x4A, 0x49, 0x49, 0x30},
    ['7' - 32] = {0x01, 0x71, 0x09, 0x05, 0x03},
    ['8' - 32] = {0x36, 0x49, 0x49, 0x49, 0x36},
    ['9' - 32] = {0x06, 0x49, 0x49, 0x29, 0x1E},
    ['A' - 32] = {0x7E, 0x11, 0x11, 0x11, 0x7E},
    ['B' - 32] = {0x7F, 0x49, 0x49, 0x49, 0x36},
    ['C' - 32] = {0x3E, 0x41, 0x41, 0x41, 0x22},
    ['D' - 32] = {0x7F, 0x41, 0x41, 0x22, 0x1C},
    ['E' - 32] = {0x7F, 0x49, 0x49, 0x49, 0x41},
    ['F' - 32] = {0x7F, 0x09, 0x09, 0x09, 0x01},
    ['G' - 32] = {0x3E, 0x41, 0x49, 0x49, 0x7A},
    ['H' - 32] = {0x7F, 0x08, 0x08, 0x08, 0x7F},
    ['I' - 32] = {0x00, 0x41, 0x7F, 0x41, 0x00},
    ['J' - 32] = {0x20, 0x40, 0x41, 0x3F, 0x01},
    ['K' - 32] = {0x7F, 0x08, 0x14, 0x22, 0x41},
    ['L' - 32] = {0x7F, 0x40, 0x40, 0x40, 0x40},
    ['M' - 32] = {0x7F, 0x02, 0x0C, 0x02, 0x7F},
    ['N' - 32] = {0x7F, 0x04, 0x08, 0x10, 0x7F},
    ['O' - 32] = {0x3E, 0x41, 0x41, 0x41, 0x3E},
    ['P' - 32] = {0x7F, 0x09, 0x09, 0x09, 0x06},
    ['Q' - 32] = {0x3E, 0x41, 0x51, 0x21, 0x5E},
    ['R' - 32] = {0x7F, 0x09, 0x19, 0x29, 0x46},
    ['S' - 32] = {0x46, 0x49, 0x49, 0x49, 0x31},
    ['T' - 32] = {0x01, 0x01, 0x7F, 0x01, 0x01},
    ['U' - 32] = {0x3F, 0x40, 0x40, 0x40, 0x3F},
    ['V' - 32] = {0x1F, 0x20, 0x40, 0x20, 0x1F},
    ['W' - 32] = {0x3F, 0x40, 0x38, 0x40, 0x3F},
    ['X' - 32] = {0x63, 0x14, 0x08, 0x14, 0x63},
    ['Y' - 32] = {0x07, 0x08, 0x70, 0x08, 0x07},
    ['Z' - 32] = {0x61, 0x51, 0x49, 0x45, 0x43}
};

static const uint8_t gc_font_grado[5] = {0x00, 0x06, 0x09, 0x09, 0x06};   /* simbolo ° */

#define GC_CHAR_GRADO  ((char)247)           /* mismo codigo que usa el programa de Arduino */

static const uint8_t *gc_glyph(char ch)
{
    static const uint8_t blanco[5] = {0, 0, 0, 0, 0};
    uint8_t c = (uint8_t)ch;

    if (c == 247) return gc_font_grado;
    if (c < 32 || c > 'Z') return blanco;
    return gc_font[c - 32];
}

/* Dibuja un caracter con fondo opaco. Celda = (6*size) x (8*size) pixeles,
 * (5 columnas de glifo + 1 de espacio). */
static void gc_draw_char(int x, int y, char ch, uint16_t fg, uint16_t bg, uint8_t size)
{
    const uint8_t *cols = gc_glyph(ch);
    int w = 6 * size, h = 8 * size;
    int r, c;

    if (x < 0 || y < 0 || x + w > GC_W || y + h > GC_H) return;

    gc_begin_pixels(x, y, x + w - 1, y + h - 1);
    for (r = 0; r < h; r++)
    {
        int gr = r / size;                       /* fila del glifo (0..7) */
        for (c = 0; c < w; c++)
        {
            int gcn = c / size;                  /* columna del glifo (0..5) */
            uint16_t col = bg;

            if (gcn < 5 && gr < 7 && ((cols[gcn] >> gr) & 1))
                col = fg;

            gc_spi_send((uint8_t)(col >> 8));
            gc_spi_send((uint8_t)(col & 0xFF));
        }
    }
    gc_end_pixels();
}

/* Imprime una cadena; devuelve la coordenada x donde termino (como el cursor) */
static int gc_text(int x, int y, const char *s, uint16_t fg, uint8_t size)
{
    while (*s)
    {
        gc_draw_char(x, y, *s, fg, GC_BLACK, size);
        x += 6 * size;
        s++;
    }
    return x;
}

/* ====================================================================== */
/*  FORMATO DE NUMEROS                                                    */
/* ====================================================================== */

static int gc_fmt_uint(char *dst, uint32_t v)
{
    char tmp[11];
    int t = 0, n = 0;

    if (v == 0U) tmp[t++] = '0';
    while (v > 0U)
    {
        tmp[t++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (t > 0) dst[n++] = tmp[--t];
    dst[n] = '\0';
    return n;
}

/* Float con 1 o 2 decimales (dec = 1 o 2) */
static int gc_fmt_float(char *dst, float v, int dec)
{
    uint32_t esc = (dec == 1) ? 10U : 100U;
    uint32_t x, dd;
    int n = 0;

    if (v < 0.0f) { dst[n++] = '-'; v = -v; }

    x = (uint32_t)(v * (float)esc + 0.5f);
    n += gc_fmt_uint(dst + n, x / esc);
    dst[n++] = '.';
    dd = x % esc;
    if (dec == 2)
    {
        dst[n++] = (char)('0' + (dd / 10U));
        dst[n++] = (char)('0' + (dd % 10U));
    }
    else
    {
        dst[n++] = (char)('0' + dd);
    }
    dst[n] = '\0';
    return n;
}

/* ====================================================================== */
/*  PANTALLA DEL AEROPENDULO (equivale a la clase DisplayGC9A01A)         */
/* ====================================================================== */

static int   pantSpAnterior  = -1;
static float pantAngAnterior = -1.0f;
static float pantKpAnt = -1.0f, pantKiAnt = -1.0f, pantKdAnt = -1.0f;
static int   pantModoAnt = -1;

static void Pantalla_DibujarBocetoEstatico(void)
{
    gc_fill_screen(GC_BLACK);

    gc_circle(120, 120, 119, GC_CYAN);
    gc_circle(120, 120, 117, GC_DARKCYAN);

    gc_hline(35, 90, 170, GC_WHITE);

    gc_text(70, 22, "SETPOINT", GC_WHITE, 2);
    gc_text(50, 100, "ANGULO REAL", GC_WHITE, 2);
}

static void Pantalla_Begin(void)
{
    gc_init();
    Pantalla_DibujarBocetoEstatico();
}

static void Pantalla_ActualizarSetpoint(float sp)
{
    int spEnt = (int)sp;

    if (spEnt != pantSpAnterior)
    {
        char buf[12];
        int x;

        gc_fill_rect(40, 42, 160, 43, GC_BLACK);

        if (spEnt < 10)       x = 95;
        else if (spEnt < 100) x = 78;
        else                  x = 62;

        gc_fmt_uint(buf, (uint32_t)spEnt);
        x = gc_text(x, 45, buf, GC_GREEN, 5);

        gc_draw_char(x, 45, GC_CHAR_GRADO, GC_GREEN, GC_BLACK, 2);

        pantSpAnterior = spEnt;
    }
}

static void Pantalla_ActualizarAnguloReal(float ang)
{
    float dif = ang - pantAngAnterior;
    if (dif < 0.0f) dif = -dif;

    if (dif >= 0.2f)
    {
        char buf[16];
        int x;

        gc_fill_rect(30, 122, 180, 38, GC_BLACK);

        if (ang < 10.0f)        x = 82;
        else if (ang < 100.0f)  x = 62;
        else                    x = 48;

        gc_fmt_float(buf, ang, 1);
        x = gc_text(x, 125, buf, GC_CYAN, 4);

        gc_draw_char(x, 125, GC_CHAR_GRADO, GC_CYAN, GC_BLACK, 2);

        pantAngAnterior = ang;
    }
}

static void Pantalla_MostrarValoresPID(float kp, float ki, float kd, int modo)
{
    if (kp != pantKpAnt || ki != pantKiAnt || kd != pantKdAnt || modo != pantModoAnt)
    {
        char buf[20];
        uint16_t color;

        /* P = 0.00 */
        gc_fill_rect(35, 170, 80, 18, GC_BLACK);
        color = (modo == 1) ? GC_YELLOW : GC_GREENYELLOW;
        buf[0] = 'P'; buf[1] = '=';
        gc_fmt_float(buf + 2, kp, 2);
        gc_text(40, 172, buf, color, 2);

        /* I = 0.00 */
        gc_fill_rect(80, 198, 80, 18, GC_BLACK);
        color = (modo == 2) ? GC_YELLOW : GC_WHITE;
        buf[0] = 'I'; buf[1] = '=';
        gc_fmt_float(buf + 2, ki, 2);
        gc_text(85, 200, buf, color, 2);

        /* D = 0.00 */
        gc_fill_rect(130, 170, 80, 18, GC_BLACK);
        color = (modo == 3) ? GC_YELLOW : GC_MAGENTA;
        buf[0] = 'D'; buf[1] = '=';
        gc_fmt_float(buf + 2, kd, 2);
        gc_text(135, 172, buf, color, 2);

        pantKpAnt = kp;
        pantKiAnt = ki;
        pantKdAnt = kd;
        pantModoAnt = modo;
    }
}

#endif /* GC9A01A_H_ */
