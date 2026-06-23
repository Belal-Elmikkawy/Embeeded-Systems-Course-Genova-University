/*
 * File:   spi.c
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */


#include "spi.h"
#include "timer.h"

/// Active-low CS macros for the BMX055 accelerometer (RB3).
#define ACC_CS_LOW()    (LATBbits.LATB3 = 0)
#define ACC_CS_HIGH()   (LATBbits.LATB3 = 1)

/// Active-low CS macros for the BMX055 magnetometer (RD6).
#define MAG_CS_LOW()    (LATDbits.LATD6 = 0)
#define MAG_CS_HIGH()   (LATDbits.LATD6 = 1)


/// Initialise SPI1 and run the BMX055 accelerometer startup sequence.
void setup_spi()
{
    /// SPI data direction: MISO input, SCK/MOSI output.
    TRISAbits.TRISA1  = 1;
    TRISFbits.TRISF12 = 0;
    TRISFbits.TRISF13 = 0;

    /// All three chip-selects as outputs, deselected by default.
    TRISBbits.TRISB3 = 0;
    TRISBbits.TRISB4 = 0;
    TRISDbits.TRISD6 = 0;
    LATBbits.LATB3   = 1;
    LATBbits.LATB4   = 1;
    LATDbits.LATD6   = 1;

    /// PPS mapping.
    RPINR20bits.SDI1R = 0b0010001;
    RPOR12bits.RP109R = 0b000101;
    RPOR11bits.RP108R = 0b000110;

    /// SPI1 control register configuration.
    SPI1STATbits.SPIEN  = 0;
    SPI1CON1bits.MSTEN  = 1;
    SPI1CON1bits.MODE16 = 0;
    SPI1CON1bits.CKP    = 1;
    SPI1CON1bits.CKE    = 0;
    SPI1CON1bits.SPRE   = 0b101;
    SPI1CON1bits.PPRE   = 0b10;
    SPI1STATbits.SPIEN  = 1;

    /// Wake the accelerometer (PMU_LPW <- 0x00).
    ACC_CS_LOW();
    tmr_wait_ms(TIMER2, 3);
    spi_write(0x11 & 0x7F);
    spi_write(0x00);
    ACC_CS_HIGH();
    tmr_wait_ms(TIMER2, 3);

    /// Set accelerometer bandwidth to 1000 Hz (PMU_BW <- 0x0F).
    ACC_CS_LOW();
    tmr_wait_ms(TIMER2, 3);
    spi_write(0x10 & 0x7F);
    spi_write(0x0F);
    ACC_CS_HIGH();
    tmr_wait_ms(TIMER2, 3);
}


/// Bring the BMX055 magnetometer up: Suspend -> Sleep -> Active.
void setup_mag()
{
    /// Suspend -> Sleep: write 0x01 to power register 0x4B.
    MAG_CS_LOW();
    tmr_wait_ms(TIMER2, 3);
    spi_write(0x4B & 0x7F);
    spi_write(0x01);
    MAG_CS_HIGH();
    tmr_wait_ms(TIMER2, 5);                                     /// >= 3 ms transition

    /// Sleep -> Active: write 0x00 to op-mode register 0x4C (normal, 10 Hz).
    MAG_CS_LOW();
    tmr_wait_ms(TIMER2, 3);
    spi_write(0x4C & 0x7F);
    spi_write(0x00);
    MAG_CS_HIGH();
    tmr_wait_ms(TIMER2, 3);
}


/// Single-byte SPI transfer in master mode.
unsigned int spi_write(unsigned int data) {
    while (SPI1STATbits.SPITBF == 1);
    SPI1BUF = data;
    while (SPI1STATbits.SPIRBF == 0);
    return SPI1BUF;
}


/// Read one byte from an accelerometer register.
unsigned char spi_read_register(unsigned char reg) {
    unsigned char val;
    ACC_CS_LOW();
    spi_write(reg | 0x80);
    val = spi_write(0x00);
    ACC_CS_HIGH();
    return val;
}


/// Read one byte from a magnetometer register.
static unsigned char mag_read_register(unsigned char reg)
{
    unsigned char val;
    MAG_CS_LOW();
    spi_write(reg | 0x80);
    val = spi_write(0x00);
    MAG_CS_HIGH();
    return val;
}


/// Read and reconstruct the X, Y, Z accelerometer values.
void Acc_read(volatile int16_t* x, volatile int16_t* y, volatile int16_t* z) {

    unsigned char x_lsb = spi_read_register(0x02);
    unsigned char x_msb = spi_read_register(0x03);
    if ((x_lsb & 0x01) == 1) {
        *x = ((int16_t)(x_msb << 8) | (x_lsb & 0xF0)) >> 4;
    }

    unsigned char y_lsb = spi_read_register(0x04);
    unsigned char y_msb = spi_read_register(0x05);
    if ((y_lsb & 0x01) == 1) {
        *y = ((int16_t)(y_msb << 8) | (y_lsb & 0xF0)) >> 4;
    }

    unsigned char z_lsb = spi_read_register(0x06);
    unsigned char z_msb = spi_read_register(0x07);
    if ((z_lsb & 0x01) == 1) {
        *z = ((int16_t)(z_msb << 8) | (z_lsb & 0xF0)) >> 4;
    }
}


/// Read X, Y, Z magnetometer outputs (X/Y 13-bit, Z 15-bit signed).
void mag_read_xyz(volatile int16_t* x, volatile int16_t* y, volatile int16_t* z)
{
    /// X axis (13-bit).
    unsigned char x_lsb = mag_read_register(0x42);
    unsigned char x_msb = mag_read_register(0x43);
    *x = ((int16_t)((x_msb << 8) | (x_lsb & 0xF8))) >> 3;

    /// Y axis (13-bit).
    unsigned char y_lsb = mag_read_register(0x44);
    unsigned char y_msb = mag_read_register(0x45);
    *y = ((int16_t)((y_msb << 8) | (y_lsb & 0xF8))) >> 3;

    /// Z axis (15-bit, different mask).
    unsigned char z_lsb = mag_read_register(0x46);
    unsigned char z_msb = mag_read_register(0x47);
    *z = ((int16_t)((z_msb << 8) | (z_lsb & 0xFE))) >> 1;
}