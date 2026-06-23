/*
 * File:   spi.h
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#ifndef SPI_H
#define SPI_H

#include <xc.h>
#include <stdint.h>

/// Initialise SPI1 in master mode and wake up the BMX055 accelerometer.
void setup_spi();

/// Initialise the BMX055 magnetometer (Sleep -> Active).
void setup_mag();

/// Transmit one byte over SPI1 and return the simultaneously received byte.
unsigned int spi_write(unsigned int data);

/// Read one byte from the specified BMX055 accelerometer register.
unsigned char spi_read_register(unsigned char reg);

/// Read the latest X, Y, Z acceleration values from the BMX055.
void Acc_read(volatile int16_t* x, volatile int16_t* y, volatile int16_t* z);

/// Read the latest X, Y, Z magnetometer values from the BMX055.
void mag_read_xyz(volatile int16_t* x, volatile int16_t* y, volatile int16_t* z);

#endif // SPI_H