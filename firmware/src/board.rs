//! Pin assignments for NORA-B216 module (nRF54L10)
//!
//! Source: u-blox NORA-B2 data sheet (UBXDOC-1023859458-38975), table 6 "Pin list".
//! Net names from the PCB netlist (window-sensor.kicad_pcb).
//!
//! NORA-B216 module pin → nRF54L10 GPIO:
//!   A3 (I2C_SCL)  → P1.11  → /SCL
//!   B4 (I2C_SDA)  → P1.12  → /SDA
//!   A5 (GPIO)     → P0.00  → /HALL (TMAG5273 INT)
//!   A6 (GPIO)     → P0.01  → /MEMS_INT1 (LIS2DTW12 INT1)
//!   C8 (GPIO)     → P0.02  → /MEMS_INT2 (LIS2DTW12 INT2)
//!   H9 (GPIO)     → P1.10  → LED D2 (Red) anode
//!   J8 (GPIO)     → P1.13  → LED D1 (Blue) anode
//!   D2 (QSPI_D0)  → P2.02  → /UART_TX (debug telemetry, also SWO)
//!
//! Not to be used as GPIO: P1.00/P1.01 (B6/C6) drive the 32.768 kHz crystal Y1,
//! P1.02/P1.03 (C5/B5) are the unconnected NFC pads.
//!
//! LEDs are active-high: GPIO drives anode, cathode through resistor to GND.

use embassy_nrf::peripherals;

// I2C bus (shared: TMAG5273A2 @ 0x35, LIS2DTW12 @ 0x19, SHT4x @ 0x44)
pub type I2cScl = peripherals::P1_11;
pub type I2cSda = peripherals::P1_12;

// Hall sensor interrupt (active-low, wake-from-sleep trigger)
pub type HallInt = peripherals::P0_00;

// MEMS accelerometer interrupts
pub type MemsInt1 = peripherals::P0_01;
pub type MemsInt2 = peripherals::P0_02;

// LEDs (active-high drive)
pub type LedBlue = peripherals::P1_13;
pub type LedRed = peripherals::P1_10;

// Debug UART TX
pub type UartTx = peripherals::P2_02;
