# Avaota A1 40-pin header (H1)

**Bold** = UART4 (pins 21, 13) and UART5 (pins 11, 5). Board side assumes Raspberry Pi orientation (unverified).

🔴 Power ⚫ Ground 🟢 UART 🔵 I²C-capable 🟣 UART or I²C (pinmux) 🟠 SPI-LCD ⚪ GPIO

| Board side | Function | Signal | Pin | Pin | Signal | Function | Outer edge |
|:---:|---:|---:|---:|:---|:---|:---|:---:|
| ▓ | 3.3 V | VCC-3V3 🔴 | 1 | 2 | 🔴 VBUS | 5 V | ┃ |
| ▓ | GPIO | PE15 ⚪ | 3 | 4 | 🔴 VBUS | 5 V | ┃ |
| ▓ | **UART5 RX** | **PE14 🟢** | **5** | 6 | ⚫ GND | | ┃ |
| ▓ | TWI1-SCK, U6-TX, U5-RTS | PE11 🟣 | 7 | 8 | 🟢 CPUX-TX | Console TX | ┃ |
| ▓ | | GND ⚫ | 9 | 10 | 🟢 CPUX-RX | Console RX | ┃ |
| ▓ | **UART5 TX** | **PE13 🟢** | **11** | 12 | ⚪ PE0 | GPIO | ┃ |
| M | **UART4 RX** | **PE2 🟢** | **13** | 14 | ⚫ GND | | ┃ |
| A | TWI3-SDA, U4-CTS | PE4 🟣 | 15 | 16 | 🟣 PE3 | TWI3-SCK, U4-RTS | ┃ |
| I | 3.3 V | VCC-3V3 🔴 | 17 | 18 | ⚪ PE9 | GPIO | ┃ |
| N | GPIO | PE6 ⚪ | 19 | 20 | ⚫ GND | | ┃ |
| ▓ | **UART4 TX** | **PE1 🟢** | **21** | 22 | ⚪ PE5 | GPIO | ┃ |
| B | GPIO | PE8 ⚪ | 23 | 24 | ⚪ PE7 | GPIO | ┃ |
| O | | GND ⚫ | 25 | 26 | 🟣 PE12 | TWI1-SDA, U6-RX, U5-CTS | ┃ |
| A | GPIO | PE10 ⚪ | 27 | 28 | 🔵 STWI1-SCK | PM2, I²C clock | ┃ |
| R | PM3, I²C data | STWI1-SDA 🔵 | 29 | 30 | ⚫ GND | | ┃ |
| D | PL9, LCD reset | SPI-LCD-RST 🟠 | 31 | 32 | 🟠 SPI-LCD-BLK | PL8, backlight | ┃ |
| ▓ | PL10, LCD select | SPI-LCD-CS 🟠 | 33 | 34 | ⚫ GND | | ┃ |
| ▓ | PL12, LCD data | SPI-LCD-MOSI 🟠 | 35 | 36 | 🟠 SPI-LCD-CLK | PL11, LCD clock | ┃ |
| ▓ | PM0, DSP TX | DSP-UART-TX 🟢 | 37 | 38 | 🟠 SPI-LCD-DC | PL13, data/cmd | ┃ |
| ▓ | | GND ⚫ | 39 | 40 | 🟢 DSP-UART-RX | PM1, DSP RX | ┃ |
