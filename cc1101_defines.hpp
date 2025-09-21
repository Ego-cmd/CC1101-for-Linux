#pragma once

#define CS_GPIO 23
#define GDO0 25
#define GDO2 24

#define CC1101_SRES   0x30  // Reset chip
#define CC1101_SFSTXON 0x31
#define CC1101_SXOFF  0x32
#define CC1101_SCAL   0x33
#define CC1101_SRX    0x34
#define CC1101_STX    0x35
#define CC1101_SIDLE  0x36
#define CC1101_SAFC   0x37
#define CC1101_SWOR   0x38
#define CC1101_SPWD   0x39
#define CC1101_SFRX   0x3A
#define CC1101_SFTX   0x3B
#define CC1101_SWORRST 0x3C
#define CC1101_SNOP   0x3D

#define CC1101_IOCFG2   0x00
#define CC1101_IOCFG1   0x01
#define CC1101_IOCFG0   0x02
#define CC1101_FIFOTHR  0x03
#define CC1101_SYNC1    0x04
#define CC1101_SYNC0    0x05
#define CC1101_PKTLEN   0x06
#define CC1101_PKTCTRL1 0x07
#define CC1101_PKTCTRL0 0x08
#define CC1101_ADDR     0x09
#define CC1101_CHANNR   0x0A
#define CC1101_FSCTRL1  0x0B
#define CC1101_FSCTRL0  0x0C
#define CC1101_FREQ2    0x0D
#define CC1101_FREQ1    0x0E
#define CC1101_FREQ0    0x0F
#define CC1101_MDMCFG4  0x10
#define CC1101_MDMCFG3  0x11
#define CC1101_MDMCFG2  0x12
#define CC1101_MDMCFG1  0x13
#define CC1101_MDMCFG0  0x14
#define CC1101_DEVIATN  0x15
#define CC1101_MCSM2    0x16
#define CC1101_MCSM1    0x17
#define CC1101_MCSM0    0x18
#define CC1101_FOCCFG   0x19
#define CC1101_BSCFG    0x1A
#define CC1101_AGCCTRL2 0x1B
#define CC1101_AGCCTRL1 0x1C
#define CC1101_AGCCTRL0 0x1D
#define CC1101_WOREVT1  0x1E
#define CC1101_WOREVT0  0x1F
#define CC1101_WORCTRL  0x20
#define CC1101_FREND1   0x21
#define CC1101_FREND0   0x22
#define CC1101_FSCAL3   0x23
#define CC1101_FSCAL2   0x24
#define CC1101_FSCAL1   0x25
#define CC1101_FSCAL0   0x26
#define CC1101_TEST2    0x2C
#define CC1101_TEST1    0x2D
#define CC1101_TEST0    0x2E
#define CC1101_FIFO     0x3F
#define CC1101_LQI      0xF3

// Status/ FIFO
#define CC1101_PARTNUM     0x30 | 0xC0
#define CC1101_VERSION     0x31 | 0xC0
#define CC1101_MARCSTATE   0x35 | 0xC0
#define CC1101_TXBYTES     0x3A | 0xC0
#define CC1101_RXBYTES     0x3B | 0xC0

#define CC1101_PATABLE   0x3E
#define CC1101_FIFO      0x3F

// Bity operací
#define CC1101_READ_SINGLE  0x80
#define CC1101_READ_BURST   0xC0
#define CC1101_WRITE_BURST  0x40

// PA table 
#define PA_TABLE {0x00,0x12,0x0e,0x34,0x60,0xc5,0xc1,0xc0}

struct registerSetting_t
{
    uint8_t register_addr;
    uint8_t value;
};

// const registerSetting_t preferredSettings[]= 
// {
//   {CC1101_FSCTRL1,     0x0E},
//   {CC1101_FREQ2,       0x10},
//   {CC1101_FREQ1,       0xA7},
//   {CC1101_FREQ0,       0x62},
//   {CC1101_MDMCFG4,     0x0E},
//   {CC1101_MDMCFG3,     0x3B},
//   {CC1101_MDMCFG2,     0x73},
//   {CC1101_MDMCFG1,     0x72},
//   {CC1101_DEVIATN,     0x00},
//   {CC1101_MCSM0,       0x18},
//   {CC1101_FOCCFG,      0x1D},
//   {CC1101_BSCFG,       0x1C},
//   {CC1101_AGCCTRL2,    0xC7},
//   {CC1101_AGCCTRL1,    0x00},
//   {CC1101_AGCCTRL0,    0xB0},
//   {CC1101_FREND1,      0xB6},
//   {CC1101_FREND0,      0x17},
//   {CC1101_FSCAL3,      0xEA},
//   {CC1101_FSCAL2,      0x2A},
//   {CC1101_FSCAL1,      0x00},
//   {CC1101_FSCAL0,      0x1F},
//   {CC1101_TEST0,       0x09},

//   {CC1101_MCSM1,       0b00101111}, //CCA If RSSI below threshold unless currently receiving a packet/Stay in RX/After TX to RX 
//   {CC1101_PKTCTRL1,    0b00001001},
//   {CC1101_ADDR,        0x01},
//   {CC1101_CHANNR,      0x0A},
//   {CC1101_IOCFG2,      0x06}, //End of packet indication
//   {CC1101_IOCFG0,      0x07}, //Packed received indication - GDO0 high when packet received
// };

//#define PA_TABLE {0x03,0x00,0x00,0x00,0x00,0x00,0x00,0x00}

// Address Config = No address check 
// Base Frequency = 432.999817 
// CRC Autoflush = false 
// CRC Enable = true 
// Carrier Frequency = 434.999329 
// Channel Number = 10 
// Channel Spacing = 199.951172 
// Data Format = Normal mode 
// Data Rate = 9.9926 
// Deviation = 19.042969 
// Device Address = 0 
// Manchester Enable = false 
// Modulated = true 
// Modulation Format = GFSK 
// PA Ramping = true 
// Packet Length = 30 
// Packet Length Mode = Variable packet length mode. Packet length configured by the first byte after sync word 
// Preamble Count = 4 
// RX Filter BW = 101.562500 
// Sync Word Qualifier Mode = 30/32 sync word bits detected 
// TX Power = 0 
// Whitening = true 
static const registerSetting_t preferredSettings[]= 
{
  
  {CC1101_FSCTRL1,     0x0C},
  {CC1101_FREQ2,       0x10},
  {CC1101_FREQ1,       0xA7},
  {CC1101_FREQ0,       0x62},
  {CC1101_MDMCFG4,     0x2D},
  {CC1101_MDMCFG3,     0x3B},
  {CC1101_MDMCFG2,     0x13},
  {CC1101_DEVIATN,     0x62},
  {CC1101_MCSM0,       0x18},
  {CC1101_FOCCFG,      0x1D},
  {CC1101_BSCFG,       0x1C},
  {CC1101_AGCCTRL2,    0xC7},
  {CC1101_AGCCTRL1,    0x00},
  {CC1101_AGCCTRL0,    0xB0},
  {CC1101_WORCTRL,     0xFB},
  {CC1101_FREND1,      0xB6},
  {CC1101_FREND0,      0x17},
  {CC1101_FSCAL3,      0xEA},
  {CC1101_FSCAL2,      0x2A},
  {CC1101_FSCAL1,      0x00},
  {CC1101_FSCAL0,      0x1F},
  {CC1101_TEST0,       0x09},

  {CC1101_FIFOTHR,     0b00001111},
  {CC1101_MCSM1,       0b00101111}, //CCA If RSSI below threshold unless currently receiving a packet/Stay in RX/After TX to RX 
  {CC1101_PKTCTRL1,    0b00001001},
  //{CC1101_ADDR,        0x01},
  {CC1101_IOCFG2,      0x07}, //Packed received indication - GDO0 high when packet received
  {CC1101_IOCFG0,      0x06}, //End of packet indication
  //{CC1101_CHANNR,      0x0A},
  {CC1101_PKTLEN,      81}
};