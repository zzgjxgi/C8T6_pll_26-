#include "help_text.h"
// #include <stddef.h>          // 锟结供 NULL
#include <stdint.h>
#include "stm32f10x.h"
#include "usart1_adc.h" // 锟结供 USART1_SendString/SendNum
#include "params.h"
#include "flags_manager.h"

void Show_Help(void)
{
  //=========================锟斤拷锟斤拷锟斤拷锟斤拷========================
  USART1_SendString("\r\n");
  USART1_SendString("    ========================================\r\n");
  USART1_SendString("     PLL Debug Tool v13,GUOJIANXING 20260701\r\n");
  USART1_SendString("     PLL Spectrum Analyzer - Command Help\r\n");
  USART1_SendString("    ========================================\r\n");

  USART1_SendString("\r\n Commands:\r\n");
  USART1_SendString("\r\nBasic \r\n");
  USART1_SendString("  M     - 1-10000 KHz)\r\n");
  USART1_SendString("  0     - 1-10000 KHz\r\n");
  USART1_SendString("  Y     - TX\r\n");
  USART1_SendString("  Z     - RSSI voltage\r\n");
  USART1_SendString("  H     - help\r\n");
  USART1_SendString("  U     - DAC+\r\n");
  USART1_SendString("  V     - DAC-\r\n");
  USART1_SendString("  F     - RX freq\r\n");
  USART1_SendString("  T     - Stop scan\r\n");
  USART1_SendString("  R     - Set scan range 35000,4400000\r\n");

  USART1_SendString("\r\nBand Control:\r\n");
  USART1_SendString("  B0~B8  - band 0~8\r\n");
  USART1_SendString("  BD     - band info\r\n");

  USART1_SendString("\r\nScan Modes:\r\n");
  USART1_SendString("  PA/PB/PC/PD/PJ  - \r\n"); // Spectrum scan (ASCII/JustFloat/Binary/AA BB
  USART1_SendString("  SA/SB/SC/PD/SJ  - Sweep \r\n");
  USART1_SendString("  A/B/C/D/J \r\n"); //- Legacy sweep scan (kept for compatibility
  USART1_SendString("  A     - Firewater\r\n");
  USART1_SendString("  B     - Justfloat\r\n");
  USART1_SendString("  C     - Custom\r\n");
  USART1_SendString("  SV    - Analysis\r\n");
  USART1_SendString("  SU    - Calibrate\r\n");
  USART1_SendString("  SU    - Calibrate\r\n");
  USART1_SendString("  SF    - FFS\r\n"); // 锟斤拷锟斤拷频锟斤拷扫锟斤拷锟斤拷锟斤拷
  USART1_SendString("  SL    - Cal loaded...\r\n");

  USART1_SendString("\r\nOther:\r\n");
  USART1_SendString("  GAIN+/- - Adjust DAC gain \r\n");
  USART1_SendString("  CLR/RST - Clear waveform / Reset device\r\n");
  USART1_SendString("  TL<us>    - TX  delay (us)\r\n");
  USART1_SendString("  RL<us>    -  RX  delay (us)\r\n");
  USART1_SendString("  RLM<ms>    -  RX  delay (ms)\r\n");
  USART1_SendString("  TLM<ms>    -  RX  delay (ms)\r\n");

  USART1_SendString("\r\n Chip_test:\r\n");
  USART1_SendString("  CT*,******:-CT0=145158,CT1=1504 CT2=15E03 CT3=145156\r\n");
  ADC1;                                                            // 锟斤拷锟斤拷写频指锟斤拷频锟斤拷
  USART1_SendString("  CTR*   CTR1,150000,1000 ;\r\n");            // 锟斤拷锟斤拷写频 知锟斤拷频锟绞和达拷锟斤拷
  USART1_SendString("  CJ********  CJ14400000 CJ12800000...\r\n"); // 锟斤拷时锟侥变晶锟藉（锟轿匡拷锟斤拷锟斤拷
  USART1_SendString("  CX********  CX44833300 CJ12800000...\r\n"); // 锟斤拷时锟侥变晶锟藉（一锟斤拷频锟斤拷锟斤拷
  // USART1_SendString("  CR rval\r\n");
  USART1_SendString("  CW  CW4,23,1:\r\n");            // CW4,23,1   锟斤拷 锟斤拷 R4 锟斤拷 DB23 锟斤拷 1锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
  USART1_SendString("  CR  CR4  CR*:\r\n");            // CR4        锟斤拷 锟斤拷取 R4 锟斤拷前值锟斤拷通锟斤拷 MUXOUT 锟斤拷证锟斤拷
  USART1_SendString("  CS  CS****:\r\n");              // CS   4351专锟斤拷HZ细锟斤拷锟斤拷锟斤拷锟斤拷
  USART1_SendString("  CPF  CPF****:\r\n");            // CPF锟斤拷锟斤拷锟斤拷锟饺斤拷频锟斤拷选锟斤拷默锟斤拷200KC
  USART1_SendString("  CPI  CPI**:Output power \r\n"); // CTP,4351锟斤拷锟斤拷锟斤拷锟�-4--+5 dBm
  // 0	0.79 mA1	0.99 mA 2	1.19 mA3	1.38 mA4	1.59 mA (默锟斤拷值)5	1.98 mA6	2.39 mA
  // 7	2.79 mA 8	3.18 mA 9	3.97 mA 10	4.77 mA 11	5.57 mA 12	6.33 mA 13	7.91 mA 14	9.51 mA 15	11.1 mA
  USART1_SendString("  CTP  CTP*_0-4:\r\n"); // 锟斤拷锟绞碉拷锟斤拷0-3锟斤拷4锟斤拷
  USART1_SendString("  R  Reset():\r\n");    // 锟斤拷位锟斤拷锟斤拷 锟斤拷写 R

  //======================锟斤拷锟皆猴拷锟斤拷,锟斤拷印时锟斤拷锟�=====================
  USART1_SendString("  \r\nFunctionl\r\n");
  USART1_SendString("  PrintTime_us_ms\r\n"); // 锟斤拷时锟斤拷锟斤拷微锟诫级时锟斤拷锟�
  //	USART1_SendString("  PrintTime_ms ms\r\n");//锟斤拷时锟斤拷锟斤拷锟斤拷爰妒憋拷锟斤拷

  //=========================锟斤拷锟斤拷丶锟斤拷锟斤拷锟�========================
  USART1_SendString("\r\nGPIO:\r\n");
  USART1_SendString("  PA 0 T/R, 1 DATA, 2 CLK, 3 LE1+3, 4 BAND, 5 LOCK, 6 LE2, 7 LOCK2  8 &15 ADF4351LE&CE\r\n"); // A锟剿匡拷
  USART1_SendString("  PB0 Rssi AD8307,PB1 AD8302, PB11 DAC144110 EN8,\r\n");                                      // B锟剿匡拷

  //=========================锟斤拷锟斤拷锟斤拷锟�========================
  USART1_SendString("  Ready......\r\n");
}