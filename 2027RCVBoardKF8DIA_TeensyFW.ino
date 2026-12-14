//  2027RCVBoardKF8DIA_TeensyFW.ino

//  This code is intended to run on the Teensy 4.0 module on 2027RCVBoardKF8DIA Rev. 1.0., built by Aidan Ghylin KF8DIA.

//  This code serves to sample radio transceiver audio at a 40 kHz rate, store it and transmit it over a 20 MHz SPI interface to an ESP32-S2-Devkit-1M-N4R2, another module
//  on this board. The ESP32 will take care of storing this audio data on a remote server by sending it over HTTP.

//  This code requires a GPS lock to function properly. Connect to a GPS antenna using an SMA connector using the SMA connector on the prototype.

//  REVISION HISTORY
//  Rev #         Date          Author          Description
//  1.0.          2026-12-11    KF8DIA          Initial code working.
//  1.10.         2026-12-12    KF8DIA          Cleaned up formatting and updated documentation.
//  1.20.         2026-12-12    KF8DIA          Corrected issue with ADC initialization in GPS_PPS_ISR()

#include <ADC.h>
#include <SPI.h>
#include <DMAChannel.h>
#include <AnalogBufferDMA.h>
#include <Arduino.h>
#include <string>

//  Program state variable definitions
volatile bool GPS_lock = false;                                                                                                 //  Indicates whether we have a GPS lock.
volatile bool ESP_SPI_busy = false;                                                                                             //  We set this flag after beginning a SPI transmission to the ESP32, so that we don't begin another transmission while one is active.
volatile bool SPI_transaction_status_indicator = false;                                                                         //  Keep this flag true to keep the LED green or red for 400 ms after SPI transaction attempt.
volatile bool UTC_second_fault = false;                                                                                         //  Raise this flag if we detect that the UTC second stops advancing.

//  Program counter definitions
volatile int GPS_fix_PPS_counter = 0;                                                                                           //  Incremented every GPS PPS pulse. Used to verify whether we have a lock.
volatile int UTC_second_fault_counter = 0;                                                                                      //  We increment this every GPS PPS pulse in which the UTC second fault flag is raised.

//  Program timer definitions
IntervalTimer GPS_UART_RX_timer;                                                                                                //  Used for clocking incoming bits from the GPS UART interface.
IntervalTimer GPS_UART_TX_timer;                                                                                                //  Used for transmitting configuration sentences to the GPS UART interface.
IntervalTimer status_LED_timer;                                                                                                 //  Used for timing changes to the indicator LED.

//  ADC DMA and SPI DMA buffer declarations. We need to make sure they're 32-byte aligned, so that they're DMA-capable, preventing data corruption.
DMAMEM __attribute__ ((aligned(32))) uint16_t ADC_buffer[38400];                                                                //  Use this buffer as the immediate destination for all ADC samples. 
DMAMEM __attribute__ ((aligned(32))) uint8_t SPI_buffer[38432];                                                                 //  Use this buffer for the actual SPI transmission.

//  ADC DMA descriptor declarations. Since this transfer involves 38.4 kB, we split them up into separate 19.2 kB transfers.
DMAMEM DMASetting ADC_DMA_setting_1;
DMAMEM DMASetting ADC_DMA_setting_2;

//  For SPI transmission, we need three separate sets of descriptors.
DMAMEM DMASetting SPI_DMA_setting_1;
DMAMEM DMASetting SPI_DMA_setting_2;
DMAMEM DMASetting SPI_DMA_setting_3;

//  GPS UART RX structure (bit-level)
volatile bool GPS_UART_RX_buffer[8];                                              //  Bits will be stored here as they are clocked in.
volatile int GPS_UART_RX_buffer_pointer = 0;                                      //  Array pointer.
volatile uint8_t GPS_UART_RX_last_byte = 0;                                       //  Last received byte.
volatile bool GPS_UART_RX_new_byte_available = false;                             //  This flag indicates to the event loop that a new byte is ready.
volatile bool GPS_UART_listening = false;                                         //  This flag determines whether or not we process any new bytes from the GPS UART interface.

//  GPS UART RX structure (byte-level)
volatile uint8_t GPS_UART_RX_bytes_FIFO[1024];                                    //  New bytes will be added to this FIFO.
volatile int GPS_UART_RX_bytes_FIFO_head = 0;                                     //  FIFO head pointer.
volatile int GPS_UART_RX_bytes_FIFO_tail = 0;                                     //  FIFO tail pointer.
volatile uint8_t GPS_UART_RX_current_sentence[100];                               //  Used to construct sentences from bytes as they are added to the FIFO.
volatile int GPS_UART_RX_current_sentence_pointer = 0;                            //  Array pointer.
volatile uint8_t GPS_UART_RX_previous_sentence[100];                              //  Snapshot of a snetence after it is fully received.
volatile int GPS_UART_RX_previous_sentence_pointer = 0;                           //  Array pointer.
volatile bool GPS_UART_RX_new_sentence_available = false;                         //  This flag indicates to the event loop that a new sentence is ready.
volatile bool GPS_UART_RX_update_timestamp = false;                               //  We set this flag every UTC second to indicate that we need to update the timestamp from the NMEA data.

//  GPS NMEA sentence data extraction structure
volatile char extracted_year[2];
volatile char extracted_month[2];
volatile char extracted_day[2];
volatile char extracted_hour[2];
volatile char extracted_minute[2];
volatile char extracted_second[2];

//  GPS NMEA data storage structure
volatile int UTC_year = -1;
volatile int UTC_month = -1;
volatile int UTC_day = -1;
volatile int UTC_hour = -1;
volatile int UTC_minute = -1;
volatile int UTC_second = -1;
volatile int next_UTC_second = -1;

//  ADC buffer handling structure
volatile uint8_t formatted_timestamp[20];

//  GPS UART TX structure (byte-level)
volatile uint8_t GPS_UART_TX_bytes_FIFO[1024];                                    //  Bytes to be transmitted will be added to this FIFO.
volatile int GPS_UART_TX_bytes_FIFO_head = 0;                                     //  FIFO head pointer.
volatile int GPS_UART_TX_bytes_FIFO_tail = 0;                                     //  FIFO tail pointer.

//  GPS UART TX structure (bit-level)
volatile bool GPS_UART_TX_buffer[8];                                              //  Bits to be transmitted will be stored here.
volatile int GPS_UART_TX_buffer_pointer = 0;                                      //  Array pointer.
volatile bool GPS_UART_TX_busy = false;                                           //  Flag to indicate whether a byte is currently being transmitted, so that nothing is overwritten.
volatile bool GPS_UART_TX_stop_flag = false;                                      //  Flag to indicate whether a stop bit has been transmitted and we are ready to transmit the next byte if there is another one.

//  Timestamp tracking. '-1' is default
volatile int timestamp_year = -1;
volatile int timestamp_month = -1;
volatile int timestamp_day = -1;
volatile int timestamp_hour = -1;
volatile int timestamp_minute = -1;
volatile int timestamp_second = -1;

//  GPS interface pin definitions
const int GPS_PPS = 2;
const int GPS_FIX = 6;
const int GPS_UART_RX = 7;
const int GPS_UART_TX = 8;
const int GPS_LOCK = 19;

//  ESP32 SPI interface pin definitions
const int ESP_SPI_CS = 10;
const int ESP_TX_HSK = 17;
const int ESP_RX_HSK = 18;

//  Status LED pin definitions
const int STATUS_LED_R = 5;
const int STATUS_LED_G = 3;
const int STATUS_LED_B = 4;

//  Audio sampling pin definitions
const int ADC_IN = 14;
const int ADC_SMPL_EN = 16;

//  Diagnostic header pin definitions
const int ADC_SMPL = 21;
const int DMA_TRAN = 22;

//  Hardware interrupt bit masks
unsigned long PIN_7_MASK = 1 << 17;                                                                                     //  Pin 7 connects to bit 17 of GPIO7
unsigned long PIN_6_MASK = 1 << 10;                                                                                     //  Pin 6 connects to bit 10 of GPIO7
unsigned long PIN_2_MASK = 1 << 4;                                                                                      //  Pin 2 connects to bit 4 of GPIO9

//  ADC/DMA object declaration
ADC *adc = new ADC();
DMAChannel adc_dma;
DMAChannel spi_dma;
volatile bool ADC_sampling_active = false;                                                                              //  Set this flag to indicate when we are sampling with the ADC, so we don't restart the QuadTimer during an active capture.
volatile bool ADC_sampling_completed = false;                                                                           //  Set this flag to indicate when we have filled the DMA-capable buffer.

//  SPI object declaration
SPISettings ESP_SPI_Settings;                                                                                           //  We use this variable to store SPI settings.
volatile bool SPI_DMA_completed = false;                                                                                //  Set this flag to indicate when we have completed the SPI DMA transmission.

//  Diagnostic DMA transaction test variables
volatile uint16_t DMA_CITER_at_beginning = 0;
volatile uint16_t DMA_BITER_at_beginning = 0;
volatile uint32_t DMA_DADDR_at_beginning = 0;
volatile uint32_t DMA_SADDR_at_beginning = 0;
volatile uint16_t DMA_CSR_at_beginning = 0;
volatile uint16_t DMA_CITER_at_completion = 0;
volatile uint16_t DMA_BITER_at_completion = 0;
volatile uint32_t DMA_DADDR_at_completion = 0;
volatile uint32_t DMA_SADDR_at_completion = 0;
volatile uint16_t DMA_CSR_at_completion = 0;

void setup() {
  Serial.begin(115200);
  
  //  I/O pin configuration
  pinMode(STATUS_LED_G, OUTPUT);
  pinMode(STATUS_LED_B, OUTPUT);
  pinMode(STATUS_LED_R, OUTPUT);
  pinMode(GPS_UART_RX, INPUT);
  pinMode(GPS_UART_TX, OUTPUT);
  pinMode(ADC_IN, INPUT_DISABLE);
  pinMode(ADC_SMPL_EN, INPUT);
  pinMode(ESP_TX_HSK, OUTPUT);
  pinMode(ESP_RX_HSK, INPUT);
  pinMode(GPS_LOCK, OUTPUT);
  pinMode(ADC_SMPL, OUTPUT);
  pinMode(DMA_TRAN, OUTPUT);

  //  Hardware interrupt declarations
  attachInterrupt(GPS_PPS, GPS_PPS_ISR, RISING);                                                                        //  Attach the GPS PPS interrupt service routine
  attachInterrupt(GPS_FIX, GPS_FIX_ISR, RISING);                                                                        //  Attach the GPS FIX interrupt service routine
  attachInterrupt(GPS_UART_RX, GPS_UART_RX_ISR, FALLING);                                                               //  Attach the GPS UART RX interrupt service routine

  //  GPS UART interface configuration
  digitalWrite(GPS_UART_TX, HIGH);                                                                                      //  Per UART standard, this should be high by default.

  //  SPI interface configuration
  pinMode(ESP_SPI_CS, OUTPUT);
  digitalWrite(ESP_SPI_CS, HIGH);                                                                                       //  Per SPI standard, CS should be high by default.
  SPI.begin();                                                                                                          //  Initialize the SPI controller at the start of the program.
  ESP_SPI_Settings = SPISettings(20000000, LSBFIRST, SPI_MODE0);                                                        //  Configure the SPI interface settings object. It is 20 Mbps, LSB first, and SPI mode 0. We pass this object to every beginTransaction() call.

  //  ADC sampling configuration
  adc->adc0->setAveraging(1);                                                                                           //  No averaging.
  adc->adc0->setResolution(8);                                                                                          //  8-bit amplitude resolution.
  adc->adc0->setConversionSpeed(ADC_CONVERSION_SPEED::HIGH_SPEED);                                                      //  Make sure all conversions happen as quickly as possible.
  adc->adc0->setSamplingSpeed(ADC_SAMPLING_SPEED::VERY_HIGH_SPEED);                                                     //  Also make sure all conversions happen as quickly as possible.
  adc->adc0->startSingleRead(ADC_IN);                                                                                   //  Enable interrupts on the ADC_IN pin.
  adc->adc0->readSingle();
  adc->adc0->enableDMA();                                                                                               //  Enable DMA transfer after the buffer is filled.

  //  ADC_DMA_Setting_1 configuration
  ADC_DMA_setting_1.source((volatile uint16_t &)ADC1_R0);                                                               //  The source of the DMA transfer is the ADC result register.
  ADC_DMA_setting_1.destinationBuffer((volatile uint16_t *)&ADC_buffer[0], 19200 * sizeof(uint16_t));                   //  The destination of the DMA transfer is the first half of ADC_buffer
  ADC_DMA_setting_1.replaceSettingsOnCompletion(ADC_DMA_setting_2);                                                     //  Make sure the DMA controller knows that upon completion of the first transfer to begin the second transfer.
  ADC_DMA_setting_1.TCD->CSR &= ~(DMA_TCD_CSR_INTMAJOR | DMA_TCD_CSR_INTHALF | DMA_TCD_CSR_DREQ);                       //  Make sure we clear the INTMAJOR and INTHALF bits so the ADC does not interrupt during this descriptor; it only switches descriptors after it concludes.

  //  ADC_DMA_Setting_2 configuration
  ADC_DMA_setting_2.source((volatile uint16_t &)ADC1_R0);                                                               //  The source of the DMA transfer is the ADC result register.
  ADC_DMA_setting_2.destinationBuffer((volatile uint16_t *)&ADC_buffer[19200], 19200 * sizeof(uint16_t));               //  The destination of the DMA transfer is the second half of ADC_buffer
  ADC_DMA_setting_2.interruptAtCompletion();                                                                            //  We want to interrupt on completion of this descriptor.             
  ADC_DMA_setting_2.disableOnCompletion();                                                                              //  We also want to disable sampling on completion of this descriptor.
  ADC_DMA_setting_2.TCD->CSR &= ~DMA_TCD_CSR_INTHALF;                                                                   //  Make sure we clear the INTHALF bit so the ADC only interrupts at the end of the descriptor, not at the halfway point.

  //  SPI_DMA_Setting_1 configuration
  SPI_DMA_setting_1.sourceBuffer((const uint8_t *)SPI_buffer, 19210);                                                   //  The source of the DMA transfer is the first 19.2 kB of SPI_buffer
  SPI_DMA_setting_1.destination((volatile uint8_t &)LPSPI4_TDR);                                                        //  The destination of the DMA transfer is the LPSPI4 hardware peripheral
  SPI_DMA_setting_1.replaceSettingsOnCompletion(SPI_DMA_setting_2);                                                     //  Upon completion, begin the second SPI DMA setting.
  SPI_DMA_setting_1.TCD->CSR &= ~(DMA_TCD_CSR_INTMAJOR | DMA_TCD_CSR_INTHALF | DMA_TCD_CSR_DREQ);                       //  Make sure we clear the INTMAJOR and INTHALF bits so we do not interrupt at all on this descriptor; only switch descriptors at its conclusion.

  //  SPI_DMA_Setting_2 configuration
  SPI_DMA_setting_2.sourceBuffer((const uint8_t *)SPI_buffer + 19210, 19210);                                           //  The source of the DMA transfer is the second 15 kB of SPI_buffer
  SPI_DMA_setting_2.destination((volatile uint8_t &)LPSPI4_TDR);                                                        //  The destination of the DMA transfer is the LPSPI4 hardware peripheral
  SPI_DMA_setting_2.interruptAtCompletion();                                                                            //  Since this is the last setting in the sequence, we want to trigger the interrupt at its completion.
  SPI_DMA_setting_2.disableOnCompletion();                                                                              //  We also want to disable SPI_DMA on completion.
  SPI_DMA_setting_2.TCD->CSR &= ~DMA_TCD_CSR_INTHALF;                                                                   //  Make sure we clear the INTHALF bit so we only interrupt on completion of this descriptor, not at the halfway point.

  //  Cache maintenance for all DMA descriptors. Flush all at the beginning to prevent stale memory at any point.
  arm_dcache_flush(&ADC_DMA_setting_1, sizeof(ADC_DMA_setting_1));
  arm_dcache_flush(&ADC_DMA_setting_2, sizeof(ADC_DMA_setting_2));
  arm_dcache_flush(&SPI_DMA_setting_1, sizeof(SPI_DMA_setting_1));
  arm_dcache_flush(&SPI_DMA_setting_2, sizeof(SPI_DMA_setting_2));

  //  DIAGNOSTIC: ADC transfer registers CITER and BITER, to verify we're taking the correct number of samples
  // Serial.print("DMA Setting 1 BITER: ");
  // Serial.println(ADC_DMA_setting_1.TCD->BITER);
  // Serial.print("DMA Setting 1 CITER: ");
  // Serial.println(ADC_DMA_setting_1.TCD->CITER);
  // Serial.print("DMA Setting 2 BITER: ");
  // Serial.println(ADC_DMA_setting_2.TCD->BITER);
  // Serial.print("DMA Setting 2 CITER: ");
  // Serial.println(ADC_DMA_setting_2.TCD->CITER);

  //  MORE DIAGNOSTICS (with the help of ChatGPT)
  // Serial.print("Setting 1 CSR: 0x");
  // Serial.println(ADC_DMA_setting_1.TCD->CSR, HEX);

  // Serial.print("Setting 2 CSR: 0x");
  // Serial.println(ADC_DMA_setting_2.TCD->CSR, HEX);

  // Serial.print("INTMAJOR mask: 0x");
  // Serial.println(DMA_TCD_CSR_INTMAJOR, HEX);

  // Serial.print("ESG mask: 0x");
  // Serial.println(DMA_TCD_CSR_ESG, HEX);

  // Serial.print("DREQ mask: 0x");
  // Serial.println(DMA_TCD_CSR_DREQ, HEX);

  //  We configure the NMEA data coming from the GPS receiver.
  GPS_UART_TX_load("$PMTK314,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*29\r\n");                                            //  Configure GPGGA sentences only
  delay(100);
  GPS_UART_TX_load("$PMTK220,100*2F\r\n");                                                                              //  We want as many of these sentences as we can have (10 per second)

  //  DMA controller configuration
  adc_dma.attachInterrupt(&ADC_DMA_ISR);                                                                                //  Attach the ADC DMA interrupt service routine. This will fire on completion of the second descriptor.
  adc_dma.triggerAtHardwareEvent(DMAMUX_SOURCE_ADC1);                                                                   //  Make sure the DMA controller can see hardware interrupts generated by the ADC peripheral.
  spi_dma.attachInterrupt(&SPI_DMA_ISR);                                                                                //  Attach the SPI DMA interrupt service routine. This will fire on completion of the second descriptor.
  spi_dma.triggerAtHardwareEvent(DMAMUX_SOURCE_LPSPI4_TX);                                                              //  Make sure the DMA controller can see hardware interrupts generated by the SPI peripheral.

  //  DMA initial descriptor setting.
  adc_dma = ADC_DMA_setting_1;                                                                                          //  Pass the first ADC DMA setting object to the ADC DMA object, so that it runs first when we initialize ADC DMA transmission.
  spi_dma = SPI_DMA_setting_1;                                                                                          //  Pass the first SPI DMA setting object to the SPI DMA object, so that it runs first when we initialize SPI DMA transmission.

  //  Initialize the watchdog timer. We will use this to reset the system if we detect a fault with the UTC second not advancing.
  // WDOG1_WMCR = 0;                                                                                                       //  Reset this bit to make sure we avoid an unintended initialization timeout.
  // WDOG1_WCR = (19 << 8) | 27;                                                                                           //  Set the watchdog control register to store the timeout value, and to set bit 4 (resets the system on watchdog timeout), bit 1 (software reset enable), and bit 0 (watchdog timer enable)

  //  Title print.
  Serial.println("2027RCVBoardKF8DIA Teensy 4.0 FW Rev. 1.0.");
}

//  GPS PPS interrupt service routine
void GPS_PPS_ISR() {
  GPS_fix_PPS_counter++;                                                                                                //  Increment this counter every time.
  GPS_lock = true;                                                                                                      //  We must have a GPS lock if this routine is firing, so set this flag.
  digitalWrite(GPS_LOCK, HIGH);                                                                                         //  Turn on the GPS LOCK indicator SMD LED
  GPS_UART_listening = true;                                                                                            //  Since we have a GPS lock if this routine is firing, we also want to make sure we're listening for NMEA data. Set this flag to do that.
  GPS_UART_RX_update_timestamp = true;                                                                                  //  Set this flag to indicate that we need to update the timestamp, since we're in a new second.

  //  If we have a lock, and the ADC_SMPL_EN jumper is installed, begin sampling.
  if (GPS_lock && !digitalRead(ADC_SMPL_EN) && !ADC_sampling_active) {
    digitalWrite(ADC_SMPL, HIGH);                                                                                       //  Toggle the diagnostic pin high.
    ADC_sampling_active = true;                                                                                         //  Set this flag to make sure we don't attempt to begin this process when it's already running.
    adc_dma = ADC_DMA_setting_1;                                                                                        //  Pass the first DMA setting object to the DMA object, so that it runs first when we initialize DMA transmission.
    adc_dma.clearInterrupt();                                                                                           //  Clear any pending DMA completion interrupt.
    adc_dma.clearComplete();                                                                                            //  Clear any pending DMA completion status.

    //  Set up ADC to DMA transfer.
    adc->adc0->startSingleRead(ADC_IN);                                                                                 //  Re-enable interrupts on the ADC_IN pin.
    adc->adc0->readSingle();
    adc->adc0->enableDMA();                                                                                             //  Enable ADC DMA operations from the ADC0 peripheral.
    adc_dma.enable();                                                                                                   //  Enable ADC DMA operations from the DMA controller.

    //  DMA controller diagnostic register captures
    DMA_CITER_at_beginning = adc_dma.TCD->CITER;
    DMA_BITER_at_beginning = adc_dma.TCD->BITER;
    DMA_DADDR_at_beginning = adc_dma.TCD->DADDR;
    DMA_SADDR_at_beginning = adc_dma.TCD->SADDR;
    DMA_CSR_at_beginning = adc_dma.TCD->CSR;

    //  Begin sampling.
    adc->adc0->startQuadTimer(40000);                                                                                   //  This timer is used for timing the audio samples at 40 kHz.
    digitalWrite(ADC_SMPL, LOW);                                                                                        //  Toggle the diagnostic pin low.
  }
}

//  GPS FIX interrupt service routine
void GPS_FIX_ISR() {
  if (GPS_fix_PPS_counter > 0) {
    //  If the GPS FIX pin is not pulsing at 1 Hz, we do have a lock.
    GPS_fix_PPS_counter = 0;
  }
  else {
    //  Otherwise, if it is pulsing at 1 Hz, we do not have a lock.
    GPS_lock = false;                                                                                                   //  Reset this flag.
    digitalWrite(GPS_LOCK, LOW);                                                                                        //  Turn off the GPS LOCK indicator SMD LED.
  }
}

//  GPS UART RX interrupt service routine
void GPS_UART_RX_ISR() {
  if (GPS_UART_listening) {
    GPIO7_IMR &= ~PIN_7_MASK;                                                                                           //  Mask the interrupt bit so we don't interrupt on any data bits
    GPS_UART_RX_buffer_pointer = 0;                                                                                     //  Make sure we're starting on 0.
    bool status = GPS_UART_RX_timer.begin(GPS_UART_RX_sample, 156);                                                     //  Start the timer at 1.5 bits.
    //  If the timer did not start properly...
    if (!status) {
      GPIO7_ISR = PIN_7_MASK;                                                                                           //  Unmask the interrupt bit so that a failed start of the clock does not permenantly disable the interrupt.
      GPIO7_IMR |= PIN_7_MASK;
    }
    //  Otherwise, if it did...
    else {
      GPS_UART_RX_timer.update(104);                                                                                    //  All bits will be clocked in in their centers.
    }
  }
}

//  GPS UART RX bit sampling function
void GPS_UART_RX_sample() {
  //  First check to make sure we have clocked in the entire byte. If we have...
  if (GPS_UART_RX_buffer_pointer == 8) {
    GPS_UART_RX_timer.end();                                                                                            //  End the timer immediately.
    GPS_UART_RX_convert_byte();                                                                                         //  Convert the clocked in array of 8 bits to a byte.
    GPS_UART_RX_new_byte_available = true;                                                                              //  Set this flag to indicate that a new byte is available.
    GPS_UART_RX_buffer_pointer = 0;                                                                                     //  Reset the array pointer for the next byte.
    GPIO7_ISR = PIN_7_MASK;                                                                                             //  Unmask the interrupt bit so that a failed start of the clock does not permenantly disable the interrupt.
    GPIO7_IMR |= PIN_7_MASK;
  }
  else {
    GPS_UART_RX_buffer[GPS_UART_RX_buffer_pointer] = digitalRead(GPS_UART_RX);                                          //  Clock in the bit.
    GPS_UART_RX_buffer_pointer++;                                                                                       //  Increment the pointer.
  }
}

void GPS_UART_RX_convert_byte() {
  int j = 1;                                                                                                            //  Counter to loop through the bits.
  int result = 0;                                                                                                       //  Result value.
  for (int i = 0; i < 8; i++) {
    if (GPS_UART_RX_buffer[i]) {
      result += j;
    }
    j *= 2;
  }
  GPS_UART_RX_last_byte = ((uint8_t) (result));                                                                         //  The last received byte will be stored here.
}

//  Helper function to load configuration sentences into the buffer for transmission to the GPS receiver.
void GPS_UART_TX_load(const std::string msg) {
  for (char c : msg) {
    GPS_UART_TX_bytes_FIFO[GPS_UART_TX_bytes_FIFO_tail] = ((uint8_t) c);                                                //  Load every character in the sentence into the FIFO.
    GPS_UART_TX_bytes_FIFO_tail++;                                                                                      //  Increment the tail pointer.
    GPS_UART_TX_bytes_FIFO_tail %= 1024;                                                                                //  Wrap the tail pointer around to avoid overflow.
  }

  //  Add carriage return
  GPS_UART_TX_bytes_FIFO[GPS_UART_TX_bytes_FIFO_tail] = ((uint8_t) 13);                                                 //  ASCII-encoded carriage return.
  GPS_UART_TX_bytes_FIFO_tail++;                                                                                        //  Increment the tail pointer.
  GPS_UART_TX_bytes_FIFO_tail %= 1024;                                                                                  //  Wrap the tail pointer around to avoid overflow.

  //  Add line feed
  GPS_UART_TX_bytes_FIFO[GPS_UART_TX_bytes_FIFO_tail] = ((uint8_t) 10);                                                 //  ASCII_encoded line feed.
  GPS_UART_TX_bytes_FIFO_tail++;                                                                                        //  Increment the tail pointer.
  GPS_UART_TX_bytes_FIFO_tail %= 1024;                                                                                  //  Wrap the tail pointer around to avoid overflow.
}

//  GPS UART TX timer function
void GPS_UART_TX_bit() {
  if (GPS_UART_TX_stop_flag) {
    GPS_UART_TX_stop_flag = false;                                                                                      //  Reset this stop flag.
    GPS_UART_TX_busy = false;                                                                                           //  Reset this flag to indicate to the main event loop that another byte can be loaded.
  }
  //  Then, check if we've finished the current byte and we need to transmit a stop bit
  else if (GPS_UART_TX_buffer_pointer == 8) {
    digitalWrite(GPS_UART_TX, HIGH);                                                                                    //  Write the stop bit (1).
    GPS_UART_TX_buffer_pointer = 0;                                                                                     //  Reset the pointer.
    GPS_UART_TX_stop_flag = true;                                                                                       //  Set this flag.
  }
  else {
    digitalWrite(GPS_UART_TX, GPS_UART_TX_buffer[GPS_UART_TX_buffer_pointer]);                                          //  Write the data bit.
    GPS_UART_TX_buffer_pointer++;                                                                                       //  Increment the pointer.
  }
}

//  ADC DMA interrupt service routine
void ADC_DMA_ISR() {
  digitalWrite(DMA_TRAN, HIGH);                                                                                         //  Toggle this diagnostic pin high.
  
  //  Update DMA transaction diagnostic variables
  DMA_CITER_at_completion = adc_dma.TCD->CITER;
  DMA_BITER_at_completion = adc_dma.TCD->BITER;
  DMA_DADDR_at_completion = adc_dma.TCD->DADDR;
  DMA_SADDR_at_completion = adc_dma.TCD->SADDR;
  DMA_CSR_at_completion = adc_dma.TCD->CSR;

  adc_dma.clearInterrupt();                                                                                             //  Clear the DMA interrupt, so we only call this routine once at the conclusion of transaction.
  adc_dma.clearComplete();                                                                                              //  Clear the DMA completion status, so we only call this routine once at the conclusion of transaction.
  adc->adc0->stopQuadTimer();                                                                                           //  Stop the quad timer so we are not sampling anymore.
  adc->adc0->disableDMA();                                                                                              //  Disable the ADC DMA operation from the ADC0 peripheral; we re-enable it at the beginning of the next transaction.
  ADC_sampling_active = false;                                                                                          //  Reset this flag to indicate that we're done with ADC sampling.
  ADC_sampling_completed = true;                                                                                        //  Set this flag to indicate that the buffer has been filled and is ready for next steps.
  digitalWrite(DMA_TRAN, LOW);                                                                                          //  Toggle this diagnostic pin low.
}

//  SPI DMA interrupt service routine
void SPI_DMA_ISR() {
  spi_dma.clearInterrupt();                                                                                             //  Clear the DMA interrupt, so we only call this routine once at the conclusion of transaction.
  spi_dma.clearComplete();                                                                                              //  Clear the DMA completion status, so we only call this routine once at the conclusion of transaction.

  SPI_DMA_completed = true;                                                                                             //  Set this flag to indicate that we have successfully completed SPI transaction.
}

//  STATUS LED interrupt service routine
void STATUS_LED_ISR() {
  status_LED_timer.end();                                                                                               //  End the hardware timer.
  SPI_transaction_status_indicator = false;                                                                             //  Reset this flag.
}

//  The Teensyduino library does not include primask operations in its hardware abstraction layer. We use this to store previous interrupt context whenever we need to disable interrupts, such as during some memory transfers.
static inline uint32_t get_primask() {
  uint32_t primask;
  __asm__ volatile ("MRS %0, primask" : "=r" (primask));                                                                //  Extract the interrupt primask using assembly language.
  return primask;
}

//  The Teensyduino library does not include primask operations in its hardware abstraction layer. We use this to restore previous interrupt context after disabling all interrupts.
static inline void set_primask(uint32_t primask) {
  __asm__ volatile ("MSR primask, %0" :: "r" (primask) : "memory");                                                     //  Restore whatever primask was set previously.
}

void loop() {
  //  Background process to light the indicator LED.
  if (GPS_lock && !SPI_transaction_status_indicator) {
    //  STATUS LED WHITE - we are not currently in the process of ADC sampling or SPI transacting, but we are ready to do so because we have a GPS lock.
    digitalWrite(STATUS_LED_R, HIGH);
    digitalWrite(STATUS_LED_G, HIGH);
    digitalWrite(STATUS_LED_B, HIGH);
  }
  else if (!(GPS_lock || SPI_transaction_status_indicator)) {
    //  STATUS LED BLUE - we are not ready to begin ADC sampling because we do not have a GPS lock.
    digitalWrite(STATUS_LED_R, LOW);
    digitalWrite(STATUS_LED_G, LOW);
    digitalWrite(STATUS_LED_B, HIGH);
  }

  //  Background process to transfer newly decoded bytes into the FIFO
  if (GPS_UART_RX_new_byte_available) {
    GPS_UART_RX_bytes_FIFO[GPS_UART_RX_bytes_FIFO_tail] = GPS_UART_RX_last_byte;                                          //  Load the new byte into the FIFO
    GPS_UART_RX_bytes_FIFO_tail++;                                                                                        //  Increment the tail pointer.
    GPS_UART_RX_bytes_FIFO_tail %= 1024;                                                                                  //  Wrap the tail pointer around to make sure we don't overflow.
    GPS_UART_RX_new_byte_available = false;                                                                               //  Reset this flag every time.
  }

  //  Background process to construct NMEA sentences from bytes in the FIFO
  if (GPS_UART_RX_bytes_FIFO_head != GPS_UART_RX_bytes_FIFO_tail) {                                                       //  This condition, if true indicates that there are new bytes in the FIFO
    uint8_t poll_byte = GPS_UART_RX_bytes_FIFO[GPS_UART_RX_bytes_FIFO_head];                                              //  Poll the top byte from the FIFO.
    GPS_UART_RX_bytes_FIFO_head++;                                                                                        //  Increment the head pointer.
    GPS_UART_RX_bytes_FIFO_head %= 1024;                                                                                  //  Wrap the head pointer around to make sure we don't overflow.
    
    //  Check to see if the byte is an ASCII-encoded dollar sign '$'
    if (poll_byte == 36 & GPS_UART_RX_current_sentence_pointer != 0 & GPS_UART_RX_current_sentence_pointer < 100) {
      GPS_UART_RX_current_sentence[GPS_UART_RX_current_sentence_pointer] = 0;                                             //  Null terminate the sentence.
      GPS_UART_RX_current_sentence_pointer++;

      //  To safely transfer memory, we save the interrupt context and then disable all IRQ
      uint32_t primask = get_primask();
      __disable_irq();

      memcpy(GPS_UART_RX_previous_sentence, GPS_UART_RX_current_sentence, GPS_UART_RX_current_sentence_pointer);
      GPS_UART_RX_current_sentence[0] = poll_byte;
      GPS_UART_RX_current_sentence_pointer = 1;
      GPS_UART_RX_new_sentence_available = true;                                                                        //  Set this flag to indicate to the event loop that a new sentence is ready.

      //  Restore the previous interrupt context after memory transfer.
      set_primask(primask);
    }
    else if (GPS_UART_RX_current_sentence_pointer < 100) {
      GPS_UART_RX_current_sentence[GPS_UART_RX_current_sentence_pointer] = poll_byte;                                    //  Otherwise, add the byte to the sentence frame
      GPS_UART_RX_current_sentence_pointer++;                                                                            //  Increment the pointer.
    }
    else {
      GPS_UART_RX_current_sentence_pointer = 0;                                                                          //  If the pointer overflows 100, reset it.
    }
  }

  //  Background process to extract data from complete NMEA sentences
  if (GPS_UART_RX_new_sentence_available & GPS_UART_RX_update_timestamp) {
    //  UTC second extraction - pull both chars and convert to an int
    extracted_second[0] = GPS_UART_RX_previous_sentence[11];
    extracted_second[1] = GPS_UART_RX_previous_sentence[12];
    
    //  Testing UTC second fault detection mechanism
    // if ((10 * (extracted_second[0] - '0') + (extracted_second[1] - '0')) < 50) {
    //   next_UTC_second = 10 * (extracted_second[0] - '0') + (extracted_second[1] - '0');
    // }
    // else {
    //   //  Simulate the issue happening.
    //   next_UTC_second = UTC_second;
    // }

    //  Before proceeding, check to make sure we are actually advancing UTC_second as we should.
    next_UTC_second = 10 * (extracted_second[0] - '0') + (extracted_second[1] - '0');

    //  For testing, trip the fault condition and see what happens
    if (next_UTC_second == 50 && !UTC_second_fault) {
      UTC_second_fault = true;
    }
    
    //  Because if we are not, there is a problem.
    if (next_UTC_second == UTC_second || UTC_second_fault) {
      Serial.println("WARNING: second tick not advancing from GPS receiver. Now advancing manually. ");
      UTC_second_fault = true;                                                                                            //  Set this flag so that the firmware now knows that we need to advance real time manually.
      
      //  Advance time manually
      UTC_second++;
      UTC_second %= 60;
      if (UTC_second == 0) {
        UTC_minute++;
        UTC_minute %= 60;
        if (UTC_minute == 0) {
          UTC_hour++;
          UTC_hour %= 24;
          if (UTC_hour == 0) {
            UTC_day++;
            UTC_day %= 31;
            if (UTC_day == 0) {
              UTC_day = 1;
              UTC_month++;
              if (UTC_month == 0) {
                UTC_month = 1;
                UTC_year++;
              }
            }
          }
        }
      }
    }
    else {
      digitalWrite(ESP_TX_HSK, HIGH);
      UTC_second = next_UTC_second;
    }

    Serial.print("Updated timestamp to ");
    Serial.print(UTC_year);
    Serial.print(UTC_month);
    Serial.print(UTC_day);
    Serial.print(",");
    Serial.print(UTC_hour);
    Serial.print(UTC_minute);
    Serial.print(UTC_second);
    Serial.print(". UTC_second_fault == ");
    Serial.print(UTC_second_fault);
    Serial.print(". UTC_second_fault_counter == ");
    Serial.println(UTC_second_fault_counter);

    //  Attempt manual watchdog software reset if this problem has been active for 5 seconds.
    // if (UTC_second_fault_counter >= 5) {
    //   WDOG1_WCR &= ~(1 << 4);                                                                                             //  Reset bit 1 of the WCR to assert a reset from software.
    // }

    //  UTC minute extraction - pull both chars and convert to an int
    extracted_minute[0] = GPS_UART_RX_previous_sentence[9];
    extracted_minute[1] = GPS_UART_RX_previous_sentence[10];
    UTC_minute = 10 * (extracted_minute[0] - '0') + (extracted_minute[1] - '0');

    //  UTC hour extraction - pull both chars and convert to an int
    extracted_hour[0] = GPS_UART_RX_previous_sentence[7];
    extracted_hour[1] = GPS_UART_RX_previous_sentence[8];
    UTC_hour = 10 * (extracted_hour[0] - '0') + (extracted_hour[1] - '0');

    //  UTC day extraction - pull both chars and convert to an int
    extracted_day[0] = GPS_UART_RX_previous_sentence[57];
    extracted_day[1] = GPS_UART_RX_previous_sentence[58];
    UTC_day = 10 * (extracted_day[0] - '0') + (extracted_day[1] - '0');

    //  UTC month extraction - pull both chars and convert to an int
    extracted_month[0] = GPS_UART_RX_previous_sentence[59];
    extracted_month[1] = GPS_UART_RX_previous_sentence[60];
    UTC_month = 10 * (extracted_month[0] - '0') + (extracted_month[1] - '0');

    //  UTC year extraction - pull both chars, add 2000 and convert to an int
    extracted_year[0] = GPS_UART_RX_previous_sentence[61];
    extracted_year[1] = GPS_UART_RX_previous_sentence[62];
    UTC_year = 2000 + 10 * (extracted_year[0] - '0') + (extracted_year[1] - '0');

    formatted_timestamp[0] = ((uint8_t) '2');
    formatted_timestamp[1] = ((uint8_t) '0');
    formatted_timestamp[2] = extracted_year[0];
    formatted_timestamp[3] = extracted_year[1];
    formatted_timestamp[4] = extracted_month[0];
    formatted_timestamp[5] = extracted_month[1];
    formatted_timestamp[6] = extracted_day[0];
    formatted_timestamp[7] = extracted_day[1];
    formatted_timestamp[8] = ((uint8_t) ',');
    formatted_timestamp[9] = extracted_hour[0];
    formatted_timestamp[10] = extracted_hour[1];
    formatted_timestamp[11] = extracted_minute[0];
    formatted_timestamp[12] = extracted_minute[1];
    formatted_timestamp[13] = extracted_second[0];
    formatted_timestamp[14] = extracted_second[1];
    formatted_timestamp[15] = ((uint8_t) ',');
    formatted_timestamp[16] = ((uint8_t) '0');
    formatted_timestamp[17] = ((uint8_t) '0');
    formatted_timestamp[18] = ((uint8_t) '0');
    formatted_timestamp[19] = ((uint8_t) ',');

    // Serial.print("Updated UTC second: ");
    // Serial.println(UTC_second);

    GPS_UART_RX_new_sentence_available = false;                                                                         //  Reset this flag after processing.
    GPS_UART_RX_update_timestamp = false;                                                                               //  Reset this flag after processing.
  }

  //  Background process to begin configuration sentence transmission
  if ((GPS_UART_TX_bytes_FIFO_head != GPS_UART_TX_bytes_FIFO_tail) && (!GPS_UART_TX_busy)) {                            //  This condition being true indicates that there are bytes that need to be transmitted, AND the GPS UART TX interface is not busy
    uint8_t poll_byte = GPS_UART_TX_bytes_FIFO[GPS_UART_TX_bytes_FIFO_head];                                            //  Poll the top byte from the FIFO
    GPS_UART_TX_bytes_FIFO_head++;                                                                                      //  Increment the head pointer.
    GPS_UART_TX_bytes_FIFO_head %= 1024;                                                                                //  Wrap the head pointer around so that it doesn't overflow.

    GPS_UART_TX_buffer_pointer = 0;                                                                                     //  Reset this pointer to 0.
    GPS_UART_TX_busy = true;                                                                                            //  Set this flag so that we don't overwrite anything mid-transmission.

    for (int i = 0; i < 8; i++) {
      GPS_UART_TX_buffer[i] = (poll_byte >> i) & 1;                                                                     //  Load the TX buffer with the 8 bits corresponding to the polled byte.
    }

    digitalWrite(GPS_UART_TX, LOW);                                                                                     //  Begin with a start bit (0)
    GPS_UART_TX_timer.begin(GPS_UART_TX_bit, 104);                                                                      //  Begin transmitting the byte at 9600 baud
  }

  //  Background process to move data between buffers.
  if (ADC_sampling_completed) {
    ADC_sampling_completed = false;                                                                                     //  Reset this flag as acknowledgement that the ADC sampling has completed.
    arm_dcache_delete((void *)ADC_buffer, sizeof(ADC_buffer));                                                          //  Cache maintenance. We need to clear the ADC buffer cache before the CPU reads it after DMA transfer.

    //  Construct the SPI buffer and begin the SPI transaction at this time, if it is not already busy, and there is not a problem with the UTC second not advancing.
    if (!ESP_SPI_busy && digitalRead(ESP_RX_HSK)) {
      uint32_t test_sum = 0;                                                                                            //  Used to sum all of the ADC samples. Used as a diagnostic test.
      uint8_t max_amplitude = 0;                                                                                       //  Maximum amplitude of the ADC samples. Used as a diagnostic test.
      uint8_t min_amplitude = 255;                                                                                     //  Maximum amplitude of the ADC samples. Used as a diagnostic test.

      for (int i = 0; i < 20; i++) {
        SPI_buffer[i] = formatted_timestamp[i];
      }

      for (int i = 0; i < 38400; i++) {
        SPI_buffer[i + 20] = (uint8_t)ADC_buffer[i];
        test_sum += (uint32_t)SPI_buffer[i + 20];
        if ((uint8_t)SPI_buffer[i + 20] > max_amplitude) {
          max_amplitude = (uint8_t)SPI_buffer[i + 20];
        }
        if ((uint8_t)SPI_buffer[i + 20] < min_amplitude) {
          min_amplitude = (uint8_t)SPI_buffer[i + 20];
        }
      }

      // Serial.println("-----------------");
      // Serial.print("SUM: ");
      // Serial.println(test_sum);
      // Serial.print("MIN: ");
      // Serial.println(min_amplitude);
      // Serial.print("MAX: ");
      // Serial.println(max_amplitude);
      // Serial.println("-----------------");

      arm_dcache_flush_delete((void *)SPI_buffer, sizeof(SPI_buffer));                                                  //  Cache maintenance. We need to clear the SPI buffer cache before the SPI controller reads it.
      SPI.beginTransaction(ESP_SPI_Settings);                                                                           //  Begin the SPI transaction with the previously configured SPI settings.

      //  Configure LPSPI4 for DMA
      LPSPI4_CR &= ~LPSPI_CR_MEN;
      LPSPI4_CFGR1 |= LPSPI_CFGR1_NOSTALL;
      LPSPI4_FCR = 0;
      LPSPI4_DER = LPSPI_DER_TDDE;
      LPSPI4_CR |= LPSPI_CR_MEN;

      digitalWrite(ESP_SPI_CS, LOW);                                                                                    //  Pull the CS pin low to begin SPI transaction.

      spi_dma = SPI_DMA_setting_1;                                                                                      //  Set the first descriptor for SPI DMA operation.
      spi_dma.clearInterrupt();                                                                                         //  Clear any pending SPI DMA interrupt.
      spi_dma.clearComplete();                                                                                          //  Clear any pending SPI DMA completion status.

      SPI_DMA_completed = false;                                                                                        //  Reset this flag so that we do not cut off the SPI transaction prematurely.
      ESP_SPI_busy = true;                                                                                              //  Set this flag to indicate that we are in the process of SPI DMA transaction.
      spi_dma.enable();                                                                                                 //  Enable SPI DMA operations from the DMA controller.
    }
    else {
      //  STATUS LED YELLOW - indicates that the SPI transaction was not completed. Not due to a hardware fault, but due to an issue downstream, either the ESP32 getting hung up or a transaction taking too long.
      digitalWrite(STATUS_LED_R, HIGH);
      digitalWrite(STATUS_LED_G, HIGH);
      digitalWrite(STATUS_LED_B, LOW);
      SPI_transaction_status_indicator = true;                                                                            //  Set this bit to make sure the status LED stays green for 100 ms.
      status_LED_timer.begin(STATUS_LED_ISR, 400000);                                                                     //  Begin this IntervalTimer at 400 ms.
    }
  }

  //  Background process to pull chip select back high after conclusion of the SPI transaction. Check both the SPI_DMA_completed flag and the LPSPI4 MBF (Module Busy Flag) before raising chip select.
  if (SPI_DMA_completed && !(LPSPI4_SR & LPSPI_SR_MBF)) {
    digitalWriteFast(ESP_SPI_CS, HIGH);                                                                                 //  Pull CS high, since we're done with the transaction.
    SPI.endTransaction();                                                                                               //  End the SPI transaction.
    ESP_SPI_busy = false;                                                                                               //  Reset this flag to indicate that we are no longer amid SPI transaction.
    SPI_DMA_completed = false;                                                                                          //  Reset this flag as acknowledgement that the SPI DMA operation has completed.

    //  DMA controller register diagnostic prints
    // Serial.println("------------------------");
    // Serial.println("AT BEGINNING");
    // Serial.print("DMA_CITER: ");
    // Serial.println(DMA_CITER_at_beginning);
    // Serial.print("DMA_BITER: ");
    // Serial.println(DMA_BITER_at_beginning);
    // Serial.print("DMA_DADDR: ");
    // Serial.println(DMA_DADDR_at_beginning);
    // Serial.print("DMA_SADDR: ");
    // Serial.println(DMA_SADDR_at_beginning);
    // Serial.print("DMA_CSR: ");
    // Serial.println(DMA_CSR_at_beginning);
    // Serial.println("AT COMPLETION");
    // Serial.print("DMA_CITER: ");
    // Serial.println(DMA_CITER_at_completion);
    // Serial.print("DMA_BITER: ");
    // Serial.println(DMA_BITER_at_completion);
    // Serial.print("DMA_DADDR: ");
    // Serial.println(DMA_DADDR_at_completion);
    // Serial.print("DMA_SADDR: ");
    // Serial.println(DMA_SADDR_at_completion);
    // Serial.print("DMA_CSR: ");
    // Serial.println(DMA_CSR_at_completion);

    //  STATUS LED GREEN - indicates a successful SPI transaction.
    digitalWrite(STATUS_LED_R, LOW);
    digitalWrite(STATUS_LED_G, HIGH);
    digitalWrite(STATUS_LED_B, LOW);
    SPI_transaction_status_indicator = true;                                                                            //  Set this bit to make sure the status LED stays green for 100 ms.
    status_LED_timer.begin(STATUS_LED_ISR, 400000);                                                                     //  Begin this IntervalTimer at 400 ms.
  }
}
