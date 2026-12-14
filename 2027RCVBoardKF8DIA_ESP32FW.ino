//  2027RCVBoardKF8DIA_ESP32FW.ino

//  This code is meant to run on the ESP32-S2-Devkit-1M-N4R2 of the 2027RCVBoardKF8DIA Rev. 1.0., built by Aidan Ghylin KF8DIA.

//  This code serves to receive audio data bytes which are captured by the Teensy 4.0., a seperate module on this board, and POST them as 
//  a data payload to a Cloudflare tunnel, at data-collection.kf8dia.com, configured by Aidan Ghylin KF8DIA. The audio data is then stored 
//  on a remote server and processed there.

//  This code requires both a direct WiFi connection and a GPS lock to function properly. It is not able to connect to cellular data. Configure 
//  the WiFi connection parameters based on your local WiFi network, wherever the system is running.

//  REVISION HISTORY
//  Rev #         Date          Author          Description
//  1.0.          2026-12-11    KF8DIA          Initial code working.
//  1.10.         2026-12-12    KF8DIA          Cleaned up formatting and updated documentation.

#include <dummy.h>
#include <Arduino.h>
#include <ESP32DMASPISlave.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include "esp_eap_client.h"
#include <esp_http_client.h>
#include "esp_crt_bundle.h"
#include <esp_timer.h>
#include <lwip/netdb.h>
#include "esp_heap_caps.h"

//  GPS interface pin definitions
const int GPS_PPS = 1;
const int GPS_FIX = 2;

//  Teensy interface pin definitions
const int TNSY_SPI_CS = 34;
const int TNSY_TX_HSK = 5;
const int TNSY_RX_HSK = 4;

//  SPI interface pin definitions
const int TNSY_SPI_MOSI = 35;
const int TNSY_SPI_SCLK = 36;
const int TNSY_SPI_MISO = 37;

//  Status LED pin definitions
const int STATUS_LED_R = 17;
const int STATUS_LED_G = 15;
const int STATUS_LED_B = 16;

//  Diagnostic header pin definitions
const int SPI_RX = 18;
const int HTTP_POST = 19;

//  HTTP client parameter definitions
const char* WiFi_SSID = "CaseRegistered";                                                                     //  The network SSID we will use to connect to WiFi.

//  Program counters
volatile int GPS_fix_PPS_counter = 0;

//  Interval timer declarations
hw_timer_t *successful_HTTP_indicator_timer;                                                                  //  Used to time Status LED indication of a successful/unsuccessful HTTP transaction.

//  Program flags
volatile bool GPS_lock = false;                                                                               //  Indicates whether we have a GPS lock.
volatile bool TNSY_SPI_active = false;                                                                        //  Indicates whether the SPI slave is operating.
volatile bool HTTP_post_ready = false;                                                                        //  Indicates whether data has been received over the SPI interface and is ready to be transacted over HTTP.
volatile bool HTTP_post_active = false;                                                                       //  Indicates whether the device is actively transmitting over the internet to the remote server.
volatile bool successful_SPI_indicator = false;                                                               //  Indicates a successful SPI transaction. Used to time a green flash on the LED for 200 ms.
volatile bool successful_HTTP_indicator = false;                                                              //  Indicates a the success/unsuccess of an HTTP transaction. Used to the time the LED flash for 200 ms.
volatile bool WiFi_connected = false;                                                                         //  Indicates whether the device has an internet connection.
volatile bool attempt_WiFi_connection = true;                                                                 //  Use this flag to indicate when we can attempt to connect to WiFi.
volatile int LED_status = 1;                                                                                  //  Used to control the status LED color

//  HTTP connection testing diagnostics
volatile int64_t t_connected = 0;                                                                             //  The time (in microseconds) at which we successfully open the connection to the remote server. Used for diagnostic purposes.
volatile int64_t t_headers_sent = 0;                                                                          //  The time (in microseconds) at which we finish sending request headers over HTTP. Used for diagnostic purposes.
volatile int64_t t_disconnected = 0;                                                                          //  The time (in microseconds) at which we successfully close the connection to the remote server. Used for diagnostic purposes.

//  LED status dictionary
//  1 - red
//  2 - white
//  3 - blue
//  4 - yellow
//  5 - green

//  SPI slave object declaration
ESP32DMASPI::Slave TNSY_SPI_SLAVE;                                                                            //  SPI slave object, used for receiving audio data from the ESP32.
void IRAM_ATTR TNSY_SPI_SLAVE_complete(spi_slave_transaction_t *trans);                                       //  Forward declare the callback function for completion of the SPI operation.

//  SPI RX buffer declaration
uint8_t *TNSY_SPI_RX_buffer;                                                                                  //  Declare the SPI RX buffer as a pointer, so we can initialize it as DMA capable.

//  Hardware interrupt service routine declarations.
void IRAM_ATTR GPS_PPS_ISR();                                                                                 //  Forward declare the GPS PPS interrupt service routine.
void IRAM_ATTR GPS_FIX_ISR();                                                                                 //  Forward declare the GPS FIX interrupt service routine.

//  Declare the HTTP Client object globally. We will use this object for all HTTP requests.
esp_http_client_handle_t BACKEND_CLIENT;                                                                      //  Backend HTTP client object we use for all POST operations.
esp_http_client_config_t CONFIGURATION = {};                                                                  //  Configuration object we pass to the backend client constructor.

//  Diagnostic test variables
volatile size_t actual_bits = 0;

void setup() {
  //  Serial monitor configuration
  Serial.begin(115200);

  //  I/O pin configuration
  pinMode(TNSY_SPI_CS, INPUT);
  pinMode(TNSY_TX_HSK, OUTPUT);
  pinMode(TNSY_RX_HSK, INPUT);
  pinMode(STATUS_LED_R, OUTPUT);
  pinMode(STATUS_LED_G, OUTPUT);
  pinMode(STATUS_LED_B, OUTPUT);
  pinMode(SPI_RX, OUTPUT);
  pinMode(HTTP_POST, OUTPUT);

  //  WiFi setup
  WiFi.disconnect(true);                                                                                      //  Turn off WiFi at the beginning of the program. We will re-enable it shortly.
  delay(1000);
  WiFi.persistent(false);                                                                                     //  Prevents NVS flash corrupting
  WiFi.mode(WIFI_STA);
  delay(1000);

  //  We attempt to connect to WiFi at the beginning of the program. We block the remainder of the program until we have a connection.
  //  If we do not achieve a connection within 30 seconds, we pass.

  WiFi.begin(WiFi_SSID);                                                                                      //  Attempt to connect to the specified SSID.
  Serial.print("Attempting WiFi connection");

  //  Set the status LED to red, indicating no WiFi connection, until we have a WiFi connection.
  LED_status = 1;
  digitalWrite(STATUS_LED_R, HIGH);
  digitalWrite(STATUS_LED_G, LOW);
  digitalWrite(STATUS_LED_B, LOW);

  //  Wait to run any more code until we have a WiFi connection. This board can't do anything useful without it.
  unsigned long connection_start = millis();                                                                  //  Grab the timestamp (in milliseconds) where we attempt to connection to WiFi. 
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    if (millis() - connection_start < 30000) {
      Serial.print(".");                                                                                      //  Print dots to the serial monitor for the first 30 seconds.
    }
  }
  Serial.println();
  
  //  We shouldn't be here until we have a WiFi connection. Make sure we do, and set the LED to white, indicating an IDLE state.
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Successfully connected to WiFi.");
    Serial.print("Status: ");
    Serial.println(WiFi.status());
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
    LED_status = 2;
  }
  //  This code shouldn't run, but just in case.
  else {
    Serial.println("Failed to connect to WiFi.");
  }

  //  Attach hardware interrupts
  attachInterrupt(GPS_PPS, GPS_PPS_ISR, RISING);                                                              //  Attach GPS PPS interrupt service routine
  attachInterrupt(GPS_FIX, GPS_FIX_ISR, RISING);                                                              //  Attach GPS FIX interrupt service routine

  //  SPI Slave DMA configuration
  TNSY_SPI_RX_buffer = TNSY_SPI_SLAVE.allocDMABuffer(38420);                                                  //  Make sure we initialize the buffer as DMA capable (32-bit aligned)
  TNSY_SPI_SLAVE.setDataMode(SPI_MODE0);                                                                      //  Configure the SPI slave for mode 0. That means SCLK is idle low, and we sample on the rising edge of SCLK.
  TNSY_SPI_SLAVE.setMaxTransferSize(38420);                                                                   //  Configure the maximum transfer size as 38420 bytes.
  TNSY_SPI_SLAVE.setQueueSize(1);                                                                             //  Set the number of SPI transactions that can be queued internally as 1.
  TNSY_SPI_SLAVE.setPostTransCb(TNSY_SPI_SLAVE_complete);                                                     //  Attach the SPI transaction callback function.
  TNSY_SPI_SLAVE.setSlaveFlags(SPI_SLAVE_BIT_LSBFIRST);                                                       //  Configure SPI reception for LSB first. This needs to match whatever the Teensy is doing.

  TNSY_SPI_SLAVE.begin(FSPI, TNSY_SPI_SCLK, TNSY_SPI_MISO, TNSY_SPI_MOSI, TNSY_SPI_CS);                       //  Initialize the SPI slave on the FSPI pins.

  //  For HTTP transaction indicator timing:
  successful_HTTP_indicator_timer = timerBegin(1000000);                                                      //  1 MHz timer used to time HTTP transaction LED flashes
  timerAttachInterrupt(successful_HTTP_indicator_timer, &successful_HTTP_indicator_timer_ISR);                //  Attach the ISR to the timer

  //  Open persistent TCP connection.
  CONFIGURATION.url = "http://test-data-collection.kf8dia.com";                                               //  Specify the target URL. It is the Cloudflare tunnel I have configured to run to my desktop.
  CONFIGURATION.crt_bundle_attach = NULL;                                                                     //  Data transmission between this device and the Cloudflare endpoint is unencrypted. Make sure we specify no certificate, since it would eat a significant portion of the free heap and cause problems.
  CONFIGURATION.timeout_ms = 15000;                                                                           //  15 second timeout for HTTP transactions that hang.
  
  // print_heap_status("before HTTP initialization");
  BACKEND_CLIENT = esp_http_client_init(&CONFIGURATION);                                                      //  Initialize the ESP HTTP client handle with the configuration parameters described above.
  // print_heap_status("after HTTP initialization");

  esp_http_client_set_method(BACKEND_CLIENT, HTTP_METHOD_POST);                                               //  Specify that we are sending a POST request.
  esp_http_client_set_header(BACKEND_CLIENT, "Content-Type", "application/octet-stream");                     //  Content-type header (application/octet-stream)
  esp_http_client_set_header(BACKEND_CLIENT, "Authorization", "Bearer RPBwwPqGMTmTgBNAnJHwmRtjRvp7NmHD");     //  Authorization header (Bearer token)
  esp_http_client_set_header(BACKEND_CLIENT, "Connection", "keep-alive");                                     //  Use the keep-alive header so that we don't need to repeat the TLS handshake every second

  //  Pull the Teensy handshake line low to begin.
  digitalWrite(TNSY_TX_HSK, LOW);

  //  Title prints, including the board's MAC address
  Serial.println("2027RCVBoardKF8DIA ESP32-S2 Firmware Rev 1.0.");
  Serial.println("Board serial #: 000");
  Serial.print("Board MAC address: ");
  Serial.println(WiFi.macAddress());
}

//  GPS PPS interrupt service routine definition.
void IRAM_ATTR GPS_PPS_ISR() {
  GPS_fix_PPS_counter++;                                                                                      //  Increment this counter every time.
  GPS_lock = true;                                                                                            //  Set this flag, since if the GPS PPS is pulsing, we must have a lock.
}

//  GPS fix interrupt service routine definition.
void IRAM_ATTR GPS_FIX_ISR() {
  //  Check to see if we still have a lock.
  if (GPS_fix_PPS_counter > 0) {
    GPS_fix_PPS_counter = 0;                                                                                  //  If the pin is not pulsing at 1 Hz, we do have a lock. Reset the counter.
  }
  else {
    LED_status = 3;
    //  STATUS LED BLUE - no GPS fix
    digitalWrite(STATUS_LED_R, LOW);
    digitalWrite(STATUS_LED_G, LOW);
    digitalWrite(STATUS_LED_B, HIGH);
    GPS_lock = false;                                                                                         //  If it is pulsing at 1 Hz, we do not have lock. Reset this flag.
  }
}

//  Helper function to execute the HTTP_POST requests
void EXECUTE_HTTP_POST() {
  digitalWrite(HTTP_POST, HIGH);                                                                              //  Toggle the diagnostic pin high.
  
  //  If the backend client has not been initialized, or has been reset, reinitialize and configure it
  if (BACKEND_CLIENT == NULL) {
    //  Repeat the same configuration parameters from the top of the program.
    CONFIGURATION.url = "http://data-collection.kf8dia.com";                                                  //  Specify the target URL. It is the Cloudflare tunnel I have configured to run to my desktop.
    CONFIGURATION.crt_bundle_attach = NULL;                                                                   //  Data transmission between this device and the Cloudflare endpoint is unencrypted. Make sure we specify no certificate, since it would eat a significant portion of the free heap and cause problems.
    CONFIGURATION.timeout_ms = 15000;                                                                         //  15 second timeout for HTTP transactions that hang.

    // print_heap_status("before HTTP initialization");
    BACKEND_CLIENT = esp_http_client_init(&CONFIGURATION);                                                    //  Initialize the ESP HTTP client handle.
    // print_heap_status("after HTTP initialization");
    
    esp_http_client_set_method(BACKEND_CLIENT, HTTP_METHOD_POST);                                             //  Specify that we are sending a POST request.
    esp_http_client_set_header(BACKEND_CLIENT, "Content-Type", "application/octet-stream");                   //  Content-type header (application/octet-stream)
    esp_http_client_set_header(BACKEND_CLIENT, "Authorization", "Bearer RPBwwPqGMTmTgBNAnJHwmRtjRvp7NmHD");   //  Authorization header (Bearer token)
    esp_http_client_set_header(BACKEND_CLIENT, "Connection", "keep-alive");                                   //  Use the keep-alive header so that we don't need to repeat the TLS handshake every second
  }

  esp_http_client_set_post_field(BACKEND_CLIENT, (const char *)TNSY_SPI_RX_buffer, 38420);                    //  Set the post field to the SPI buffer.

  // print_heap_status("before transaction");
  esp_err_t STATUS = esp_http_client_perform(BACKEND_CLIENT);                                                 //  Perform the transaction. This API call will return ESP_OK if it executes successfully. This is used to determine if a hardware issue occurred during transaction.
  // print_heap_status("after transaction");

  //  Check to see if the ESP32 executed the request without hardware problems.
  if (STATUS == ESP_OK) {
    //  Extract the HTTP response code. We print this and use it to determine how we light the indicator LED.
    int HTTP_STATUS_CODE = esp_http_client_get_status_code(BACKEND_CLIENT);                                   //  Extract the HTTP response code.
    // Serial.print("HTTP response: ");
    // Serial.println(HTTP_STATUS_CODE);

    int HTTP_STATUS_CATEGORY = (HTTP_STATUS_CODE - (HTTP_STATUS_CODE % 100)) / 100;                           //  Extract the hundreds digit of the HTTP response code.

    //  We use a hardware timer to time a 400 ms flash of the status LED.
    if (successful_HTTP_indicator_timer != NULL) {
      timerWrite(successful_HTTP_indicator_timer, 0);                                                         //  Reset the timer to 0.
      timerAlarm(successful_HTTP_indicator_timer, 400000, false, 0);                                          //  Set the trigger alarm at 400 milliseconds (400000 microseconds)
    }

    //  A 200 HTTP status code indicates a successful HTTP transaction. Flash the LED green to indicate this.
    if (HTTP_STATUS_CATEGORY == 2) {
      //  STATUS LED GREEN
      LED_status = 5;
      digitalWrite(STATUS_LED_R, LOW);
      digitalWrite(STATUS_LED_G, HIGH);
      digitalWrite(STATUS_LED_B, LOW);
    }
    //  A 300-500 HTTP status code indicates an unsuccessful HTTP transaction. Flash the LED yellow to indicate this (not red, since that means a hardware fault)
    else if (HTTP_STATUS_CATEGORY >= 3 && HTTP_STATUS_CATEGORY <= 5) {
      //  STATUS LED YELLOW
      LED_status = 4;
      digitalWrite(STATUS_LED_R, HIGH);
      digitalWrite(STATUS_LED_G, HIGH);
      digitalWrite(STATUS_LED_B, LOW);
    }
  }
  //  This block will run if the ESP32 ran into a hardware issue executing the request. Set the status LED to red in this case (and don't flash it, since it means there is an issue that demands operator intervention)
  else {
    //  STATUS LED RED
    // Serial.println("Transaction unsuccessful.");
    LED_status = 1;
    digitalWrite(STATUS_LED_R, HIGH);
    digitalWrite(STATUS_LED_G, LOW);
    digitalWrite(STATUS_LED_B, LOW);

    //  Close the client and restart a new connection if this happens.
    
    // print_heap_status("before close and cleanup");
    esp_http_client_close(BACKEND_CLIENT);
    esp_http_client_cleanup(BACKEND_CLIENT);
    // print_heap_status("after close and cleanup");

    BACKEND_CLIENT = NULL;                                                                                    //  Set the backend client object to point to null. We use this to indicate whether we need to reinitialize the connection.
  }

  digitalWrite(HTTP_POST, LOW);
}

//  ISR to reset the indicator LED when we flash it.
void ARDUINO_ISR_ATTR successful_HTTP_indicator_timer_ISR() {
  successful_HTTP_indicator = false;                                                                          //  Reset this flag.
  //  STATUS LED WHITE - machine currently IDLE but ready to receive data through the SPI interface

  LED_status = 2;
  digitalWrite(STATUS_LED_R, HIGH);
  digitalWrite(STATUS_LED_G, HIGH);
  digitalWrite(STATUS_LED_B, HIGH);
}

//  TNSY SPI Slave transaction callback routine
void IRAM_ATTR TNSY_SPI_SLAVE_complete(spi_slave_transaction_t *trans) {
  actual_bits = trans->trans_len;
  // successful_SPI_indicator = true;                                                                         //  Set this flag to indicate a successful SPI transaction. This will be used to time a 200 ms green flash for the status LED.
}

//  Diagnostic helper function to check various heap parameters during parts of the data transmission. We want to see if this is causing issues with large data payloads.
void print_heap_status(const char *LOCATION) {
  size_t FREE_INTERNAL = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);                      //  Total free heap space at this time
  size_t LARGEST_INTERNAL = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);          //  Largest contiguous heap allocation at this time
  size_t MINIMUM_FREE_INTERNAL = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);      //  Minimum free heap space at this time
  size_t FREE_8BIT = heap_caps_get_free_size(MALLOC_CAP_8BIT);                                                //  Free 8-bit heap space at this time
  size_t LARGEST_8BIT = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);                                    //  Largest free 8-bit block at this time

  Serial.println("--------------------------------------------------");
  Serial.print("HEAP STATUS AT: ");
  Serial.println(LOCATION);
  Serial.print("FREE_INTERNAL == ");
  Serial.println((unsigned) FREE_INTERNAL);
  Serial.print("LARGEST_INTERNAL == ");
  Serial.println((unsigned) LARGEST_INTERNAL);
  Serial.print("MINIMUM_FREE_INTERNAL == ");
  Serial.println((unsigned) MINIMUM_FREE_INTERNAL);
  Serial.print("FREE_8BIT == ");
  Serial.println((unsigned) FREE_8BIT);
  Serial.print("LARGEST_8BIT == ");
  Serial.println((unsigned) LARGEST_8BIT);
  Serial.println("--------------------------------------------------");
}

void loop() {
  // Serial.println("------------------------");
  // Serial.print("GPS_lock == ");
  // Serial.println(GPS_lock);
  // Serial.print("HTTP_post_active == ");
  // Serial.println(HTTP_post_active);
  // Serial.print("HTTP_post_ready == ");
  // Serial.println(HTTP_post_ready);
  // Serial.print("TNSY_SPI_active == ");
  // Serial.println(TNSY_SPI_active);
  // Serial.println("------------------------");
  //  Background process to queue the SPI slave
  if (GPS_lock && (WiFi.status() == WL_CONNECTED) && !HTTP_post_active && !HTTP_post_ready && !TNSY_SPI_active) {
    TNSY_SPI_active = true;                                                                                   //  We set this flag to indicate that we are either sampling the SPI data or waiting to sample it.
    TNSY_SPI_SLAVE.queue(NULL, TNSY_SPI_RX_buffer, 38420);                                                    //  Queue the SPI transaction.
    TNSY_SPI_SLAVE.trigger();                                                                                 //  Trigger the SPI slave so that it is listening and will start clocking in data as soon as it comes from the Teensy.
    digitalWrite(TNSY_TX_HSK, HIGH);                                                                          //  Assert the hardware signal to the Teensy that we are ready to receive over the SPI interface.
  }

  //  Background process to begin data transaction over HTTP
  // Serial.println(digitalRead(TNSY_RX_HSK));
  if (HTTP_post_ready && digitalRead(TNSY_RX_HSK)) {
    digitalWrite(SPI_RX, HIGH);                                                                               //  Toggle the diagnostic pin high.
    HTTP_post_ready = false;                                                                                  //  We reset this flag at the beginning of the HTTP transaction.
    HTTP_post_active = true;                                                                                  //  We set this flag at the beginning of the HTTP transaction and keep it set until we're done.

    //  Execute the HTTP_POST request
    EXECUTE_HTTP_POST();

    //  Diagnostic testing of the data transmission
    uint32_t packet_sum = 0;                                                                                  //  Used to sum the contents of the buffer
    uint8_t min_amplitude = 255;                                                                              //  Minimum value in the buffer
    uint8_t max_amplitude = 0;                                                                                //  Maximum value in the buffer

    for (int i = 0; i < 38400; i++) {
      packet_sum += (uint32_t)TNSY_SPI_RX_buffer[i + 20];
      if (TNSY_SPI_RX_buffer[i + 20] < min_amplitude) {
        min_amplitude = TNSY_SPI_RX_buffer[i + 20];
      }
      if (TNSY_SPI_RX_buffer[i + 20] > max_amplitude) {
        max_amplitude = TNSY_SPI_RX_buffer[i + 20];
      }
    }

    // Serial.println("----------------------");
    // Serial.print("SUM: ");
    // Serial.println(packet_sum);
    // Serial.print("MIN: ");
    // Serial.println(min_amplitude);
    // Serial.print("MAX: ");
    // Serial.println(max_amplitude);
    // Serial.println("----------------------");

    HTTP_post_active = false;                                                                                 //  We reset this flag when we're done with the HTTP post request.
    digitalWrite(SPI_RX, LOW);                                                                                //  Toggle the diagnostic pin low.
  }

  //  Background process to light the status LED
  if (LED_status == 1) {
    //  STATUS LED RED
    digitalWrite(STATUS_LED_R, HIGH);
    digitalWrite(STATUS_LED_G, LOW);
    digitalWrite(STATUS_LED_B, LOW);
  }
  else if (LED_status == 2) {
    //  STATUS LED WHITE
    digitalWrite(STATUS_LED_R, HIGH);
    digitalWrite(STATUS_LED_G, HIGH);
    digitalWrite(STATUS_LED_B, HIGH);
  }
  else if (LED_status == 3) {
    //  STATUS LED BLUE
    digitalWrite(STATUS_LED_R, LOW);
    digitalWrite(STATUS_LED_G, LOW);
    digitalWrite(STATUS_LED_B, HIGH);
  }
  else if (LED_status == 4) {
    //  STATUS LED YELLOW
    digitalWrite(STATUS_LED_R, HIGH);
    digitalWrite(STATUS_LED_G, HIGH);
    digitalWrite(STATUS_LED_B, LOW);
  }
  else if (LED_status == 5) {
    //  STATUS LED GREEN
    digitalWrite(STATUS_LED_R, LOW);
    digitalWrite(STATUS_LED_G, HIGH);
    digitalWrite(STATUS_LED_B, LOW);
  }
  else {
    //  STATUS LED BLACK
    digitalWrite(STATUS_LED_R, LOW);
    digitalWrite(STATUS_LED_G, LOW);
    digitalWrite(STATUS_LED_B, LOW);
  }

  //  Background process to clear completed SPI transactions.
  if (TNSY_SPI_active && TNSY_SPI_SLAVE.hasTransactionsCompletedAndAllResultsReady(1)) {
      digitalWrite(TNSY_TX_HSK, LOW);                                                                         //  Reset this bit when we have clocked in all data bits. This tells the Teensy that we are not ready for more data.
      size_t received_bytes = TNSY_SPI_SLAVE.numBytesReceived();                                              //  Verify the number of bytes we have clocked in. Should be 38420 every time.
      esp_err_t spi_error = TNSY_SPI_SLAVE.error();                                                           //  This returns an ESP_OK object if the transaction executed properly.
      
      Serial.print("Completed SPI transaction. Received bytes: ");
      Serial.print(received_bytes);
      Serial.print(", received bits: ");
      Serial.println(actual_bits);

      //  If there was an error, print it to the Serial monitor for diagnostic purposes.
      if (spi_error != ESP_OK) {
          Serial.print("SPI transaction error:");
          Serial.println(spi_error);
      }

      TNSY_SPI_active = false;                                                                                //  We reset this flag to indicate we have finished clocking in all data bits.

      //  We set the HTTP_post_ready flag if we have verified that we have:
      //  (1) Clocked in 38420 bytes.
      //  (2) Had no other errors with the SPI transaction.
      if (spi_error == ESP_OK && received_bytes == 38420) {
          HTTP_post_ready = true;
      }
  }

  //  Background process to try to connect to WiFi, if we do not have a connection.
  if (WiFi.status() != WL_CONNECTED) {
    //  Rerun WiFi setup
    WiFi.disconnect(true);
    delay(1000);
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    delay(1000);

    //  Restart WiFi, and block the rest of the program until we have a WiFi connection
    WiFi.begin(WiFi_SSID);
    Serial.print("Attempting WiFi connection");

    unsigned long connection_start = millis();                                                                  //  Grab the timestamp (in milliseconds) where we attempt to connection to WiFi. 
    while (WiFi.status() != WL_CONNECTED) {
      delay(500);
      if (millis() - connection_start < 30000) {
        Serial.print(".");                                                                                      //  Print dots to the serial monitor for the first 30 seconds.
      }
    }
    Serial.println();
    Serial.println("Successfully connected to WiFi.");
    Serial.print("Status: ");
    Serial.println(WiFi.status());
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
    LED_status = 2;
  }
}
