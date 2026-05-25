#include <Arduino.h>
#include <string.h> // For strtok, strcmp
#include <stdlib.h> // For atoi, strtol

// ================== CÁC THÔNG SỐ TINH CHỈNH ==================
// !!! CHỈNH LẠI ĐÂY !!!
// ĐIỀN ĐÚNG "TỔ HỢP VÀNG" MÀ BRO ĐÃ TÌM RA
#define BIT_PERIOD_CALIBRATED 103 // (VÍ DỤ)
#define SAMPLING_POINT_OFFSET 4   // (VÍ DỤ)
// ==========================================================

// --- Cấu hình chân ---
#define RX_PIN_GY33 18    // (RX từ GY-33) Nối vào CT (Pin 2) của GY-33
#define RX_PIN_CP2102 16  // (RX từ UI) Nối vào TX của CP2102

#define TX_PIN_CP2102 17  // (TX đến UI) Nối vào RX của CP2102
#define TX_PIN_GY33 19    // (TX đến GY-33) Nối vào DR (Pin 3) của GY-33

// --- Các hằng số tự động ---
#define RX_BUFFER_SIZE 128
#define OVERSAMPLE_RATE 5
#define TIMER_INTERVAL (BIT_PERIOD_CALIBRATED / OVERSAMPLE_RATE)

// --- Cấu trúc SoftUART (State Machine) ---
typedef enum { RX_IDLE, RX_START_BIT, RX_DATA_BITS, RX_STOP_BIT } RxState_t;
typedef struct {
  uint8_t rxPin;
  volatile RxState_t rxState;
  volatile uint8_t rxByte;
  volatile int rxBitCounter;
  volatile int rxBitOffset;
  volatile uint8_t rxBuffer[RX_BUFFER_SIZE];
  volatile uint8_t rxHead;
  volatile uint8_t rxTail;
} SoftUART_t;

// --- Định nghĩa 2 Chế độ hoạt động ---
typedef enum {
  MODE_NORMAL,
  MODE_TEST
} SystemMode_t;

// ================== LÕI HỆ THỐNG ==================
#define NUM_RX_CHANNELS 2
volatile SoftUART_t softUART[NUM_RX_CHANNELS]; // [0] = GY33, [1] = CP2102
volatile uint8_t timerTickCounter = 0;
volatile SystemMode_t currentMode = MODE_NORMAL;
hw_timer_t *timer = NULL;

// --- Hàm ngắt Timer ---
void IRAM_ATTR onTimer() {
  for (int i = 0; i < NUM_RX_CHANNELS; i++) {
    int pinState = digitalRead(softUART[i].rxPin);
    switch (softUART[i].rxState) {
      case RX_IDLE:
        if (pinState == LOW) {
          softUART[i].rxBitOffset = (timerTickCounter + SAMPLING_POINT_OFFSET) % OVERSAMPLE_RATE;
          softUART[i].rxState = RX_START_BIT;
        }
        break;
      case RX_START_BIT:
        if (timerTickCounter == softUART[i].rxBitOffset) {
          if (pinState == LOW) {
            softUART[i].rxByte = 0;
            softUART[i].rxBitCounter = 0;
            softUART[i].rxState = RX_DATA_BITS;
          } else {
            softUART[i].rxState = RX_IDLE;
          }
        }
        break;
      case RX_DATA_BITS:
        if (timerTickCounter == softUART[i].rxBitOffset) {
          if (pinState == HIGH) {
            softUART[i].rxByte |= (1 << softUART[i].rxBitCounter);
          }
          softUART[i].rxBitCounter++;
          if (softUART[i].rxBitCounter >= 8) {
            softUART[i].rxState = RX_STOP_BIT;
          }
        }
        break;
      case RX_STOP_BIT:
        if (timerTickCounter == softUART[i].rxBitOffset) {
          if (pinState == HIGH) {
            uint8_t nextHead = (softUART[i].rxHead + 1) % RX_BUFFER_SIZE;
            if (nextHead != softUART[i].rxTail) {
              softUART[i].rxBuffer[softUART[i].rxHead] = softUART[i].rxByte;
              softUART[i].rxHead = nextHead;
            }
          }
          softUART[i].rxState = RX_IDLE;
        }
        break;
    }
  }
  timerTickCounter = (timerTickCounter + 1) % OVERSAMPLE_RATE;
}

// ================== CÁC HÀM GỬI (TX) ==================
void soft_uart_tx_byte(uint8_t data, int txPin) {
  digitalWrite(txPin, LOW);
  delayMicroseconds(BIT_PERIOD_CALIBRATED);
  for (int i = 0; i < 8; i++) {
    digitalWrite(txPin, (data >> i) & 0x01);
    delayMicroseconds(BIT_PERIOD_CALIBRATED);
  }
  digitalWrite(txPin, HIGH);
  delayMicroseconds(BIT_PERIOD_CALIBRATED);
}

void soft_uart_tx_string(const char* str, int txPin) {
  while (*str) {
    soft_uart_tx_byte(*str++, txPin);
  }
}

void soft_uart_tx_hex(uint8_t byte, int txPin) {
  char hex_buffer[3];
  sprintf(hex_buffer, "%02X", byte);
  soft_uart_tx_byte(hex_buffer[0], txPin);
  soft_uart_tx_byte(hex_buffer[1], txPin);
}

// ================== SETUP & LOOP ==================
void init_rx_channel(int channel, int rxPin) {
  pinMode(rxPin, INPUT_PULLUP);
  softUART[channel].rxPin = rxPin;
  softUART[channel].rxState = RX_IDLE;
  softUART[channel].rxHead = 0;
  softUART[channel].rxTail = 0;
}

void setup() {
  pinMode(TX_PIN_CP2102, OUTPUT);
  pinMode(TX_PIN_GY33, OUTPUT);
  digitalWrite(TX_PIN_CP2102, HIGH);
  digitalWrite(TX_PIN_GY33, HIGH);

  init_rx_channel(0, RX_PIN_GY33);
  init_rx_channel(1, RX_PIN_CP2102);

  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, TIMER_INTERVAL, true, 0);
  timerStart(timer);

  soft_uart_tx_string("--- CALIBRATION STEP ---\n", TX_PIN_CP2102);
  soft_uart_tx_string("Place sensor on WHITE object (5s)...\n", TX_PIN_CP2102);
  delay(5000);

  soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Gửi lệnh Cân Bằng Trắng
  soft_uart_tx_byte(0xBB, TX_PIN_GY33);
  soft_uart_tx_byte(0x60, TX_PIN_GY33);
  delay(500);

  soft_uart_tx_string("Calibration done. Enabling default auto-send (RGB)...\n", TX_PIN_CP2102);

  // Gửi lệnh Bật Tự động Gửi RGB (0xA5 81 26) làm mặc định
  soft_uart_tx_byte(0xA5, TX_PIN_GY33);
  soft_uart_tx_byte(0x83, TX_PIN_GY33);
  soft_uart_tx_byte(0x28, TX_PIN_GY33);
  delay(100);

  soft_uart_tx_string("--- NORMAL MODE ---\n", TX_PIN_CP2102);
  soft_uart_tx_string("Listening for GY-33 and UI commands...\n", TX_PIN_CP2102);
}

// --- Các biến đệm cho loop() ---
static uint8_t gy33PacketBuffer[256];
static int gy33PacketIndex = 0;

static char uiCommandBuffer[256];
static int uiCommandIndex = 0;
static bool isInUiPacket = false;

// --- Hàm tính Checksum ---
uint8_t calculate_checksum(uint8_t* buffer, int length) {
  uint8_t sum = 0;
  for (int i = 0; i < length; i++) {
    sum += buffer[i];
  }
  return sum;
}

uint8_t calculate_checksum_string(char* str) {
  uint8_t sum = 0;
  if (str == NULL) return 0;
  int length = strlen(str);
  for (int i = 0; i < length; i++) {
    sum += (uint8_t)str[i];
  }
  return sum;
}

// --- Hàm gửi lệnh LED ---
void send_led_command(int level) {
  if (level < 0 || level > 10) {
    soft_uart_tx_string("ERROR: LED level must be 0-10\n", TX_PIN_CP2102);
    return;
  }
  uint8_t commandByte = 0x60 + (uint8_t)level;
  uint8_t checksum = 0xA5 + commandByte;
  soft_uart_tx_byte(0xA5, TX_PIN_GY33);
  soft_uart_tx_byte(commandByte, TX_PIN_GY33);
  soft_uart_tx_byte(checksum, TX_PIN_GY33);
  soft_uart_tx_string("OK: LED command sent.\n", TX_PIN_CP2102);
}


void loop() {

  // === XỬ LÝ KÊNH 0: GÓI TIN TỪ GY-33 ===
  if (currentMode == MODE_NORMAL && softUART[0].rxHead != softUART[0].rxTail) {
    uint8_t b = softUART[0].rxBuffer[softUART[0].rxTail];
    softUART[0].rxTail = (softUART[0].rxTail + 1) % RX_BUFFER_SIZE;

    if (gy33PacketIndex > 0 && b == 0x5A && gy33PacketBuffer[gy33PacketIndex - 1] == 0x5A) {
      int packetLength = gy33PacketIndex - 1;
      if (packetLength > 0) {
        uint8_t receivedChecksum = gy33PacketBuffer[packetLength - 1];
        uint8_t calculatedChecksum = calculate_checksum(gy33PacketBuffer, packetLength - 1);

        
        if (receivedChecksum == calculatedChecksum) {
          for (int i = 0; i < packetLength; i++) {
            soft_uart_tx_hex(gy33PacketBuffer[i], TX_PIN_CP2102);
            soft_uart_tx_byte(' ', TX_PIN_CP2102);  
          }
          soft_uart_tx_string("\n", TX_PIN_CP2102);
        } else{

        }
      }
      gy33PacketBuffer[0] = 0x5A;
      gy33PacketBuffer[1] = 0x5A;
      gy33PacketIndex = 2;
    } else {
      if (gy33PacketIndex < 256) {
        gy33PacketBuffer[gy33PacketIndex++] = b;
      } else {
        gy33PacketIndex = 0;
      }
    }
  }

  // === XỬ LÝ KÊNH 1: LỆNH TỪ UI ===
  if (softUART[1].rxHead != softUART[1].rxTail) {
    char c = (char)softUART[1].rxBuffer[softUART[1].rxTail];
    softUART[1].rxTail = (softUART[1].rxTail + 1) % RX_BUFFER_SIZE;

    if (c == '&') {
        isInUiPacket = true;
        uiCommandIndex = 0;
        uiCommandBuffer[0] = '\0';
    }
    else if (c == '#' && isInUiPacket == true) {
        isInUiPacket = false;
        uiCommandBuffer[uiCommandIndex] = '\0'; // Đóng chuỗi lệnh nhận được

        soft_uart_tx_string("UI_CMD_RECV: &", TX_PIN_CP2102);
        soft_uart_tx_string(uiCommandBuffer, TX_PIN_CP2102);
        soft_uart_tx_string("#\n", TX_PIN_CP2102);

        // --- TÁCH LỆNH VÀ THAM SỐ BẰNG DẤU '$' ---
        char* commandPart = strtok(uiCommandBuffer, "$");
        char* parameterPart = strtok(NULL, "$"); // Lấy phần sau dấu '$' (nếu có)

        // --- PHÂN LUỒNG LỆNH THEO CHẾ ĐỘ ---
        if (currentMode == MODE_NORMAL) {
            // --- LỆNH CHẾ ĐỘ NORMAL ---
            if (strcmp(commandPart, "START_TEST") == 0) {
                soft_uart_tx_string("Switching to Test Mode...\n", TX_PIN_CP2102);
                soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Tắt GY-33
                soft_uart_tx_byte(0x00, TX_PIN_GY33);
                soft_uart_tx_byte(0xA5, TX_PIN_GY33);
                soft_uart_tx_string("&ACK:TEST_START#\n", TX_PIN_CP2102);
                currentMode = MODE_TEST;
            }
            else if (strcmp(commandPart, "AUTO_OFF") == 0) {
                soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Tắt auto
                soft_uart_tx_byte(0x00, TX_PIN_GY33);
                soft_uart_tx_byte(0xA5, TX_PIN_GY33);
            }
            else if (strcmp(commandPart, "AUTO_ON") == 0) {
                soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Tắt auto
                soft_uart_tx_byte(0x83, TX_PIN_GY33);
                soft_uart_tx_byte(0x28, TX_PIN_GY33);
            }
            else if (strcmp(commandPart, "AUTO_RGB") == 0) {
                soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Bật auto RGB
                soft_uart_tx_byte(0x81, TX_PIN_GY33);
                soft_uart_tx_byte(0x26, TX_PIN_GY33);
            }
            else if (strcmp(commandPart, "AUTO_LUX") == 0) {
                soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Bật auto Lux/Temp
                soft_uart_tx_byte(0x82, TX_PIN_GY33); // Auto=1, LCC=1
                soft_uart_tx_byte(0x27, TX_PIN_GY33); // Checksum
            }
            else if (strcmp(commandPart, "GET_RGB") == 0) {
                soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Query 0x45
                soft_uart_tx_byte(0x54, TX_PIN_GY33);
                soft_uart_tx_byte(0xF9, TX_PIN_GY33);
            }
            else if (strcmp(commandPart, "GET_RAW") == 0) {
                soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Query 0x15
                soft_uart_tx_byte(0x51, TX_PIN_GY33);
                soft_uart_tx_byte(0xF6, TX_PIN_GY33);
            }
            else if (strcmp(commandPart, "GET_LUX") == 0) {
                soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Query 0x25
                soft_uart_tx_byte(0x52, TX_PIN_GY33);
                soft_uart_tx_byte(0xF7, TX_PIN_GY33);
            }
            else if (strcmp(commandPart, "SET_LED") == 0 && parameterPart != NULL) {
                int level = atoi(parameterPart);
                send_led_command(level);
            }
            else if (strcmp(commandPart, "CALIBRATE_WB") == 0) {
                 soft_uart_tx_string("WB Calibrate requested. Place on WHITE (5s)...\n", TX_PIN_CP2102);
                 delay(5000);
                 soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Gửi lệnh WB
                 soft_uart_tx_byte(0xBB, TX_PIN_GY33);
                 soft_uart_tx_byte(0x60, TX_PIN_GY33);
                 soft_uart_tx_string("OK: WB command sent.\n", TX_PIN_CP2102);
            }
             else if (strcmp(commandPart, "PING") == 0) {
                soft_uart_tx_string("&PONG#\n", TX_PIN_CP2102);
            }
            else {
                 soft_uart_tx_string("Unknown command or missing/bad parameter in NORMAL mode.\n", TX_PIN_CP2102);
            }
        }
        else if (currentMode == MODE_TEST) {
            // --- LỆNH CHẾ ĐỘ TEST ---
            if (strcmp(commandPart, "STOP_TEST") == 0) {
                soft_uart_tx_string("Switching to Normal Mode...\n", TX_PIN_CP2102);
                // soft_uart_tx_byte(0xA5, TX_PIN_GY33); // Bật lại GY-33 (RGB default)
                // soft_uart_tx_byte(0x83, TX_PIN_GY33);
                // soft_uart_tx_byte(0x28, TX_PIN_GY33);
                soft_uart_tx_string("&ACK:TEST_STOP#\n", TX_PIN_CP2102);
                currentMode = MODE_NORMAL;
            }
            else if (strcmp(commandPart, "SET_LED") == 0 && parameterPart != NULL) {
                // Lệnh SET_LED cũng chạy được ở mode test
                int level = atoi(parameterPart);
                send_led_command(level);
            }
             else if (strcmp(commandPart, "PING") == 0) {
                soft_uart_tx_string("&PONG#\n", TX_PIN_CP2102);
            }
            else {
                // Giả định là gói test "&DATA;CHECKSUM#"
                // Dùng commandPart làm dataPayload, parameterPart làm checksumPayload
                // Lưu ý: Gói test dùng dấu ';', còn lệnh thường dùng '$'
                char* dataPayload = strtok(commandPart, ";");
                char* checksumPayload = strtok(NULL, ";");

                if (dataPayload != NULL && checksumPayload != NULL) {
                    uint8_t receivedChecksum = (uint8_t)strtol(checksumPayload, NULL, 16);
                    uint8_t calculatedChecksum = calculate_checksum_string(dataPayload);

                    if (calculatedChecksum == receivedChecksum) {
                      soft_uart_tx_string("&ACK:", TX_PIN_CP2102);
                      soft_uart_tx_string(dataPayload, TX_PIN_CP2102);
                      soft_uart_tx_string("#\n", TX_PIN_CP2102);
                    } else {
                      soft_uart_tx_string("&NACK:", TX_PIN_CP2102);
                      soft_uart_tx_string(dataPayload, TX_PIN_CP2102);
                      soft_uart_tx_string("#\n", TX_PIN_CP2102);
                    }
                } else {
                    // Nếu không phải gói test hợp lệ, báo lỗi
                    soft_uart_tx_string("&BAD_TEST_FORMAT#\n", TX_PIN_CP2102);
                }
            }
        }
    }
    else if (isInUiPacket == true) {
        if (uiCommandIndex < 255) {
            uiCommandBuffer[uiCommandIndex++] = c;
        } else {
             isInUiPacket = false;
             uiCommandIndex = 0;
             soft_uart_tx_string("ERROR: UI Command buffer overflow!\n", TX_PIN_CP2102);
        }
    }
    // Các byte rác bị bỏ qua
  }
}