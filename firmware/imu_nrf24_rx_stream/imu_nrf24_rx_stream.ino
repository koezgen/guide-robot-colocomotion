/* Nano ATmega328P receiver; RF24 by TMRh20.
   CE=D10 CSN=D9 MOSI=D11 MISO=D12 SCK=D13. Radio supply: 3.3 V.
   USB serial: 230400 baud, 8N1, LF terminated CSV.
   Transmitter unchanged: IMU01, CH76, 1Mbps, CRC16, AutoACK,
   static 22-byte little-endian payload.

   Lines beginning '#' are metadata/errors; other lines are 11 integers:
   seq,sample_us,rx_us,ax_raw,ay_raw,az_raw,gx_raw,gy_raw,gz_raw,temp_raw,rx_queue_drops
   rx_us is the receiver's software read timestamp, not RF arrival time.
   Both clocks wrap independently; do NOT subtract them for latency.
   rx_queue_drops counts local queue overflow only, not radio losses.
   No orientation is calculated here: preserve raw data for PC fusion.
   Scaling inherited from previous sketch (VERIFY transmitter settings):
   accel_g=raw/16384, gyro_deg_s=raw/131, temp_C=raw/340+36.53.
*/
#include <SPI.h>
#include <RF24.h>
#include <stdio.h>

const uint8_t CE_PIN = 10;
const uint8_t CSN_PIN = 9;
const uint8_t ADDRESS[6] = "IMU01";
RF24 radio(CE_PIN, CSN_PIN, 1000000UL);

struct __attribute__((packed)) ImuPacket {
  uint32_t seq, sample_us;
  int16_t ax, ay, az, temperature, gx, gy, gz;
};
static_assert(sizeof(ImuPacket) == 22, "Unexpected payload size");

struct QueuedPacket { ImuPacket p; uint32_t rx_us; };
const uint8_t QUEUE_SIZE = 16;
QueuedPacket queue[QUEUE_SIZE];
uint8_t head = 0, tail = 0, queued = 0;
uint32_t queueDrops = 0;
char line[112];
uint8_t lineLength = 0, lineOffset = 0;

void halt(const __FlashStringHelper *message) {
  Serial.println(message);
  while (true) delay(1000);
}

void setup() {
  Serial.begin(230400);
  delay(500);
  Serial.println(F("# imu_csv_v1 baud=230400 CE=10 CSN=9"));
  if (!radio.begin()) halt(F("# ERROR radio.begin: check SPI/power"));
  radio.setAddressWidth(5);
  radio.setChannel(76);
  if (!radio.setDataRate(RF24_1MBPS)) halt(F("# ERROR data rate"));
  radio.setPALevel(RF24_PA_LOW);
  radio.setCRCLength(RF24_CRC_16);
  radio.setAutoAck(true);
  radio.disableDynamicPayloads();
  radio.setPayloadSize(sizeof(ImuPacket));
  for (uint8_t pipe = 0; pipe < 6; ++pipe) radio.closeReadingPipe(pipe);
  radio.openReadingPipe(1, ADDRESS);
  if (!radio.isChipConnected() || radio.getChannel() != 76 ||
      radio.getDataRate() != RF24_1MBPS ||
      radio.getCRCLength() != RF24_CRC_16 ||
      radio.getPayloadSize() != sizeof(ImuPacket)) {
    halt(F("# ERROR radio configuration readback"));
  }
  Serial.println(F("# raw counts; timestamps uint32 microseconds, independent clocks"));
  Serial.println(F("# seq,sample_us,rx_us,ax_raw,ay_raw,az_raw,gx_raw,gy_raw,gz_raw,temp_raw,rx_queue_drops"));
  Serial.flush(); // Startup only; never flush/wait in the data loop.
  radio.flush_rx();
  radio.startListening();
}

void loop() {
  // Drain the hardware FIFO first, even if the software queue is full.
  while (radio.available()) {
    ImuPacket p;
    radio.read(&p, sizeof(p));
    const uint32_t rxTime = micros();
    if (queued < QUEUE_SIZE) {
      queue[head].p = p;
      queue[head].rx_us = rxTime;
      head = (head + 1) % QUEUE_SIZE;
      ++queued;
    } else {
      ++queueDrops;
    }
  }

  if (lineOffset == lineLength && queued > 0) {
    const QueuedPacket &item = queue[tail];
    const ImuPacket &p = item.p;
    const int n = snprintf(line, sizeof(line),
      "%lu,%lu,%lu,%d,%d,%d,%d,%d,%d,%d,%lu\n",
      (unsigned long)p.seq, (unsigned long)p.sample_us,
      (unsigned long)item.rx_us,
      (int)p.ax, (int)p.ay, (int)p.az,
      (int)p.gx, (int)p.gy, (int)p.gz, (int)p.temperature,
      (unsigned long)queueDrops);
    tail = (tail + 1) % QUEUE_SIZE;
    --queued;
    lineOffset = 0;
    if (n <= 0 || n >= (int)sizeof(line)) {
      ++queueDrops;
      lineLength = 0;
    } else {
      lineLength = (uint8_t)n;
    }
  }

  // Write only as much as the UART buffer can accept without blocking.
  const int freeBytes = Serial.availableForWrite();
  if (freeBytes > 0 && lineOffset < lineLength) {
    uint8_t count = lineLength - lineOffset;
    if (count > freeBytes) count = (uint8_t)freeBytes;
    lineOffset += Serial.write((const uint8_t *)line + lineOffset, count);
  }
}
