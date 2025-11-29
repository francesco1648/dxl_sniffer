#line 1 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
/*
  dxl_sniffer_prettyprint.ino
  Modified sniffer: keeps raw byte logging, and when a full packet is parsed
  prints human-friendly fields (ID, Instruction/Status, Error meaning, Params)

  Based on your original sniffer. I kept the original sliding-window parser,
  added CRC verification and a clearer decoding for Instruction and Error fields.

  Notes:
  - Status packets (returned from a Dynamixel) always have Instruction == 0x55.
    The Error byte then contains either an Alert bit (0x80) that indicates a
    hardware error (see Control Table "Hardware Error Status"), or an
    "Error Number" (low bits) which maps to processing errors (Result Fail,
    Instruction Error, CRC Error, etc.). This code decodes both cases.
  - Instruction packets (from controller) have the INST field set to one of
    the instruction codes (0x01 = Ping, 0x02 = Read, 0x03 = Write, 0x82 = Sync Read, ...)
  - The parser still prints every raw byte with a timestamp.
*/

#include <Arduino.h>

#ifndef BAUD_DXL
#define BAUD_DXL 2000000UL  // default bus baud (adjust for testing)
#endif

// Parser options
#define PARSE_PACKETS 1   // set to 0 to only print raw bytes

const uint16_t MAX_PACKET = 512;
uint8_t buffer[MAX_PACKET];
uint16_t bufIdx = 0;

// sliding header window
uint8_t hdr[4] = {0,0,0,0};
bool headerFound = false;
uint16_t headerStart = 0;
uint16_t totalPacketLen = 0;

// helper: print byte as 0xHH (uppercase hex)
#line 40 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
void printHexByte(uint8_t b);
#line 46 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
uint16_t update_crc(uint16_t crc_accum, uint8_t data);
#line 69 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
uint16_t calculateCRC(const uint8_t *data_blk_ptr, uint16_t data_blk_size);
#line 78 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
const char * decodeInstruction(uint8_t inst);
#line 99 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
void printErrorMeaning(uint8_t err);
#line 126 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
void printParsedPacket(uint8_t *buf, uint16_t start, uint16_t len);
#line 234 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
void setup();
#line 251 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
void printRawByte(uint8_t b);
#line 259 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
void loop();
#line 40 "C:\\Users\\franc\\Desktop\\isaac\\isaac-repos\\dxl_sniffer\\dxl_sniffer.ino"
void printHexByte(uint8_t b) {
  if (b < 0x10) Serial.print('0');
  Serial.print(b, HEX);
}

// compute CRC16/MCRF4XX (same as Dynamixel 2.0)
uint16_t update_crc(uint16_t crc_accum, uint8_t data) {
  const uint16_t crc_table[256] = {
    0x0000,0x8005,0x800F,0x000A,0x801B,0x001E,0x0014,0x8011,0x8033,0x0036,0x003C,0x8039,0x0028,0x802D,0x8027,0x0022,
    0x8063,0x0066,0x006C,0x8069,0x0078,0x807D,0x8077,0x0072,0x0050,0x8055,0x805F,0x005A,0x804B,0x004E,0x0044,0x8041,
    0x80C3,0x00C6,0x00CC,0x80C9,0x00D8,0x80DD,0x80D7,0x00D2,0x00F0,0x80F5,0x80FF,0x00FA,0x80EB,0x00EE,0x00E4,0x80E1,
    0x00A0,0x80A5,0x80AF,0x00AA,0x80BB,0x00BE,0x00B4,0x80B1,0x8093,0x0096,0x009C,0x8099,0x0088,0x808D,0x8087,0x0082,
    0x8183,0x0186,0x018C,0x8189,0x0198,0x819D,0x8197,0x0192,0x01B0,0x81B5,0x81BF,0x01BA,0x81AB,0x01AE,0x01A4,0x81A1,
    0x01E0,0x81E5,0x81EF,0x01EA,0x81FB,0x01FE,0x01F4,0x81F1,0x81D3,0x01D6,0x01DC,0x81D9,0x01C8,0x81CD,0x81C7,0x01C2,
    0x0140,0x8145,0x814F,0x014A,0x815B,0x015E,0x0154,0x8151,0x8173,0x0176,0x017C,0x8179,0x0168,0x816D,0x8167,0x0162,
    0x8123,0x0126,0x012C,0x8129,0x0138,0x813D,0x8137,0x0132,0x0110,0x8115,0x811F,0x011A,0x810B,0x010E,0x0104,0x8101,
    0x8303,0x0306,0x030C,0x8309,0x0318,0x831D,0x8317,0x0312,0x0330,0x8335,0x833F,0x033A,0x832B,0x032E,0x0324,0x8321,
    0x0360,0x8365,0x836F,0x036A,0x837B,0x037E,0x0374,0x8371,0x8353,0x0356,0x035C,0x8359,0x0348,0x834D,0x8347,0x0342,
    0x03C0,0x83C5,0x83CF,0x03CA,0x83DB,0x03DE,0x03D4,0x83D1,0x83F3,0x03F6,0x03FC,0x83F9,0x03E8,0x83ED,0x83E7,0x03E2,
    0x83A3,0x03A6,0x03AC,0x83A9,0x03B8,0x83BD,0x83B7,0x03B2,0x0390,0x8395,0x839F,0x039A,0x838B,0x038E,0x0384,0x8381,
    0x0280,0x8285,0x828F,0x028A,0x829B,0x029E,0x0294,0x8291,0x82B3,0x02B6,0x02BC,0x82B9,0x02A8,0x82AD,0x82A7,0x02A2,
    0x82E3,0x02E6,0x02EC,0x82E9,0x02F8,0x82FD,0x82F7,0x02F2,0x02D0,0x82D5,0x82DF,0x02DA,0x82CB,0x02CE,0x02C4,0x82C1,
    0x8243,0x0246,0x024C,0x8249,0x0258,0x825D,0x8257,0x0252,0x0270,0x8275,0x827F,0x027A,0x826B,0x026E,0x0264,0x8261,
    0x0220,0x8225,0x822F,0x022A,0x823B,0x023E,0x0234,0x8231,0x8213,0x0216,0x021C,0x8219,0x0208,0x820D,0x8207,0x0202
  };
  uint16_t i = ((crc_accum >> 8) ^ data) & 0xFF;
  return (crc_accum << 8) ^ crc_table[i];
}

uint16_t calculateCRC(const uint8_t *data_blk_ptr, uint16_t data_blk_size) {
  uint16_t crc_accum = 0;
  for (uint16_t j = 0; j < data_blk_size; j++) {
    crc_accum = update_crc(crc_accum, data_blk_ptr[j]);
  }
  return crc_accum;
}

// --- Decoders ---
const char* decodeInstruction(uint8_t inst) {
  switch(inst) {
    case 0x01: return "Ping";
    case 0x02: return "Read";
    case 0x03: return "Write";
    case 0x05: return "Action";
    case 0x06: return "Factory Reset";
    case 0x08: return "Reboot";
    case 0x10: return "Clear";
    case 0x20: return "Control Table Backup";
    case 0x55: return "Status(Return)";
    case 0x82: return "Sync Read";
    case 0x83: return "Sync Write";
    case 0x8A: return "Fast Sync Read";
    case 0x92: return "Bulk Read";
    case 0x93: return "Bulk Write";
    case 0x9A: return "Fast Bulk Read";
    default: return "(unknown)";
  }
}

void printErrorMeaning(uint8_t err) {
  if (err & 0x80) {
    // Alert bit set -> hardware error; recommend reading Hardware Error Status in Control Table
    Serial.println("  Error: ALERT (hardware issue) — check Hardware Error Status (Control Table address depends on model)");
    // we still print the raw value so user can inspect bits
  }
  uint8_t not_alert = err & 0x7F; // lower 7 bits are error number or 0
  if (not_alert == 0) {
    if (!(err & 0x80)) Serial.println("  Error: 0 (no error)");
    return;
  }
  // Error Number mapping from Robotis e-Manual (Protocol 2.0)
  switch(not_alert) {
    case 0x01: Serial.println("  Error Number: 0x01 - Result Fail: Failed to process the instruction packet"); break;
    case 0x02: Serial.println("  Error Number: 0x02 - Instruction Error: Undefined Instruction or Action used without Reg Write"); break;
    case 0x03: Serial.println("  Error Number: 0x03 - CRC Error: CRC mismatch on received packet"); break;
    case 0x04: Serial.println("  Error Number: 0x04 - Data Range Error: Value out of allowed range"); break;
    case 0x05: Serial.println("  Error Number: 0x05 - Data Length Error: Provided data length is incorrect for address"); break;
    case 0x06: Serial.println("  Error Number: 0x06 - Data Limit Error: Value exceeds configured limits"); break;
    case 0x07: Serial.println("  Error Number: 0x07 - Access Error: Read/Write access violation or EEPROM write while torque enabled"); break;
    default:
      // if value doesn't match known Error Numbers, print it as raw and hint that it might be hardware-status bits
      Serial.print("  Error raw (0x"); printHexByte(err); Serial.println(") — not a known Error Number. If Alert bit (0x80) is set, read " );
      Serial.println("  the Hardware Error Status in the Control Table to decode specific hardware bits (input voltage, overheating, overload, ...)");
  }
}

void printParsedPacket(uint8_t *buf, uint16_t start, uint16_t len) {
  unsigned long when = micros();
  Serial.print("== Packet @ ");
  Serial.print(when);
  Serial.print(" us === ");
  Serial.print("Len=");
  Serial.print(len);
  Serial.println();

  uint8_t id = buf[start+4];
  uint16_t lengthField = (uint16_t)buf[start+5] | ((uint16_t)buf[start+6] << 8);
  uint8_t inst = buf[start+7];
  uint8_t err = buf[start+8];
  uint8_t paramLen = (lengthField >= 4) ? (lengthField - 4) : 0;

  // Header info
  Serial.print("  ID: 0x"); printHexByte(id);
  Serial.print("  ("); Serial.print(id); Serial.println(")");
  
  // Instruction name
  const char* instName = decodeInstruction(inst);
  Serial.print("  Instruction byte: 0x"); printHexByte(inst);
  Serial.print(" -> "); Serial.println(instName);

  // Status vs Instruction handling
  if (inst == 0x55) {
    Serial.print("  Status packet. Error byte: 0x"); printHexByte(err); Serial.println();
    printErrorMeaning(err);
  } else {
    Serial.print("  (Instruction packet) Raw first param (if any): 0x");
    printHexByte(err);
    Serial.println();
  }

  // Collect params safely (avoid reading past packet)
  Serial.print("  Params (count="); Serial.print(paramLen); Serial.print("): ");
  for (uint8_t i = 0; i < paramLen; ++i) {
    Serial.print("0x"); printHexByte(buf[start+9+i]);
    if (i+1 < paramLen) Serial.print(" ");
  }
  Serial.println();

  // Try to interpret common instruction parameters
  if (inst == 0x02) { // Read
    // Expected params: StartAddr LSB, StartAddr MSB, Length LSB, Length MSB
    uint16_t startAddr = 0;
    uint16_t readLen = 0;
    if (paramLen >= 1) startAddr = buf[start+9];
    if (paramLen >= 2) startAddr |= ((uint16_t)buf[start+10] << 8);
    if (paramLen >= 3) readLen = buf[start+11];
    if (paramLen >= 4) readLen |= ((uint16_t)buf[start+12] << 8);
    // If only 3 params present, assume MSB of length = 0 (robust)
    Serial.print("    Decoded Read -> StartAddr = 0x"); printHexByte((uint8_t)(startAddr & 0xFF));
    Serial.print((startAddr>>8)? "": ""); // keep formatting
    Serial.print(" ("); Serial.print(startAddr); Serial.print(")");
    Serial.print("   Length = 0x"); 
    if (readLen < 0x10) Serial.print('0');
    Serial.print(readLen, HEX);
    Serial.print(" ("); Serial.print(readLen); Serial.println(")");
  } else if (inst == 0x82 || inst == 0x83 || inst == 0x92 || inst == 0x93) { // Sync/Bulk Read/Write
    // Common layout for Sync Read: [StartAddr LSB][StartAddr MSB][Len LSB][Len MSB][ID1][ID2]...
    if (paramLen >= 2) {
      uint16_t startAddr = (uint16_t)buf[start+9] | ((uint16_t)buf[start+10] << 8);
      uint16_t readLen = 0;
      if (paramLen >= 4) readLen = (uint16_t)buf[start+11] | ((uint16_t)buf[start+12] << 8);
      Serial.print("    Decoded Sync/Bulk -> StartAddr="); Serial.print(startAddr);
      Serial.print("  Length="); Serial.println(readLen);
      // IDs start at offset 9 + 4 (if present)
      uint8_t idsStartIdx = 9 + ((paramLen>=4)?4:2);
      if (idsStartIdx <= 9 + paramLen - 1) {
        Serial.print("    IDs: ");
        for (uint8_t p = idsStartIdx; p < 9 + paramLen; ++p) {
          uint8_t vid = buf[start + p];
          Serial.print("0x"); printHexByte(vid);
          Serial.print(" ("); Serial.print(vid); Serial.print(")");
          if (p < 9 + paramLen - 1) Serial.print(", ");
        }
        Serial.println();
      } else {
        Serial.println("    IDs: none");
      }
    }
  }

  // CRC verification
  uint16_t calc_crc = calculateCRC(&buf[start], (uint16_t)(len - 2));
  uint16_t rx_crc_l = buf[start + len - 2];
  uint16_t rx_crc_h = buf[start + len - 1];
  uint16_t rx_crc = (rx_crc_h << 8) | rx_crc_l;
  Serial.print("  CRC calc=0x"); printHexByte((uint8_t)(calc_crc & 0xFF)); Serial.print(" ");
  printHexByte((uint8_t)(calc_crc >> 8)); Serial.println();
  Serial.print("  CRC rx  =0x"); printHexByte((uint8_t)(rx_crc & 0xFF)); Serial.print(" ");
  printHexByte((uint8_t)(rx_crc >> 8)); Serial.println();
  if (calc_crc != rx_crc) {
    Serial.println("  WARNING: CRC mismatch! Packet may be corrupted or byte-stuffed handling is required.");
  } else {
    Serial.println("  CRC OK");
  }

  // Full hexdump
  Serial.print("HEX: ");
  for (uint16_t i = start; i < start + len; ++i) {
    Serial.print("0x"); printHexByte(buf[i]); Serial.print(" ");
  }
  Serial.println();
  Serial.println("==========");
}

void setup() {
  // USB Serial for logging
  Serial.begin(115200);
  while (!Serial) { delay(1); } // wait for USB Serial

  // Configure Serial1 RX on Pico (match your wiring)
  Serial1.setTX(0); // keep TX pin defined though we won't use it
  Serial1.setRX(1);
  Serial1.begin(BAUD_DXL);

  Serial.println();
  Serial.println("DXL Sniffer started (pretty printer)");
  Serial.print("Listening at baud: ");
  Serial.println(BAUD_DXL);
  Serial.println("Ensure this board is RX-only on the DXL bus (do NOT drive the bus).\n");
}

void printRawByte(uint8_t b) {
  unsigned long t = micros();
  Serial.print(t);
  Serial.print(": 0x");
  printHexByte(b);
  Serial.println();
}

void loop() {
  // If no data, just return quickly
  if (!Serial1.available()) return;

  // Read one byte
  uint8_t b = (uint8_t)Serial1.read();

  // Print raw byte timestamped
  printRawByte(b);

#if PARSE_PACKETS
  // Shift sliding window
  hdr[0]=hdr[1]; hdr[1]=hdr[2]; hdr[2]=hdr[3]; hdr[3]=b;

  // store in buffer
  if (bufIdx < MAX_PACKET) buffer[bufIdx++] = b;
  else {
    // overflow: reset
    bufIdx = 0;
    headerFound = false;
  }

  if (!headerFound) {
    if (hdr[0]==0xFF && hdr[1]==0xFF && hdr[2]==0xFD && hdr[3]==0x00) {
      headerFound = true;
      headerStart = (bufIdx >= 4) ? (bufIdx - 4) : 0;
    }
  } else {
    // we have header somewhere; check if we have ID+LEN (7 bytes total from headerStart)
    if ((bufIdx - headerStart) >= 7) {
      uint16_t lengthField = (uint16_t)buffer[headerStart + 5] | ((uint16_t)buffer[headerStart + 6] << 8);
      totalPacketLen = 7 + lengthField; // bytes from headerStart
      if (totalPacketLen > MAX_PACKET) {
        Serial.println("Parsed packet too large, resetting.");
        bufIdx = 0;
        headerFound = false;
        return;
      }
      // check if we have entire packet
      if ((bufIdx - headerStart) >= totalPacketLen) {
        // we can parse packet now
        printParsedPacket(buffer, headerStart, totalPacketLen);
        // Reset buffer keeping any extra bytes after packet
        uint16_t remaining = bufIdx - (headerStart + totalPacketLen);
        if (remaining > 0) {
          // move remaining bytes to start of buffer
          memmove(buffer, buffer + headerStart + totalPacketLen, remaining);
        }
        bufIdx = remaining;
        headerFound = false;
        // clear hdr sliding window to avoid false positives
        hdr[0]=hdr[1]=hdr[2]=hdr[3]=0;
      }
    }
  }
#endif
}

