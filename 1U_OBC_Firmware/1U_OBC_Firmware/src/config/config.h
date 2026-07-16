#define LORA_CS_PIN     9
#define LORA_RESET_PIN  14
#define LORA_IRQ_PIN    3
#define LORA_SCK_PIN    12
#define LORA_MISO_PIN   13
#define LORA_MOSI_PIN   11

#define SD_SCK_PIN   46
#define SD_MISO_PIN  47
#define SD_MOSI_PIN  45
#define SD_CS_PIN    10
#define SD_FREQ_HZ   4000000

#define LORA_FREQUENCY  433E6

// Node identity
#define BROADCAST_ID    0xFFFFFFFF
#define GATEWAY_ID      0x00000000  // update with actual gateway hash at deploy time
#define OBC_NODE_ID     0X0001   // OBC's own node id
#define GROUND_STATION_ID 0X00FF  // Ground station id

// Protocol
#define LORA_PROTOCOL_VERSION  0x01
#define LORA_MAGIC_0           0xAA
#define LORA_MAGIC_1           0xBB
#define LORA_MAX_PACKET        255

// Reception Mode
// Keep the interrupt-driven RX code compiled but disabled for now; polling is used to avoid blocking receive issues.
#define INTERRUPT_DRIVEN_RX false