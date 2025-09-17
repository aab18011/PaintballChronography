#include <stdio.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"

#define MESSAGE_HEAD       0x55
#define RECEIVE_ADDRESS    0xA2 // module sends A2 back as source
#define SEND_ADDRESS       0x2A // host -> module
#define CMD_GET_TARGET     0xC1
#define CMD_SET_SPEED_SCOPE 0xC3
#define CMD_SET_MODE       0xC5
#define CMD_GET_MODE       0xC6
#define CMD_SET_THRESHOLD  0xC7
#define CMD_RESET          0xC9

#define UART_ID uart0
#define BAUD_RATE 115200
#define UART_TX_PIN 0
#define UART_RX_PIN 1

#define CMS_TO_FPS 0.0328084f

// Enable debug
#define DEBUG 1

static inline uint16_t calculate_checksum(const uint8_t *data, size_t len) {
    uint16_t sum = 0;
    for (size_t i = 0; i < len; ++i) sum += data[i];
    return sum;
}

static void init_uart(void) {
    uart_init(UART_ID, BAUD_RATE);
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);
    uart_set_format(UART_ID, 8, 1, UART_PARITY_NONE);
    uart_set_hw_flow(UART_ID, false, false);
}

static int send_command_blocking(const uint8_t *cmd, size_t len) {
    uart_write_blocking(UART_ID, cmd, len);
    return 0;
}

// Helper: build and send simple frames (append 2-byte checksum)
static int do_send(const uint8_t *payload, size_t payload_len) {
    return send_command_blocking(payload, payload_len);
}

// Build/Send commands (with 2-byte checksum)
int reset_radar(void) {
    uint8_t cmd[7] = {0x55, SEND_ADDRESS, CMD_RESET, 0x00, 0x02};
    uint16_t cs = calculate_checksum(cmd, 5);
    cmd[5] = (cs >> 8) & 0xFF;
    cmd[6] = cs & 0xFF;
#ifdef DEBUG
    printf("TX RESET: "); for (int i=0;i<7;i++) printf("0x%02X ", cmd[i]); printf("\n");
#endif
    return do_send(cmd, sizeof(cmd));
}

int set_mode(uint8_t mode) {
    uint8_t cmd[8] = {0x55, SEND_ADDRESS, CMD_SET_MODE, 0x00, 0x03, mode};
    uint16_t cs = calculate_checksum(cmd, 6);
    cmd[6] = (cs >> 8) & 0xFF;
    cmd[7] = cs & 0xFF;
#ifdef DEBUG
    printf("TX SET_MODE: "); for (int i=0;i<8;i++) printf("0x%02X ", cmd[i]); printf("\n");
#endif
    return do_send(cmd, sizeof(cmd));
}

int set_speed_scope(uint16_t max_cms, uint16_t min_cms) {
    uint8_t cmd[11] = {0x55, SEND_ADDRESS, CMD_SET_SPEED_SCOPE, 0x00, 0x06};
    cmd[5] = (max_cms >> 8) & 0xFF; cmd[6] = max_cms & 0xFF;
    cmd[7] = (min_cms >> 8) & 0xFF; cmd[8] = min_cms & 0xFF;
    uint16_t cs = calculate_checksum(cmd, 9);
    cmd[9] = (cs >> 8) & 0xFF;
    cmd[10] = cs & 0xFF;
#ifdef DEBUG
    printf("TX SET_SPEED_SCOPE: "); for (int i=0;i<11;i++) printf("0x%02X ", cmd[i]); printf("\n");
#endif
    return do_send(cmd, sizeof(cmd));
}

int set_threshold(uint32_t threshold) {
    uint8_t cmd[11] = {0x55, SEND_ADDRESS, CMD_SET_THRESHOLD, 0x00, 0x06};
    cmd[5] = (threshold >> 24) & 0xFF;
    cmd[6] = (threshold >> 16) & 0xFF;
    cmd[7] = (threshold >> 8) & 0xFF;
    cmd[8] = threshold & 0xFF;
    uint16_t cs = calculate_checksum(cmd, 9);
    cmd[9] = (cs >> 8) & 0xFF;
    cmd[10] = cs & 0xFF;
#ifdef DEBUG
    printf("TX SET_THRESHOLD: "); for (int i=0;i<11;i++) printf("0x%02X ", cmd[i]); printf("\n");
#endif
    return do_send(cmd, sizeof(cmd));
}

// Convert cm/s to fps
static inline float cms_to_fps(uint16_t cms) {
    return (float)cms * CMS_TO_FPS;
}

// Map state byte to human string
const char* state_to_str(uint8_t s) {
    switch (s) {
        case 0x02: return "APPROACH";
        case 0x01: return "LEAVE";
        case 0x00: return "NONE";
        default:   return "UNKNOWN";
    }
}

// Process a single validated frame
void process_frame(const uint8_t *buf, size_t len) {
    if (len < 10) return; // need at least header(5)+data(3)+cs(2)
    uint8_t cmd = buf[2];
    uint16_t data_len = ((uint16_t)buf[3] << 8) | buf[4];

    if (cmd != CMD_GET_TARGET) return; // we only care about target frames here
    if (data_len < 5) return;

    // Data layout: [speed_hi speed_lo state]
    uint16_t speed_cms = ((uint16_t)buf[5] << 8) | buf[6];
    uint8_t state = buf[7];
    float fps = cms_to_fps(speed_cms);
    uint32_t t = to_ms_since_boot(get_absolute_time());

    // Print human-readable output for all frames
    printf("[%lu ms] Speed: %u cm/s (%.2f fps), State: %s\n", 
           (unsigned long)t, speed_cms, fps, state_to_str(state));

    // Additional paintball-specific checks for higher speeds
    if (fps >= 5.0f) { // Lowered threshold to capture hand-waving speeds
        if (fps >= 250.0f && fps <= 300.0f) 
            printf("  -> LEGAL paintball range (250-300 fps)\n");
        else if (fps > 300.0f && fps <= 400.0f) 
            printf("  -> HIGH speed (300+ fps) - Check rules!\n");
        else if (fps > 400.0f) 
            printf("  -> EXCESSIVE speed (400+ fps) - UNSAFE!\n");
        else if (fps >= 5.0f && fps < 250.0f) 
            printf("  -> LOW speed (under 250 fps)\n");
        printf("\n");
    }
}

// Robust framing and continuous read loop
void read_loop(void) {
    // We'll assemble bytes into a small buffer and parse complete frames
    uint8_t buf[64];
    size_t idx = 0;
    size_t expected = 0;

    while (1) {
        if (!uart_is_readable(UART_ID)) {
            tight_loop_contents();
            continue;
        }

        int c = uart_getc(UART_ID);
        if (c < 0) continue;
        uint8_t b = (uint8_t)c;

        // If we're at start, look for header
        if (idx == 0) {
            if (b != MESSAGE_HEAD) continue;
            buf[idx++] = b;
            expected = 0;
            continue;
        }

        // Append byte
        if (idx < sizeof(buf)) buf[idx++] = b;
        else {
            // overflow - reset
            idx = 0; expected = 0; continue;
        }

        // Once we have 5 bytes, we can compute expected total frame length
        if (idx >= 5 && expected == 0) {
            uint16_t data_len = ((uint16_t)buf[3] << 8) | buf[4];
            expected = 5 + data_len; // header(5) + data + cs (data_len includes cs)
            if (expected > sizeof(buf)) {
                // invalid length - reset and continue
                idx = 0; expected = 0; continue;
            }
        }

        // If we know expected and have collected the whole frame
        if (expected != 0 && idx >= expected) {
            // Validate checksum
            uint16_t cs = calculate_checksum(buf, expected - 2);
            uint16_t received_cs = ((uint16_t)buf[expected - 2] << 8) | buf[expected - 1];
            if (cs == received_cs) {
#ifdef DEBUG
                printf("RX FRAME: "); for (size_t i=0;i<expected;i++) printf("0x%02X ", buf[i]); printf("\n");
#endif
                process_frame(buf, expected);
                // Reset buffer for next frame
                idx = 0; expected = 0;
            } else {
                // Checksum failed: try to find next header byte inside buffer
                size_t new_start = 0;
                for (size_t i = 1; i < idx; ++i) {
                    if (buf[i] == MESSAGE_HEAD) { new_start = i; break; }
                }
                if (new_start == 0) {
                    // no header found, reset
                    idx = 0; expected = 0;
                } else {
                    // shift buffer left
                    size_t new_idx = idx - new_start;
                    memmove(buf, &buf[new_start], new_idx);
                    idx = new_idx;
                    expected = 0; // will recompute when we have 5 bytes
                }
            }
        }
    }
}

int main(void) {
    stdio_init_all();
    init_uart();

    printf("Pico Paintball Chronograph - initializing...\n");

    // Configure radar (tweak these values if your module needs different ranges)
    reset_radar();
    sleep_ms(500);

    set_mode(0x00);          // TARGET mode
    sleep_ms(200);

    // Example: set speed scope to 2000 cm/s (max) and 200 cm/s (min)
    // Note: For paintball, you may want higher max, e.g., 10000 cm/s (~328 fps)
    set_speed_scope(2000, 200);
    sleep_ms(200);

    // Set threshold (module variants differ) - example value
    set_threshold(200);
    sleep_ms(200);

    printf("Initialization done — monitoring for shots...\n");

    read_loop(); // never returns

    return 0;
}
