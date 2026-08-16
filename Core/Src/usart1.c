#include "usart1.h"

void clone_command(uart_command_t original, uart_command_t *copy) {
    if (copy != NULL) {
        *copy = original;
    }
}

uint8_t parse_uart_buffer(uint8_t *buffer, uart_command_t *cmd) {
    if (buffer == NULL || cmd == NULL) return 0;

    char *ptr = (char *)buffer;
    char *endPtr;
    uint8_t count = 0;

    // 1. raw_data
    cmd->raw_data = (uint32_t)strtoul(ptr, &endPtr, 16);
    if (ptr == endPtr) return 0; 
    ptr = endPtr;
    count++;

    // 2-4. bit_len, msg_type, channel
    uint8_t *mandatory[] = { &cmd->bit_len, &cmd->msg_type, &cmd->channel };
    for(int i = 0; i < 3; i++) {
        if (*ptr != ':') return count; 
        ptr++;
        *mandatory[i] = (uint8_t)strtoul(ptr, &endPtr, 16);
        if (ptr == endPtr) return count; 
        ptr = endPtr;
        count++;
    }

    // 5. is_double
    if (*ptr == ':') {
        ptr++;
        cmd->is_double = (uint8_t)strtoul(ptr, &endPtr, 16);
        if (ptr != endPtr) {
            count++;
            ptr = endPtr;
        }
    }

    // 6. Par[10] - Kritik Düzeltme
    for (uint8_t cc = 0; cc < 10; cc++) {
        // String bitmiş veya sonlandırıcı gelmiş mi kontrol et
        if (*ptr == '\0' || *ptr == '#' || *ptr == '\r' || *ptr == '\n') break;

        if (*ptr == ':') {
            ptr++;
            // strtoul öncesi boşluk veya görünmez karakterleri atla (opsiyonel ama güvenli)
            while(*ptr == ' ' || *ptr == '\r' || *ptr == '\n') ptr++;
            
            cmd->par[cc] = (uint8_t)strtoul(ptr, &endPtr, 16);
            
            if (ptr != endPtr) {
                count++;
                ptr = endPtr; // endPtr'yi mutlaka ptr'ye aktar
            } else {
                // ':' var ama sayı yoksa (örn: ::)
                count++;
            }
        } else {
            // Eğer ':' değilse ve paket bitmediyse ptr'yi manuel ilerlet (asla takılı kalma)
            ptr++;
        }
    }
    return count; 
}