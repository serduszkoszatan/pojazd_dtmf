#pragma once

#include <stddef.h>
#include <stdint.h>


#define DTMF_BLOCK_SIZE  640   /* 40 ms, rozdzielczość 25 Hz */

void dtmf_init(void);

/* Zwraca znak ('0'-'9','*','#','A'-'D') albo 0, gdy w bloku nie ma poprawnego DTMF. */
char dtmf_detect_block(const int16_t *samples, size_t n);