/*
 * encoder.h
 *
 *  Created on: 13 set 2026
 *      Author: vito
 */
#ifndef ENCODER_H
#define ENCODER_H

#include "stdint.h"

#define RES 4
#define CPR 600
#define DMA_BUFFER_SIZE 2

/* 1 = update_Encoder() legge TIM3->CNT direttamente nella ISR di controllo.
       Libera DMA1 Stream6 (TIM4_UP), che e' l'unico stream di USART2_TX:
       serve per la telemetria in DMA (TELEM_USA_DMA in telemetria.h).
       Il campione e' anche piu' fresco: preso nell'istante del controllo,
       invece dell'ultimo copiato dal DMA di TIM4 (fino a ~0.3 ms prima).
   0 = campionamento originale: TIM4_UP copia TIM3->CNT via DMA1 Stream6. */
#ifndef ENCODER_LETTURA_DIRETTA
#define ENCODER_LETTURA_DIRETTA 1
#endif

typedef struct {
    volatile uint16_t timcount_array[DMA_BUFFER_SIZE];
    float ts;
    uint32_t cpr;
    uint8_t res;
    volatile float rad_angle;
    volatile float angle;
    volatile float prev_angle;
    volatile float w;
} Encoder_HandleTypeDef;

void reset_Encoder(Encoder_HandleTypeDef *, uint32_t, uint8_t, float );
void init_Encoder(Encoder_HandleTypeDef *, uint32_t, uint8_t, float );
void update_Encoder(Encoder_HandleTypeDef *);
#endif
