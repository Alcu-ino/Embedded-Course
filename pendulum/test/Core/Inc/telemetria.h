/*
 * telemetria.h
 *
 *  Telemetria verso il PC su USART2 (ST-LINK Virtual COM Port, PA2 = TX).
 *
 *  Funzionamento:
 *    - ISR di TIM1: telemetria_campione() mette UN campione con timestamp nel
 *      buffer (pochi microsecondi, nessuna trasmissione).
 *    - Dopo TELEM_N_CAMPIONI periodi di controllo (5) il buffer e' pieno e il
 *      pacchetto e' pronto.
 *    - while(1) del main: telemetria_trasmetti() copia il pacchetto e lo
 *      trasmette, in uno dei due modi (TELEM_USA_DMA):
 *        1 = DMA1 Stream6 Channel 4 (USART2_TX): avvia il trasferimento e
 *            ritorna subito; il DMA scrive i 138 byte (~1.5 ms a 921600 baud)
 *            mentre la CPU fa altro. Nessun interrupt: il main controlla il
 *            bit EN dello stream prima di avviare il pacchetto successivo.
 *            Richiede ENCODER_LETTURA_DIRETTA = 1 (encoder.h), perche' lo
 *            Stream6 e' anche quello di TIM4_UP.
 *        0 = polling: il main scrive i byte uno per uno aspettando TXE.
 *      In entrambi i casi 1.5 ms sono molto meno dei 20 ms di 5 periodi.
 *    - Se il buffer e' pieno (pacchetto non ancora preso dal main, o DMA
 *      ancora occupato con il pacchetto precedente) e arriva un
 *      campione nuovo: si SALTANO 2 campioni, poi si ricomincia a riempire
 *      sovrascrivendo dal campione piu' vecchio (posizione 0). Il pacchetto
 *      non inviato va perso; i timestamp lo mostrano come buco.
 *  Lato PC: plot_telemetria.py (stampa i timestamp, grafici, CSV).
 *
 *  ---------------------------------------------------------------------------
 *  PACCHETTO (138 byte, little endian)
 *      [0]   0xAA
 *      [1]   0x55
 *      [2]   n_pacchetto  uint16  contatore dei pacchetti inviati
 *      [4]   n_campioni   uint8   = TELEM_N_CAMPIONI (5)
 *      [5]   saltati      uint8   campioni scartati dall'ultimo pacchetto (max 255)
 *      [6]   5 campioni da 26 byte ciascuno, dal piu' vecchio:
 *              +0  tick      uint32  numero del periodo di controllo (timestamp:
 *                                    t = tick / Fs); conta anche i saltati
 *              +4  angolo    float32 angolo encoder [gradi] 0 = giu', 180 = su
 *              +8  w_mis     float32 velocita' angolare misurata [rad/s]
 *              +12 w_lqr     float32 velocita' angolare stimata dall'LQR [rad/s]
 *                                    (verso dell'encoder; valida con bit LQR)
 *              +16 w_su      float32 velocita' angolare filtrata swing-up [rad/s]
 *              +20 p         float32 posizione misurata del carrello [m]
 *              +24 stato     uint8   bit0 LQR attivo, bit1 guasto (finecorsa)
 *              +25 riserva   uint8   0
 *      [136]   crc  uint16  CRC-16/CCITT-FALSE (0x1021, init 0xFFFF) sui byte [2..135]
 *  ---------------------------------------------------------------------------
 */
#ifndef TELEMETRIA_H
#define TELEMETRIA_H

#include "main.h"
#include "encoder.h"
#include "motor.h"
#include "swingup.h"
#include <stdint.h>

/* 1 = telemetria attiva, 0 = tutte le funzioni diventano vuote */
#ifndef TELEMETRIA_ATTIVA
#define TELEMETRIA_ATTIVA   1
#endif

/* 1 = trasmissione in DMA (DMA1 Stream6 Ch4), 0 = polling del main loop */
#ifndef TELEM_USA_DMA
#define TELEM_USA_DMA       1
#endif

#if TELEM_USA_DMA && !ENCODER_LETTURA_DIRETTA
#error "TELEM_USA_DMA richiede ENCODER_LETTURA_DIRETTA = 1: DMA1 Stream6 serve sia a TIM4_UP sia a USART2_TX"
#endif

/* Deve coincidere con --baud di plot_telemetria.py */
#define TELEM_BAUD          921600u

/* Campioni per pacchetto = periodi di controllo per riempire il buffer */
#define TELEM_N_CAMPIONI    5u

/* Campioni scartati quando arriva un dato nuovo a buffer pieno */
#define TELEM_SALTO         2u

#define TELEM_LEN_CAMPIONE  26u
#define TELEM_LEN_PACCHETTO (6u + TELEM_N_CAMPIONI * TELEM_LEN_CAMPIONE + 2u)   /* 138 */

#define TELEM_ST_LQR        0x01u
#define TELEM_ST_GUASTO     0x02u

/* Diagnostica (Live Expressions di CubeIDE) */
extern volatile uint32_t telem_campioni_saltati;   /* totale campioni scartati   */
extern volatile uint32_t telem_pacchetti_inviati;  /* totale pacchetti trasmessi */
extern volatile uint32_t telem_errori_dma;         /* trasferimenti DMA con errore */

/* Configura USART2 in sola trasmissione (e DMA1 Stream6 se TELEM_USA_DMA),
   senza interrupt. Prima di avviare TIM1. */
void telemetria_init(uint32_t baud);

/* Nella ISR di TIM1, a ogni periodo di controllo. Non trasmette nulla. */
void telemetria_campione(const Encoder_HandleTypeDef *encoder,
                         const motor_drv_t *motor_drv,
                         const swingup_t *su,
                         uint8_t control_on, uint8_t guasto);

/* Nel while(1) del main. Se c'e' un pacchetto pronto:
     DMA     -> se il DMA e' libero lo avvia e ritorna subito (non bloccante);
     polling -> lo trasmette byte per byte (~1.5 ms, interrompibile da TIM1).
   Altrimenti ritorna subito. */
void telemetria_trasmetti(void);

/* Solo polling: scrive un byte sulla USART2 aspettando TXE. Definita "weak":
   si puo' ridefinire altrove per mandare i dati su un'altra periferica. */
void telemetria_scrivi_byte(uint8_t b);

#endif /* TELEMETRIA_H */
