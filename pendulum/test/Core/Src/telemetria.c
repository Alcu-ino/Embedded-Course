/*
 * telemetria.c
 *
 *  Telemetria a pacchetti su USART2, avviata dal main loop.
 *  Vedi telemetria.h per il funzionamento e il formato del pacchetto.
 *  Risorse: USART2 (PA2 TX, gia' in AF7 da MX_GPIO_Init) e, con
 *  TELEM_USA_DMA = 1, DMA1 Stream6 Channel 4. Nessun interrupt.
 */
#include "telemetria.h"
#include "lqr.h"            /* M_PER_STEP, LQR_VERSO_ANGOLO, lqr_w_stima */
#include <string.h>

volatile uint32_t telem_campioni_saltati  = 0u;
volatile uint32_t telem_pacchetti_inviati = 0u;
volatile uint32_t telem_errori_dma        = 0u;

#if TELEMETRIA_ATTIVA

/* Un campione come viene messo nel pacchetto (26 byte) */
typedef struct {
    uint32_t tick;
    float    angolo;
    float    w_mis;
    float    w_lqr;
    float    w_su;
    float    p;
    uint8_t  stato;
} campione_t;

/* ---- Buffer riempito dalla ISR di TIM1 ---- */
static campione_t        buf[TELEM_N_CAMPIONI];
static volatile uint8_t  n_buf     = 0u;   /* campioni presenti                    */
static volatile uint8_t  pronto    = 0u;   /* 1 = buffer pieno, in attesa del main  */
static volatile uint8_t  da_saltare = 0u;  /* campioni ancora da scartare           */
static volatile uint8_t  saltati_pk = 0u;  /* scartati dall'ultimo pacchetto preso  */
static uint32_t          tick      = 0u;   /* timestamp: periodi di controllo       */

static uint16_t          n_pacchetto = 0u;

#if TELEM_USA_DMA
/* Pacchetto letto dal DMA: statico (non sullo stack) e non toccato finche'
   il trasferimento e' in corso. L'F446 non ha cache dati: nessuna pulizia. */
static uint8_t           dma_pk[TELEM_LEN_PACCHETTO];

/* Flag dello Stream6 in DMA1->HISR/HIFCR */
#define S6_FLAG_TC   DMA_HISR_TCIF6
#define S6_FLAG_ERR  (DMA_HISR_TEIF6 | DMA_HISR_DMEIF6)
#define S6_CLEAR_ALL (DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | \
                      DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6)

static uint8_t dma_libero(void)
{
    if (DMA1_Stream6->CR & DMA_SxCR_EN) return 0u;          /* trasferimento in corso */
    if (DMA1->HISR & S6_FLAG_ERR) telem_errori_dma++;        /* l'ultimo e' fallito    */
    return 1u;
}
#endif

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, nessuno XOR finale */
static uint16_t crc16(const uint8_t *d, uint32_t n)
{
    uint16_t c = 0xFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        c ^= (uint16_t)d[i] << 8;
        for (uint8_t b = 0; b < 8u; b++) {
            c = (c & 0x8000u) ? (uint16_t)((c << 1) ^ 0x1021u) : (uint16_t)(c << 1);
        }
    }
    return c;
}

void telemetria_init(uint32_t baud)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    /* PA2/PA3 sono gia' in AF7 (USART2) da MX_GPIO_Init */

    USART2->CR1 = 0u;
    USART2->CR2 = 0u;
    USART2->CR3 = 0u;
    const uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    USART2->BRR = (pclk + baud / 2u) / baud;        /* oversampling 16 */
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE;      /* 8N1, solo TX, niente interrupt */

#if TELEM_USA_DMA
    /* DMA1 Stream6 Channel 4 = USART2_TX: memoria -> periferica, byte,
       incremento della memoria, modo normale (non circolare), nessun interrupt.
       Lo stream puo' essere stato configurato da HAL_DMA_Init per TIM4_UP
       (CubeMX): qui lo si spegne e lo si riprogramma da zero. */
    __HAL_RCC_DMA1_CLK_ENABLE();
    DMA1_Stream6->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream6->CR & DMA_SxCR_EN) { }
    DMA1->HIFCR = S6_CLEAR_ALL;
    DMA1_Stream6->PAR  = (uint32_t)&USART2->DR;
    DMA1_Stream6->FCR  = 0u;                                  /* modo diretto      */
    DMA1_Stream6->CR   = (4u << DMA_SxCR_CHSEL_Pos)           /* Channel 4         */
                       | DMA_SxCR_PL_0                        /* priorita' media   */
                       | DMA_SxCR_MINC                        /* memoria ++        */
                       | DMA_SxCR_DIR_0;                      /* memoria -> perif. */
    USART2->CR3 |= USART_CR3_DMAT;                            /* richieste DMA su TXE */
#endif

    n_buf = 0u; pronto = 0u; da_saltare = 0u; saltati_pk = 0u; tick = 0u;
}

/* -------------------------------------------------------------------------- */
/*  ISR di TIM1: un campione nel buffer                                        */
/* -------------------------------------------------------------------------- */
void telemetria_campione(const Encoder_HandleTypeDef *encoder,
                         const motor_drv_t *motor_drv,
                         const swingup_t *su,
                         uint8_t control_on, uint8_t guasto)
{
    const uint32_t t = tick++;          /* il timestamp avanza anche se si scarta */

    if (pronto) {
        /* Buffer pieno e il main non l'ha ancora preso. */
        if (da_saltare == 0u) da_saltare = TELEM_SALTO;   /* inizio del salto */
        da_saltare--;
        telem_campioni_saltati++;
        if (saltati_pk < 255u) saltati_pk++;
        if (da_saltare != 0u) return;   /* primo campione scartato */
        /* secondo campione scartato: si riparte riempiendo dal piu' vecchio */
        pronto = 0u;
        n_buf  = 0u;
        return;
    }

    campione_t *c = &buf[n_buf];
    c->tick   = t;
    c->angolo = encoder->angle;
    c->w_mis  = encoder->w;
    c->w_lqr  = LQR_VERSO_ANGOLO * lqr_w_stima;   /* nel verso dell'encoder */
    c->w_su   = su->w_f;
    c->p      = (float)motor_drv->position * M_PER_STEP;
    c->stato  = (uint8_t)((control_on ? TELEM_ST_LQR : 0u) | (guasto ? TELEM_ST_GUASTO : 0u));

    if (++n_buf >= TELEM_N_CAMPIONI) pronto = 1u;  /* 5 periodi: pacchetto pronto */
}

/* -------------------------------------------------------------------------- */
/*  while(1) del main: trasmissione in polling                                 */
/* -------------------------------------------------------------------------- */
__attribute__((weak)) void telemetria_scrivi_byte(uint8_t b)
{
    while ((USART2->SR & USART_SR_TXE) == 0u) { }
    USART2->DR = b;
}

void telemetria_trasmetti(void)
{
    if (!pronto) return;
#if TELEM_USA_DMA
    /* DMA ancora occupato col pacchetto precedente: si riprova al giro dopo.
       Intanto il buffer resta pieno e, se tarda troppo, la ISR salta 2
       campioni e riparte dal piu' vecchio (stessa regola del polling). */
    if (!dma_libero()) return;
#endif

    /* Copia del buffer con TIM1 bloccato per pochi microsecondi: la ISR non
       puo' sovrascriverlo a meta'. Poi il buffer torna libero subito. */
    uint8_t pk[TELEM_LEN_PACCHETTO];
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!pronto) {                      /* sovrascritto un attimo prima */
        __set_PRIMASK(primask);
        return;
    }
    uint8_t *q = &pk[6];
    for (uint32_t i = 0; i < TELEM_N_CAMPIONI; i++) {
        memcpy(q + 0,  &buf[i].tick,   4);
        memcpy(q + 4,  &buf[i].angolo, 4);
        memcpy(q + 8,  &buf[i].w_mis,  4);
        memcpy(q + 12, &buf[i].w_lqr,  4);
        memcpy(q + 16, &buf[i].w_su,   4);
        memcpy(q + 20, &buf[i].p,      4);
        q[24] = buf[i].stato;
        q[25] = 0u;
        q += TELEM_LEN_CAMPIONE;
    }
    const uint8_t saltati = saltati_pk;
    saltati_pk = 0u;
    da_saltare = 0u;                    /* un salto a meta' non continua sul prossimo */
    n_buf  = 0u;
    pronto = 0u;
    __set_PRIMASK(primask);

    pk[0] = 0xAAu;
    pk[1] = 0x55u;
    pk[2] = (uint8_t)(n_pacchetto & 0xFFu);
    pk[3] = (uint8_t)(n_pacchetto >> 8);
    pk[4] = (uint8_t)TELEM_N_CAMPIONI;
    pk[5] = saltati;
    const uint16_t crc = crc16(&pk[2], TELEM_LEN_PACCHETTO - 4u);
    pk[TELEM_LEN_PACCHETTO - 2u] = (uint8_t)(crc & 0xFFu);
    pk[TELEM_LEN_PACCHETTO - 1u] = (uint8_t)(crc >> 8);
    n_pacchetto++;

#if TELEM_USA_DMA
    /* Il DMA e' libero (controllato sopra): si copia il pacchetto nel buffer
       del DMA e si avvia il trasferimento. La funzione ritorna subito. */
    memcpy(dma_pk, pk, TELEM_LEN_PACCHETTO);
    DMA1->HIFCR        = S6_CLEAR_ALL;          /* flag del trasferimento precedente */
    DMA1_Stream6->M0AR = (uint32_t)dma_pk;
    DMA1_Stream6->NDTR = TELEM_LEN_PACCHETTO;
    DMA1_Stream6->CR  |= DMA_SxCR_EN;           /* parte: un byte a ogni TXE */
#else
    for (uint32_t i = 0; i < TELEM_LEN_PACCHETTO; i++) {
        telemetria_scrivi_byte(pk[i]);
    }
#endif
    telem_pacchetti_inviati++;
}

#else  /* TELEMETRIA_ATTIVA == 0 */

void telemetria_init(uint32_t baud) { (void)baud; }
void telemetria_campione(const Encoder_HandleTypeDef *encoder, const motor_drv_t *motor_drv,
                         const swingup_t *su, uint8_t control_on, uint8_t guasto)
{
    (void)encoder; (void)motor_drv; (void)su; (void)control_on; (void)guasto;
}
void telemetria_trasmetti(void) { }
void telemetria_scrivi_byte(uint8_t b) { (void)b; }

#endif
