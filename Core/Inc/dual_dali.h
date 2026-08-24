#ifndef DALI_H_
#define DALI_H_

#include "stm32g0xx_hal.h"
#include "stm32g0xx_hal_gpio.h"
#include "stdbool.h"
#include "stdlib.h"
#include "dali_command.h"

/* Zamanlama Sabitleri */
#define DALI_HALF_BIT_TIME 416
#define DALI_HALF_HALF_BIT_TIME 208
#define DALI_FULL_BIT_TIME 833
#define DALI_STOP_TIME 1666
#define DALI_MAX_RETRIES 3
#define DOUBLE_CMD_TIME 15000
// delayTimer'ların donanım periyodu (ARR) tam 50000 (bkz. MX_TIM14/16/17_Init).
// QUERY_TIME bu değere eşit olursa __HAL_TIM_GET_COUNTER hiçbir zaman
// timeout_us'a ulaşamadan sıfırlanır (auto-reload) ve query_imp'in bekleme
// döngüsü sonsuza kalır. Periyodun güvenli biraz altında tutulmalı.
#define QUERY_TIME 49000
#define AU_CMD_TIME 20000

typedef struct {
    uint8_t channel;
    uint32_t random_addr;
    uint8_t short_addr;
    uint8_t type;
    uint8_t ext_type;
    uint8_t instance;
} DALI_Address_t;

typedef struct {
    uint8_t channel;
    uint8_t short_addr;
    uint8_t ins_id;
    uint8_t type;
    uint8_t active;
} DALI_Instance_t;

typedef void (*DALI_ErrCallback_t)(uint8_t chn, uint8_t err);
typedef void (*DALI_DataCallback_t)(uint8_t chn, uint32_t rxdata, uint32_t txdata, uint8_t bit);
typedef void (*DALI_SearchCallback_t)(uint8_t chn, DALI_Address_t addr);
typedef void (*DALI_AutoCallback_t)(uint8_t chn, uint32_t addr, uint8_t stat, uint8_t *atanacak);
typedef void (*DALI_InstanceSearchCallback_t)(uint8_t chn, DALI_Instance_t addr);

typedef struct {
    GPIO_TypeDef* port;
    uint16_t      pin;
} DALI_Pin_t;

typedef struct {
    TIM_HandleTypeDef* tim;
    unsigned int chn;
    unsigned int active_channel;
} DALI_Timer_t;

typedef enum { STATE_IDLE, STATE_RX } dali_rx_state_t;



typedef struct DALI_Obj {
    volatile uint32_t is_on; 
    // --- Donanım Handle'ları ---
    DALI_Timer_t rxTimer;     // Capture & Timeout (TIM1/2)
    TIM_HandleTypeDef* delayTimer;  // Bekleme (TIM14/16)
    DALI_Pin_t Rx_Pin;
    DALI_Pin_t Tx_Pin;
    IRQn_Type uart_irq;
    DALI_Pin_t *Led_pin;

    // --- Veri Havuzu ---
    
    uint8_t channel;
    bool is_reserved;    
    volatile bool is_sending;
    bool is_loopback;
    uint32_t tx_data;
    volatile bool hat_error_flag;
    
    volatile bool addressing_flag;
    volatile uint8_t edge_count;
    
    volatile bool query_flag;
    volatile bool query_done_flag;
    volatile uint32_t query_data;
    volatile uint8_t query_bit;

    volatile uint16_t hat_error_counter;
    volatile dali_rx_state_t rx_state;
    volatile uint8_t bit_idx;
    volatile uint32_t rx_data;
    volatile uint8_t half_bit_counter;

    DALI_ErrCallback_t error_callback;
    DALI_DataCallback_t data_callback;

    // --- Procedure Handle'ları (Metotlar) ---
    void (*init)(struct DALI_Obj* self,
                 uint8_t channel, 
                 DALI_Timer_t rxtim, 
                 TIM_HandleTypeDef* delaytim,
                 DALI_Pin_t Rxpin,
                 DALI_Pin_t Txpin,
                 IRQn_Type uirq);
    uint8_t (*send)(struct DALI_Obj* self, uint32_t data, uint8_t bit_len);
    uint8_t (*bsend)(struct DALI_Obj* self, uint32_t data, uint8_t bit_len);
    uint8_t (*double_send)(struct DALI_Obj* self, uint32_t data, uint8_t bit_len);
    int (*query)(struct DALI_Obj* self, uint32_t command, uint8_t bit_len, uint32_t timeout_us);
    int (*addr_query)(struct DALI_Obj* self, uint32_t command, uint8_t bit_len, uint32_t timeout_us);
    void (*random_address)(struct DALI_Obj* self, uint8_t selector, DALI_AutoCallback_t cb);
    void (*re_random_address)(struct DALI_Obj* self, uint8_t selector, DALI_AutoCallback_t cb, DALI_Address_t *Adresler);
    void (*search_address)(struct DALI_Obj* self, DALI_SearchCallback_t cb);


    void (*send_bit_test)(struct DALI_Obj* self);
    void (*capture_handle)(struct DALI_Obj* self, TIM_HandleTypeDef *htim); // Capture Procedure
    void (*timeout_handle)(struct DALI_Obj* self, TIM_HandleTypeDef *htim);                 // Timeout Procedure
    
} DALI_t;



// Dışarıdan erişilecek ana fonksiyon
void DALI_Init(DALI_t* self, 
               uint8_t channel, 
               DALI_Timer_t rxtim, 
               TIM_HandleTypeDef* delaytim, 
               DALI_Pin_t Rxpin,
               DALI_Pin_t Txpin,
               IRQn_Type uirq
               );
void DALI_ON( DALI_t* self);
void DALI_OFF( DALI_t* self);               
void DALI_Set_DataCallback( DALI_t* self, DALI_DataCallback_t cb);   
void DALI_Set_ErrorCallback( DALI_t* self, DALI_ErrCallback_t cb);   
void DALI_Set_LedPin( DALI_t* self, DALI_Pin_t *pn);   
void DALI_Read_Detail(DALI_t* self, uint8_t adr, uint8_t *val);
void DALI_SetGet_Scene(DALI_t* self, uint8_t adr,uint8_t scn, uint8_t val, uint8_t *ret);
void DALI_Read_Gurup(DALI_t* self, uint8_t adr, uint8_t *val);
void DALI_Set_Get(DALI_t* self, uint8_t adr,uint8_t cmm,uint8_t val,uint8_t *ret);
void DALI_Set_fade(DALI_t* self, uint8_t adr,uint8_t cmm,uint8_t val,uint8_t *ret);
void DALI_Set_efade(DALI_t* self, uint8_t adr,uint8_t cmm,uint8_t val,uint8_t *ret);
void DALI_Refresh(DALI_t* self, uint8_t adr, uint8_t *val);
void DALI_getCOLOR(DALI_t* self, uint8_t adr, uint8_t *val);
void DALI_setCOLOR(DALI_t* self, uint8_t adr, uint8_t *par, uint8_t *val);
void DALI_getCHANNEL(DALI_t* self, uint8_t adr, uint8_t *val);
void DALI_channel_search(DALI_t *self, DALI_SearchCallback_t cb, DALI_InstanceSearchCallback_t inscb);
void DALI_instance_search(DALI_t *self, uint8_t adr, DALI_InstanceSearchCallback_t inscb);
void DALI_setFILTER(DALI_t* self,  uint8_t kanal,uint8_t *par, uint8_t *val);
void DALI_getTIMER(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *val);
void DALI_setTIMER(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *val);
void DALI_setMODE(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *val);
void DALI_setGROUPS(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *val);
void DALI_putDEV(DALI_t* self, uint8_t kanal, uint8_t *par);
void DALI_setgetINSTANCE(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *ret);
void DALI_getStatus(DALI_t* self, uint16_t comm, int *par);


/**
 * @brief Kendi gonderdiği datayı alıp almayacagını belirler.
 * @param lp: 1 ise kendi gönderdiğini alır.
 *            0 ise keldi gönderdiğini almaz. 
 *        Okuma işlemi RX hattından yapılır
 *        default 1
 * @return yok
 */  
void DALI_Set_loopback(DALI_t* self, uint8_t lp);
/**
 * @brief Giden ve gelen datanın terslenmesini sağlar. 
 *        Bu dali hattında optocuplor varsa etkili olur.
 *        DALI veriyolundaki transistorler nedeniyle 
 *        high ve low seviye ters dönmüş ise kullanılır  
 *        default 0
 * @param rv: 1 ise datayı tersler.
 *            0 ise terslemez.
 *       
 * @return yok
 */ 
void DALI_Set_reversed(DALI_t* self, uint8_t rv);   
void DALI_Set_IWDG(IWDG_HandleTypeDef *iwd);       


#endif