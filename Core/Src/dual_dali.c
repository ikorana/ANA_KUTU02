
#include "dual_dali.h"
#include "stm32g0xx_hal.h"
#include "stm32g0xx_hal_gpio.h"

#include "string.h"
#include <sys/syslimits.h>

IWDG_HandleTypeDef *iwdg;

void DALI_Set_IWDG(IWDG_HandleTypeDef *iwd)
{
    iwdg = iwd;
}

void led_status(DALI_t* self,uint8_t status) {
    if (self->Led_pin!=NULL) HAL_GPIO_WritePin(self->Led_pin->port,self->Led_pin->pin,status);
}
static void clear_timer(DALI_t* self)
{
   // self->hat_error_counter = 0;
    __HAL_TIM_SET_COUNTER(self->delayTimer, 0);
}

// 1. Gecikme Procedure (Internal)
static void _delay_us(DALI_t* self, uint16_t us) {
    clear_timer(self);
    while ((uint32_t)(__HAL_TIM_GET_COUNTER(self->delayTimer)) < us) {
        __NOP();
    }
}

// 3. Capture Procedure (Kesmeden çağrılır)
static void capture_proc(DALI_t* self, TIM_HandleTypeDef *htim) {
    // Kenar yakalama ve Manchester çözme lojiği

    //uint8_t lv = HAL_GPIO_ReadPin(self->Rx_Pin.port, self->Rx_Pin.pin);
    //   HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,lv);
    if (!self->is_on) return;

    if (htim->Instance == self->rxTimer.tim->Instance && htim->Channel == self->rxTimer.active_channel) {
       uint32_t duration = HAL_TIM_ReadCapturedValue(htim, self->rxTimer.chn);

       htim->Instance->CNT = 0;

       if (duration < 200) return;
       if (self->addressing_flag) {
          self->edge_count++;
          return;
       }
       if (!self->is_loopback && self->is_sending) return;
       uint8_t current_level = HAL_GPIO_ReadPin(self->Rx_Pin.port, self->Rx_Pin.pin);
        
       if (self->is_reserved) current_level = !current_level; 
       switch (self->rx_state) {
            case STATE_IDLE:
                if (current_level == 0) { // Start bit başlangıcı
                    //HAL_GPIO_WritePin(self->Led_pin->port,self->Led_pin->pin,1);
                    self->rx_state = STATE_RX;
                    self->bit_idx = 0;
                    self->rx_data = 0;
                    self->half_bit_counter = 1;
                    HAL_TIM_Base_Stop(self->rxTimer.tim); 
                    __HAL_TIM_SET_COUNTER(self->rxTimer.tim, 0);
                    __HAL_TIM_CLEAR_FLAG(self->rxTimer.tim, TIM_FLAG_UPDATE); // Bekleyen bayrağı sil
                    __HAL_TIM_ENABLE_IT(self->rxTimer.tim, TIM_IT_UPDATE);    // Kesmeyi aç
                    HAL_TIM_Base_Start(self->rxTimer.tim);
                }
                break;

            case STATE_RX:
                if (duration < 650) self->half_bit_counter++; else self->half_bit_counter +=2;
                if (!(self->half_bit_counter & 0x01)) {
                    // Veriyi kaydet (DALI ters mantık ise !current_level kullan)
                    if (self->bit_idx > 0) {
                        self->rx_data = (self->rx_data << 1) | current_level;
                    }
                    self->bit_idx++;
                }
                break;
        } 
    }    
}

// 4. Timeout Procedure (5ms dolunca çağrılır)
static void timeout_proc(DALI_t* self, TIM_HandleTypeDef *htim) {
    //Hat kontrolü. Hat 0 da kalıyorsa hat error verilmeli
    if (!self->is_on) return;
    if (htim->Instance == self->delayTimer->Instance) {
        
        if (self->hat_error_counter<20) self->hat_error_counter++;
        if (self->hat_error_counter > 7) {
            uint8_t lv = HAL_GPIO_ReadPin(self->Rx_Pin.port,self->Rx_Pin.pin);
            //HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14,lv);
            if (lv==1) {
                self->hat_error_counter = 0;
                if(self->hat_error_flag)
                  if(self->error_callback!=NULL) {
                       self->error_callback(self->channel,0);
                  }
                self->hat_error_flag=false;
            } else
              if (self->hat_error_counter>14) {
                 if(self->error_callback!=NULL && !self->hat_error_flag) {
                         self->error_callback(self->channel,1);
                 }
                self->hat_error_flag=true;
              }
        }
    }
    //Paket sonu kontrolü
    if (htim->Instance == self->rxTimer.tim->Instance) 
    {
        HAL_TIM_Base_Stop(self->rxTimer.tim);
        __HAL_TIM_DISABLE_IT(self->rxTimer.tim, TIM_IT_UPDATE);
        __HAL_TIM_CLEAR_FLAG(self->rxTimer.tim, TIM_FLAG_UPDATE);
      //  HAL_GPIO_WritePin(self->Led_pin->port,self->Led_pin->pin,0);

        if (self->rx_state == STATE_RX) 
        {
            if (!self->addressing_flag) 
            {
                uint8_t bt = self->bit_idx-1;
                if (bt!=8 && bt!=16 && bt!=24) 
                    bt=0;
                if (bt==0) 
                   if (self->error_callback!=NULL) self->error_callback(self->channel,3);
                if (self->query_flag) {                    
                    self->query_data = self->rx_data;
                    self->query_bit = bt;
                    self->query_done_flag = true;
                    //if (self->data_callback != NULL) self->data_callback(self->channel,self->rx_data, self->tx_data, bt);
                } else {
                if (self->data_callback != NULL) self->data_callback(self->channel,self->rx_data, self->tx_data, bt);
                }                      
            }
        }
        // Bir sonraki paket için her şeyi sıfırla
        self->rx_state = STATE_IDLE;
        self->bit_idx = 0;
        self->rx_data = 0;
        self->half_bit_counter = 0; 
        __HAL_TIM_CLEAR_IT(self->rxTimer.tim,0);   
    }
}

static inline void Send_LOW(DALI_t* self) {
    uint8_t stt = (self->is_reserved) ? 1: 0;
    HAL_GPIO_WritePin(self->Tx_Pin.port, self->Tx_Pin.pin, stt);
    _delay_us(self,DALI_HALF_BIT_TIME);
}

static inline uint8_t Send_HIGH(DALI_t* self) {
    
    uint8_t stt = (self->is_reserved) ? 0: 1;
    HAL_GPIO_WritePin(self->Tx_Pin.port, self->Tx_Pin.pin, stt);   
    _delay_us(self,DALI_HALF_HALF_BIT_TIME);
    if (HAL_GPIO_ReadPin(self->Rx_Pin.port, self->Rx_Pin.pin) != stt ) 
      return 0;
    _delay_us(self,DALI_HALF_HALF_BIT_TIME);
    return 1;  
}

static uint8_t DALI_Write_Bit(DALI_t* self, uint8_t bit) {
    if (bit) { // Logic 1
        Send_LOW(self);
        if(!Send_HIGH(self)) return 0;
    } else {   // Logic 0
        if(!Send_HIGH(self)) return 0;
        Send_LOW(self);
    }
    return 1;
}

static void bit_test_proc(DALI_t* self) {
    // bit ölçmek için test prosedürü
    // Osc de 416 us kare dalga oluşmalı
    while (1) {
        DALI_Write_Bit(self,1);
    }
}

static uint8_t send_impl(DALI_t* self,uint32_t data, uint8_t bit_len) {
    if (self->hat_error_flag) return 0;
    HAL_IWDG_Refresh(iwdg);
    _delay_us(self,DALI_HALF_HALF_BIT_TIME);
   // HAL_NVIC_DisableIRQ(self->uart_irq);
    self->is_sending = true;
    self->tx_data = data;
    // Start Bit (DALI'de her zaman mantıksal 1)
    if (!DALI_Write_Bit(self,1)) goto collesion;

    // Data Bits (MSB First)
    for (int8_t i = bit_len - 1; i >= 0; i--) {
            if(!DALI_Write_Bit(self,(data >> i) & 0x01));// goto collesion;
        }
    if (!Send_HIGH(self)) goto collesion;
    _delay_us(self,DALI_STOP_TIME);
    self->is_sending = false;   
 //   HAL_NVIC_EnableIRQ(USART2_IRQn);
    return 1;

collesion:
    GPIO_PinState stt = (self->is_reserved) ? GPIO_PIN_RESET: GPIO_PIN_SET;    
    HAL_GPIO_WritePin(self->Tx_Pin.port, self->Tx_Pin.pin, stt); 
    //HAL_NVIC_EnableIRQ(self->uart_irq);
    self->is_sending = false;
    return 0;
}

static uint8_t bsend_impl(DALI_t* self,uint32_t data, uint8_t bit_len)
{
    uint8_t retry_count = 0;
    uint8_t success = 0;
    self->tx_data = data;
    HAL_NVIC_DisableIRQ(self->uart_irq);
    

    while (retry_count < DALI_MAX_RETRIES && !success) {
        HAL_IWDG_Refresh(iwdg);
        if (self->hat_error_flag) return 1; // Hat kısa devre ise hiç başlama
        _delay_us(self,DALI_HALF_HALF_BIT_TIME); 
        self->is_sending = 1;
        uint8_t collision = 0;

        // 1. START BIT
        if (!DALI_Write_Bit(self,1)) collision = 1;

        // 2. DATA BITS
        if (!collision) {
            for (int8_t i = (int8_t)bit_len - 1; i >= 0; i--) {
                if (!DALI_Write_Bit(self,(data >> i) & 0x01)) {
                    collision = 1;
                    break;
                }
            }
        }

        // 3. STOP BITS & IDLE
        if (!collision) {
            GPIO_PinState stt = (self->is_reserved) ? GPIO_PIN_RESET: GPIO_PIN_SET;
            HAL_GPIO_WritePin(self->Tx_Pin.port, self->Tx_Pin.pin, (GPIO_PinState)stt);
            _delay_us(self,DALI_STOP_TIME);
            success = 1; // Tüm paket hatasız gitti
        } else {
            // ÇAKIŞMA OLDU: Hattı serbest bırak ve bekle
            GPIO_PinState stt = (self->is_reserved) ? GPIO_PIN_RESET: GPIO_PIN_SET;
            HAL_GPIO_WritePin(self->Tx_Pin.port, self->Tx_Pin.pin, stt);            
            retry_count++;            
            if (self->error_callback != NULL) self->error_callback(self->channel,2); // Çakışma bildir
            HAL_Delay((rand() % 10)+2); 
        }
    }
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    self->is_sending = 0;
    return (success)?1:0;
}

static uint8_t dsend_impl(DALI_t* self,uint32_t data, uint8_t bit_len)
{
    /* if(bsend_impl(self,data,bit_len)) {
        _delay_us(self,DOUBLE_CMD_TIME);
        if(bsend_impl(self,data,bit_len)) return 1;
    } */

    send_impl(self,data,bit_len);
    _delay_us(self,DOUBLE_CMD_TIME);
    send_impl(self,data,bit_len);

    return 0;
}

static int query_imp(DALI_t* self, uint32_t command, uint8_t bit_len, uint32_t timeout_us)
{
    
    self->query_done_flag = false;
    self->query_data = 0;
    self->query_bit  = 0;
     
    if (self->hat_error_flag) return -2; 
    // 1. Komutu gönder
    uint8_t _lp = self->is_loopback;   
    self->is_loopback = false; //Gönderdiğini alma
    self->query_flag = true;
    if (send_impl(self,command, bit_len)!=1) {
        return -3;
    }    
    self->is_loopback = _lp;
    self->is_loopback = true;

    // 3. Timeout dolana kadar bekle
    HAL_IWDG_Refresh(iwdg);

    __HAL_TIM_SET_COUNTER(self->delayTimer, 0);
    while (__HAL_TIM_GET_COUNTER(self->delayTimer) < timeout_us) {
        if (self->query_done_flag) {
            self->query_flag = false;
            // Bir paket geldi! Şimdi protokol kurallarına göre kontrol et
            // DALI Backframe: Start bit dahil 9 sayarız
            if (self->query_bit == 8) { 
                self->query_flag = false;                           
                return (self->query_data & 0xFF); // Geçerli 8-bit cevap
            } else {
                // Hatalı bit sayısı (Örn: 17 bit geldi - başka bir cihaz konuştu)
                // İstersen burada döngüden çıkabilir ya da beklemeye devam edebilirsin
                self->query_flag = false;               
                return -3; 
                break; //whiledan çık
            }
        }
    }
  
    self->query_flag = false;  
    return -1; 
}


static int address_query_impl(DALI_t* self, uint32_t command, uint8_t bit_len, uint32_t timeout_us)
{    
    uint8_t _lp = self->is_loopback;   
   // if (self->hat_error_flag) return -2; 
    // 1. Komutu gönder
    self->is_loopback = false; //Gönderdiğini alma
    send_impl(self,command, bit_len);
    self->is_loopback = _lp;
    self->edge_count = 0;
    HAL_IWDG_Refresh(iwdg);

    //clear_timer(self);
    // 3. Timeout dolana kadar bekle
    __HAL_TIM_SET_COUNTER(self->delayTimer, 0);
    while (__HAL_TIM_GET_COUNTER(self->delayTimer) < timeout_us) {
        if (self->edge_count>4) {       
                return 0xFF; // Geçerli 8-bit cevap
            } 
        }  
    return -1; 
}

static uint8_t address_send_impl(DALI_t* self,uint32_t data, uint8_t bit_len) {
    
    HAL_IWDG_Refresh(iwdg);
    //_delay_us(self,DALI_HALF_HALF_BIT_TIME);
    self->is_sending = true;
    // Start Bit (DALI'de her zaman mantıksal 1)
    DALI_Write_Bit(self,1);
    // Data Bits (MSB First)
    for (int8_t i = bit_len - 1; i >= 0; i--) {
            DALI_Write_Bit(self,(data >> i) & 0x01);
        }
    Send_HIGH(self);
    _delay_us(self,DALI_STOP_TIME);
    self->is_sending = false;   
    return 1;
}

//-----------------------
void dali_send_search_address(DALI_t* self, uint32_t addr)
{
    // SEARCHADDRH, SEARCHADDRM, SEARCHADDRL komutları
    uint8_t high_byte = (addr >> 16) & 0xFF;
    uint8_t mid_byte = (addr >> 8) & 0xFF;
    uint8_t low_byte = addr & 0xFF;
    HAL_IWDG_Refresh(iwdg);

    address_send_impl(self, DALI_SEARCHADDRH | high_byte, 16);
    _delay_us(self,AU_CMD_TIME);
    address_send_impl(self, DALI_SEARCHADDRM | mid_byte, 16);
    _delay_us(self,AU_CMD_TIME);
    address_send_impl(self, DALI_SEARCHADDRL | low_byte, 16);
    _delay_us(self,AU_CMD_TIME);
}

bool dali_send_compare(DALI_t* self, uint8_t type)
{
    HAL_IWDG_Refresh(iwdg);
    self->is_loopback = true;
    int ack = -1;
    if (type==0) ack = query_imp(self,DALI_COMPARE,16,QUERY_TIME);
    if (type==1) ack = address_query_impl(self,DALI_COMPARE,16,QUERY_TIME);
    self->is_loopback = false; 
    _delay_us(self,AU_CMD_TIME);  
    if (ack==0xFF || ack==0xFE)  return true;
    return false;
}


bool dali_binary_search_device(DALI_t* self, uint32_t *adr)
{
    uint32_t low = 0;
    uint32_t high = 0xFFFFFF;
    uint32_t mid;
    HAL_IWDG_Refresh(iwdg);
   
    // 1. ÖN KONTROL: Hatta cevap veren biri var mı?
        dali_send_search_address(self, 0xFFFFFF);
        if (!dali_send_compare(self,1)) {
            //led_status(self,0);
            return false; // Kimse cevap vermiyor, boşuna arama yapma.
            }

    // 2. 24-bit ikili arama
    for (int i = 0; i < 24; i++) {
        HAL_IWDG_Refresh(iwdg);
        mid = low + (high - low) / 2;
        //led_status(self,1);
        dali_send_search_address(self, mid);
        //led_status(self,0);
        // COMPARE komutu (0xFE cevabı gelirse true döner)
        if (dali_send_compare(self,1)) {
            high = mid; // Cevap veren cihaz bu değerden küçük veya eşit
        } else {
            low = mid + 1; // Cevap veren cihaz bu değerden kesinlikle büyük
        }               
    }
    
    // 3. FİNAL DOĞRULAMA
    // Döngü bittiğinde low ve high eşitlenir. 
    // Bu değerin gerçekten bir cihaza ait olduğunu son kez teyit et.
    dali_send_search_address(self, low);
    if (dali_send_compare(self,1)) {
        *adr = low;
        return true;
    }
    return false;
}

//-----------------------
// Yeni yardımcı fonksiyon: Belirli bir aralıkta hızlı tarama
bool dali_fast_search(DALI_t* self, uint32_t start_low, uint32_t start_high, uint32_t *found_adr) {
    uint32_t low = start_low;
    uint32_t high = start_high;
    uint32_t mid;
    HAL_IWDG_Refresh(iwdg);

    // Bu aralıkta kimse var mı? (Hızlı kontrol)
    dali_send_search_address(self, high);
    if (!dali_send_compare(self, 1)) return false;

    // Sadece gerekli bit sayısı kadar döngü (Örn: 0-255 arası ise 8 adım)
    while (low < high) {
        mid = low + (high - low) / 2;
        dali_send_search_address(self, mid);
        if (dali_send_compare(self, 1)) {
            high = mid;
        } else {
            low = mid + 1;
        }
    }
    *found_adr = low;
    return true;
}

static int program_short_address(DALI_t* self,uint32_t searchAddr,uint8_t Atanacak_Adres)
{
    uint8_t count=0;
    int ack = -1;
    uint8_t adr = (Atanacak_Adres<<1)|1;

    do {
        HAL_IWDG_Refresh(iwdg);
        //Search adresi tekrar göndererek cihazı işaretle
        dali_send_search_address(self, searchAddr);
        _delay_us(self, AU_CMD_TIME);
        //Adresi gönder
        uint16_t cmm = DALI_PROG_SHORT_ADDR|adr;
        self->send(self, cmm, 16); 
        _delay_us(self, AU_CMD_TIME);
        //Onaylattır
        self->is_loopback = true;
        cmm = DALI_QUERY_SHORT_ADDR|adr;
        ack = address_query_impl(self,cmm,16,QUERY_TIME);
        self->is_loopback = false; 
        _delay_us(self, AU_CMD_TIME);
        if (ack>-1) break;
        count++;
    } while (count<3);
    return ack;
}

static void rand_addr_impl(DALI_t* self, uint8_t selector, DALI_AutoCallback_t cb)
{
    uint32_t searchAddr = 0;
    uint32_t lastFound = 0;
    bool has_previous_device = false;
    uint8_t Atanacak_Adres = 0xFF;

    // 1. Hazırlık ve Modu Kilitleme
    self->addressing_flag = true;
    self->is_loopback = false; // Kendi yankımızı okumayalım

    if (cb != NULL) cb(self->channel, 0x00, 0, NULL);
    
    // 2. Başlangıç Sekansı
    self->send(self, DALI_TERMINATE, 16);
    HAL_Delay(50);

    uint8_t sel =0xFF;
    if (selector==1) sel = 0xFF; //Tüm cihazlar
    if (selector==2) sel = 0x00; //Adressizler
    if (selector==3) sel = 0xFF; //Buraya adresi degişecek cihazın adresi gelecek

    // Initialise (100ms içinde çift gönderim kuralı)
    uint16_t initCmd = DALI_INITIALISE | sel;
    self->double_send(self, initCmd, 16);
    HAL_Delay(50);

    // Randomise (Zarları atıyoruz)
    self->double_send(self, DALI_RANDOMISE, 16);
    HAL_Delay(100); // Balastların ID üretmesi için süre tanı

    // 3. Ana Arama Döngüsü
    while (1) 
    {
        bool found = false;
        HAL_IWDG_Refresh(iwdg);

        // --- HIZLI ARAMA STRATEJİSİ ---
        // Eğer bir cihaz bulduysak, bir sonrakini +512 aralığında ara (Hızlı Mod)
        if (has_previous_device && lastFound < 0xFFFFFE) 
        {
            uint32_t fast_high = (lastFound + 512 > 0xFFFFFF) ? 0xFFFFFF : lastFound + 512;
            found = dali_fast_search(self, lastFound + 1, fast_high, &searchAddr);
        }

        // Hızlı modda bulunamadıysa veya ilk cihaz ise tam 24-bit tara
        if (!found) 
        {
            found = dali_binary_search_device(self, &searchAddr);
        }

        // 4. Cihaz Bulundu mu?
        if (found) 
        {
            //return;
            // Geri bildirim (Log/UI güncelleme için)
            Atanacak_Adres =0xFF;
            if (cb != NULL) cb(self->channel, searchAddr, 1, &Atanacak_Adres);

            // Cihazı "Seçili" hale getir ve WITHDRAW et
            // (Arama zaten searchAddr'de bittiği için tekrar set etmeye gerek olmayabilir 
            // ama garanti olması için son adresi basıyoruz)
            //dali_send_search_address(self, searchAddr);
            //_delay_us(self, AU_CMD_TIME);

            if (program_short_address(self,searchAddr,Atanacak_Adres)>-1) {
               self->send(self, DALI_WITHDRAW, 16);
               _delay_us(self, AU_CMD_TIME);
               cb(self->channel, searchAddr, 8, NULL);                 
            } else {
               cb(self->channel, searchAddr, 9, NULL); 
               self->send(self, DALI_WITHDRAW, 16);
               _delay_us(self, AU_CMD_TIME);
            }
            lastFound = searchAddr;
            has_previous_device = true;
        } 
        else 
        {
            // Hatta artık cevap veren cihaz kalmadı (Toz duman dağıldı)
            break; 
        }
    }

    // 5. Kapanış
    self->send(self, DALI_TERMINATE, 16);
    self->is_loopback = true;     // Normal moda dön
    self->addressing_flag = false;
    if (cb != NULL) cb(self->channel, 0x00, 2, &Atanacak_Adres);
}

/* static void re_rand_addr_impl(DALI_t* self, uint8_t selector, DALI_AutoCallback_t cb, DALI_Address_t *Adresler)
{
    uint32_t searchAddr = 0;
    uint32_t lastFound = 0;
    bool has_previous_device = false;

    // 1. Hazırlık ve Modu Kilitleme
    self->addressing_flag = true;
    self->is_loopback = false; // Kendi yankımızı okumayalım
    
    // 2. Başlangıç Sekansı
    self->send(self, DALI_TERMINATE, 16);
    HAL_Delay(50);

    // Initialise (100ms içinde çift gönderim kuralı)
    uint16_t initCmd = DALI_INITIALISE | selector;
    self->double_send(self, initCmd, 16);
    HAL_Delay(50);

    //RANDOMIZE GONDERME
    // Randomise (Zarları atıyoruz)
    //self->double_send(self, DALI_RANDOMISE, 16);
    HAL_Delay(100); // Balastların ID üretmesi için süre tanı

    //Kayıtlı adresleri withdraw ile devre dışı bırak
    for (int i=0;i<128;i++) {
        HAL_IWDG_Refresh(iwdg);
        if (Adresler[i].random_addr!=0xFFFFFFFF && Adresler[i].channel==self->channel)
          {
             dali_send_search_address(self, Adresler[i].random_addr);
            _delay_us(self, AU_CMD_TIME);

            self->send(self, DALI_WITHDRAW, 16);
            _delay_us(self, AU_CMD_TIME);
            _delay_us(self, AU_CMD_TIME);
          }
    }

    HAL_Delay(100); 

    // 3. Ana Arama Döngüsü
    while (1) 
    {
        bool found = false;
        HAL_IWDG_Refresh(iwdg);

        // --- HIZLI ARAMA STRATEJİSİ ---
        // Eğer bir cihaz bulduysak, bir sonrakini +512 aralığında ara (Hızlı Mod)
        if (has_previous_device && lastFound < 0xFFFFFE) 
        {
            uint32_t fast_high = (lastFound + 512 > 0xFFFFFF) ? 0xFFFFFF : lastFound + 512;
            found = dali_fast_search(self, lastFound + 1, fast_high, &searchAddr);
        }

        // Hızlı modda bulunamadıysa veya ilk cihaz ise tam 24-bit tara
        if (!found) 
        {
            found = dali_binary_search_device(self, &searchAddr);
        }

        // 4. Cihaz Bulundu mu?
        if (found) 
        {
            // Geri bildirim (Log/UI güncelleme için)
            if (cb != NULL) cb(self->channel, searchAddr, 1);

            // Cihazı "Seçili" hale getir ve WITHDRAW et
            // (Arama zaten searchAddr'de bittiği için tekrar set etmeye gerek olmayabilir 
            // ama garanti olması için son adresi basıyoruz)
            dali_send_search_address(self, searchAddr);
            _delay_us(self, AU_CMD_TIME);

            self->send(self, DALI_WITHDRAW, 16);
            _delay_us(self, AU_CMD_TIME);

            lastFound = searchAddr;
            has_previous_device = true;
        } 
        else 
        {
            // Hatta artık cevap veren cihaz kalmadı (Toz duman dağıldı)
            break; 
        }
    }

    // 5. Kapanış
    self->send(self, DALI_TERMINATE, 16);
    self->is_loopback = true;     // Normal moda dön
    self->addressing_flag = false;
} */


static void search_addr_impl(DALI_t *self, DALI_SearchCallback_t cb)
{

    //Dali hattındaki cihazları bulur
    for (int adr=0;adr<64;adr++) {
        HAL_IWDG_Refresh(iwdg);
        uint32_t cmd =  (((adr<<1)|1) << 8)| QUERY_DEVICE_TYPE;
        int typ = query_imp(self,cmd,16,QUERY_TIME);
        if (typ<0) {
            typ = query_imp(self,cmd,16,QUERY_TIME);
                     }
        if (typ>-1) {
            HAL_IWDG_Refresh(iwdg);
            _delay_us(self,10000);
            cmd =  (((adr<<1)|1) << 8)| QUERY_EXT_DEVICE_TYPE;
            int etyp = query_imp(self,cmd,16,QUERY_TIME);
            if (etyp==-1) etyp = typ;
            if (etyp==0xFE) etyp = typ;
            if (etyp==0xFF) etyp = typ;
            //HML sorgulanıyor 
            HAL_IWDG_Refresh(iwdg);
            _delay_us(self,10000);
            int h = query_imp(self,(((adr<<1)|1) << 8)| QUERY_RAH,16,QUERY_TIME);
            _delay_us(self,10000); 
            int m = query_imp(self,(((adr<<1)|1) << 8)| QUERY_RAM,16,QUERY_TIME);
            _delay_us(self,10000);
            int l = query_imp(self,(((adr<<1)|1) << 8)| QUERY_RAL,16,QUERY_TIME);
            uint32_t ra = 0x00FFFFFF;
            if (h!=-1 || m!=-1 || l!=-1) {
                ra=(h<<16)| (m<<8) | (l);
            }
            HAL_IWDG_Refresh(iwdg);
            int ins = 0;
            if (typ==0x07 && etyp==0x0B) {
                //Buraya dikkat 24 bit sorgu
                _delay_us(self,10000);
                //Instance Adedini Sor
                cmd =  (((adr<<1)|1) << 16)| (0xFE<<8) | (0x35) ;
                ins = query_imp(self,cmd,24,QUERY_TIME);
                //Daha önce Tanımlanmış olan instancarı sil

            }
            
            if (cb!=NULL) {
                DALI_Address_t dadr = {
                    self->channel,
                    ra,
                    adr,
                    typ,
                    etyp,
                    ins
                };
                cb(self->channel,dadr);
            }
        }
        _delay_us(self,40000);
    }
}

// --- ANA INIT ---
void DALI_Init(DALI_t* self, 
               uint8_t channel,  
               DALI_Timer_t rxtim, 
               TIM_HandleTypeDef* delaytim, 
               DALI_Pin_t Rxpin,
               DALI_Pin_t Txpin,               
                 IRQn_Type uirq) {
    self->is_on = false;                
    self->channel = channel;
    self->rxTimer = rxtim;
    self->delayTimer = delaytim;
    self->Rx_Pin = Rxpin;
    self->Tx_Pin = Txpin;
    self->uart_irq = uirq;

    //Degişkenleri ilklendir
    self->is_reserved = false;
    self->is_loopback = true;
    self->hat_error_flag = false;
    self->hat_error_counter = 0;
    self->is_sending = false;
    self->tx_data = 0x0;
    self->error_callback = NULL;
    self->data_callback = NULL;
    self->Led_pin = NULL;
    self->rx_state = STATE_IDLE;
    self->bit_idx = 0;
    self->half_bit_counter = 0;
    self->rx_data = 0x0;
    self->query_flag = false;
    self->query_done_flag = false;
    self->addressing_flag = false;
    self->edge_count = 0;
    self->query_data = 0x0;
    self->query_bit = 0;

    // Procedure Handle'larını bağlıyoruz
    self->send = send_impl;
    self->bsend = bsend_impl;
    self->double_send = dsend_impl;
    self->random_address = rand_addr_impl;
    //self->re_random_address = re_rand_addr_impl;
    self->search_address = search_addr_impl;
    self->query = query_imp;
    self->addr_query = address_query_impl;
    self->capture_handle = capture_proc;
    self->timeout_handle = timeout_proc;
    self->send_bit_test = bit_test_proc;

    // Donanımı ayağa kaldır
    // 1. Gecikme Timer'ını başlat (Bloklayan delaylar için)
    HAL_TIM_Base_Start_IT(self->delayTimer);

    // 2. Önce flag'leri temizle (Eski kesmelerden kurtulmak için)
    __HAL_TIM_CLEAR_FLAG(self->rxTimer.tim, TIM_FLAG_UPDATE | TIM_FLAG_CC1);

    // 3. Input Capture Kesmesini Başlat (Bu aynı zamanda Timer'ı START yapar)
    HAL_TIM_IC_Start_IT(self->rxTimer.tim, self->rxTimer.chn);

    // 4. Timeout takibi için Update Kesmesini de aç
    __HAL_TIM_ENABLE_IT(self->rxTimer.tim, TIM_IT_UPDATE);

    srand(__HAL_TIM_GET_COUNTER(self->rxTimer.tim));
    
    Send_HIGH(self);
    _delay_us(self,50);
}

void DALI_Set_DataCallback( DALI_t* self, DALI_DataCallback_t cb)
{
    self->data_callback = cb;
}
void DALI_Set_ErrorCallback( DALI_t* self, DALI_ErrCallback_t cb)
{
    self->error_callback=cb;
}

void DALI_Set_loopback(DALI_t* self, uint8_t lp)
{
    self->is_loopback = (lp)?true:false;
}

void DALI_Set_reversed(DALI_t* self, uint8_t rv)
{
    self->is_reserved = (rv)?true:false;
}

void DALI_Set_LedPin( DALI_t* self, DALI_Pin_t *pn)
{
    self->Led_pin = pn;
}

void DALI_ON( DALI_t* self) {
    self->is_on = true;
   // self->hat_error_flag = false;
   // self->hat_error_counter = 100;
   // if (self->error_callback!=NULL) self->error_callback(self->channel,1);
}
void DALI_OFF( DALI_t* self) {
    self->is_on = false;
    /* self->hat_error_flag = false;
    self->hat_error_counter = 0;
    if (self->error_callback!=NULL) self->error_callback(self->channel,0); */
}

#define DELAY_TM 100

int assign_DTR0(DALI_t* self, uint8_t adr, uint8_t val)
{
    // DTR0 saklama komutu genellikle 0xA3 adres baytı ile gönderilir.
    // Ancak cihaz özelinde (adr<<1)|1 yapısı kullanılıyorsa ona göre güncellenmelidir.
    uint16_t store_cmd = (0xA3 << 8) | val; 
    uint16_t query_cmd = (adr << 8) | QUERY_DTR;
    uint8_t retry_count = 0;
    int rr0 = -1;

    do {
        // 1. DTR0 değerini gönder
        self->send(self, store_cmd, 16);
        
        // DALI hattının sakinleşmesi ve cihazın işlemesi için bekleme
        HAL_Delay(DELAY_TM); 

        // 2. DTR değerini geri sorgula (Doğrulama)
        rr0 = self->query(self, query_cmd, 16, QUERY_TIME);
        
        // Eğer okunan değer gönderilen değerle aynıysa başarıyla çık
        if (rr0 == val) {
            return 1;
        }

        retry_count++;
    } while (retry_count < 3); // En fazla 3 kez dene

    // Hiçbir denemede başarılı olamadıysa veya rr0 == -1 ise hata dön
    return -1;
}

void DALI_Read_Detail(DALI_t* self, uint8_t adr, uint8_t *val)
{   
    HAL_IWDG_Refresh(iwdg);
    uint16_t cm = (adr<<8)|0xA1; 
    val[0] = self->query(self,cm, (uint8_t)16, QUERY_TIME);
    HAL_Delay(DELAY_TM);
    cm = (adr<<8)|0xA2;
    val[1] = self->query(self,cm, (uint8_t)16, QUERY_TIME);
    HAL_Delay(DELAY_TM);
    val[2] = self->query(self,(adr<<8)|0xA3, (uint8_t)16, QUERY_TIME);
    HAL_Delay(DELAY_TM);
    HAL_IWDG_Refresh(iwdg);
    val[3] = self->query(self,(adr<<8)|0xA4, (uint8_t)16, QUERY_TIME);
    HAL_Delay(DELAY_TM);
    val[4] = self->query(self,(adr<<8)|0xA5, (uint8_t)16, QUERY_TIME);
    HAL_Delay(DELAY_TM);
    HAL_IWDG_Refresh(iwdg);
    val[5] = self->query(self,(adr<<8)|0xA8, (uint8_t)16, QUERY_TIME);
    HAL_Delay(DELAY_TM);
    val[6] = self->query(self,(adr<<8)|0x9A, (uint8_t)16, QUERY_TIME);

}

void DALI_SetGet_Scene(DALI_t* self, uint8_t adr,uint8_t scn, uint8_t val, uint8_t *ret){
    //DTR0 a Yaz
    if (assign_DTR0(self,adr,val)) {
        self->double_send(self,(adr<<8)|(0x40|scn),16);
        HAL_Delay(DELAY_TM);
    }
    *ret = self->query(self,(adr<<8)|(0xB0|scn), (uint8_t)16, QUERY_TIME);
}

void DALI_Read_Gurup(DALI_t* self, uint8_t adr, uint8_t *val) {
    val[0] = self->query(self,(adr<<8)|0xC0, (uint8_t)16, QUERY_TIME);
    HAL_Delay(DELAY_TM);
    val[1] = self->query(self,(adr<<8)|0xC1, (uint8_t)16, QUERY_TIME);
}

void DALI_Refresh(DALI_t* self, uint8_t adr, uint8_t *val) {
    //Read Grp0
    HAL_IWDG_Refresh(iwdg);
    val[0] = self->query(self,(adr<<8)|0xC0, (uint8_t)16, QUERY_TIME);
    HAL_Delay(DELAY_TM);
    //Read Gr1
    val[1] = self->query(self,(adr<<8)|0xC1, (uint8_t)16, QUERY_TIME);
    HAL_Delay(DELAY_TM);
    //Read Actual Level
    val[2] = self->query(self,(adr<<8)|0xA0, (uint8_t)16, QUERY_TIME);
}


void DALI_Set_efade(DALI_t* self, uint8_t adr,uint8_t cmm,uint8_t val,uint8_t *ret) {
    if (assign_DTR0(self,adr,val)) {
        self->double_send(self,(adr<<8)|0x30,16);
        HAL_Delay(DELAY_TM);
    }  
    *ret = self->query(self,(adr<<8)|(0xA8), (uint8_t)16, QUERY_TIME);
}

void DALI_Set_fade(DALI_t* self, uint8_t adr,uint8_t cmm,uint8_t val,uint8_t *ret) {
    uint8_t tm = val>>4; //Time 
    if (assign_DTR0(self,adr,tm)) {
        self->double_send(self,(adr<<8)|0x2E,16);
        HAL_Delay(DELAY_TM);
    }
    HAL_IWDG_Refresh(iwdg);
    HAL_Delay(DELAY_TM);
    tm = val&0x0F; //Rate 
    if (assign_DTR0(self,adr,tm)) {
        self->double_send(self,(adr<<8)|0x2F,16);
        HAL_Delay(DELAY_TM);
    }
    *ret = self->query(self,(adr<<8)|(0xA5), (uint8_t)16, QUERY_TIME);
}

void DALI_Set_Get(DALI_t* self, uint8_t adr,uint8_t cmm,uint8_t val,uint8_t *ret) {
    //DTR0 a Yaz
    uint16_t kk = (0xA3<<8)|val;
    self->send(self,kk,16);
    HAL_IWDG_Refresh(iwdg);
    HAL_Delay(DELAY_TM);
    //DTR0 ı sorgula
    uint8_t qcmd = 0x00; 
    if (cmm==0x2B) qcmd = 0xA2; //komut set min level ise Query min level
    if (cmm==0x2A) qcmd = 0xA1; //komut set max level ise Query max level
    if (cmm==0x2C) qcmd = 0xA4; //komut set system power level ise Query system power level
    if (cmm==0x2D) qcmd = 0xA3; //komut set power on level ise Query power on level

    *ret = 0x00;
    uint8_t zz = self->query(self,(adr<<8)|0x98, (uint8_t)16, QUERY_TIME);
    if (val==zz) {
        //DTR0 a yazdık Komutu gönderecegiz
        self->double_send(self,(adr<<8)|cmm,16);
        HAL_Delay(DELAY_TM);
        bool cik = true;
        uint8_t count = 0;
        do {
            count++;            
            *ret = self->query(self,(adr<<8)|(qcmd), (uint8_t)16, QUERY_TIME);
            if (*ret!=val) *ret = self->query(self,(adr<<8)|(qcmd), (uint8_t)16, QUERY_TIME); 
            if (*ret==val) cik=false;
            if (count>3) cik=false;
        } while(cik);
    }
}

#define DELAY_CM 100
int color_query(DALI_t* self, uint8_t adr, uint8_t ist)
{
    uint16_t kk = (0xA3<<8)|ist;
    self->send(self,kk,16);
    HAL_Delay(DELAY_CM);
    int rr0=-1;
    rr0 = self->query(self,(adr<<8)|0x98, (uint8_t)16, QUERY_TIME);
    if (rr0==-1) return -1;
    HAL_Delay(DELAY_CM);
    rr0 = self->query(self,(adr<<8)|0xFA, (uint8_t)16, QUERY_TIME);
    if (rr0==-1) return -1;
    return (uint8_t)rr0;
}

void DALI_getCOLOR(DALI_t* self, uint8_t adr, uint8_t *val) {
    int rt = color_query(self,adr,201);
    if (rt==-1) rt = color_query(self,adr,201);
    if (rt==-1) return;
    val[0] = (uint8_t)rt;

    rt = color_query(self,adr,202);
    if (rt==-1) rt = color_query(self,adr,202);
    if (rt==-1) return;
    val[1] = (uint8_t)rt;

    rt = color_query(self,adr,203);
    if (rt==-1) rt = color_query(self,adr,203);
    if (rt==-1) return;
    val[2] = (uint8_t)rt;

    rt = color_query(self,adr,204);
    if (rt==-1) rt = color_query(self,adr,204);
    if (rt==-1) return;
    val[3] = (uint8_t)rt;

    rt = color_query(self,adr,205);
    if (rt==-1) rt = color_query(self,adr,205);
    if (rt==-1) return;
    val[4] = (uint8_t)rt;

    rt = color_query(self,adr,206);
    if (rt==-1) rt = color_query(self,adr,206);
    if (rt==-1) return;
    val[5] = (uint8_t)rt;

}


typedef int (*DTR_Func)(DALI_t *, uint8_t, uint8_t);

// KULLANILMIYOR — hiçbir yerden çağrılmıyor (ölü kod, 24-bit çerçeve
// kullanıyor). Gerçekte kullanılan DTR0 yazma fonksiyonu assign_DTR0'dır
// (16-bit, aşağıda). İsimleri birbirine çok benzediği için karışıklığa yol
// açtı, bu yüzden bilerek siliniyor gibi durmasın diye buraya not düşüldü.
uint8_t set_DTR0(DALI_t* self, uint8_t adr, uint8_t val)
{
    uint32_t cmd = ((0xC1) << 16)| (0x30<<8) | (val);
    self->send(self,cmd,24);
    HAL_Delay(DELAY_TM);
    //DTR0 ı sorgula
    cmd = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x36);
    uint8_t zz = self->query(self,cmd,24,QUERY_TIME);
    return zz;
}

int assign_DTR1(DALI_t* self, uint8_t adr, uint8_t val)
{
    uint16_t kk = (0xC3<<8)|val;
    self->send(self,kk,16);     
    HAL_Delay(DELAY_TM); 
    int rr0 = self->query(self,(adr<<8)|0x9C, (uint8_t)16, QUERY_TIME);
    if (rr0==-1) return -1;
    if (rr0!=val) return -1;
    return 1;
}

int assign_DTR2(DALI_t* self, uint8_t adr, uint8_t val)
{
    uint16_t kk = (0xC5<<8)|val;
    self->send(self,kk,16);     
    HAL_Delay(DELAY_TM); 
    int rr0 = self->query(self,(adr<<8)|0x9D, (uint8_t)16, QUERY_TIME);
    if (rr0==-1) return -1;
    if (rr0!=val) return -1;
    return 1;
}

int safe_assign(DTR_Func func, void* self, uint16_t adr, uint8_t val) {
    if (func(self, adr, val) < 1) 
      if (func(self, adr, val) < 1) 
        if (func(self, adr, val) < 1) 
          if (func(self, adr, val) < 1)  return -1;
    return 1;
}

void DALI_setCOLOR(DALI_t* self, uint8_t adr, uint8_t *par, uint8_t *val) {

   //RGB yi DTR0..DTR2 ye koy

   memcpy(val, par, 9);
   uint8_t type = par[6];
   
   if (type==0 ) //RGB veya Hem RGB Hem WAF ise
   {
    uint8_t retry = 0;
    int rr9 = -1;
    do {
        HAL_IWDG_Refresh(iwdg);
        if (safe_assign(assign_DTR0, self, adr, par[0]) < 0) return;
        HAL_Delay(DELAY_TM);

        if (safe_assign(assign_DTR1, self, adr, par[1]) < 0) return;
        HAL_Delay(DELAY_TM);

        if (safe_assign(assign_DTR2, self, adr, par[2]) < 0) return;
        HAL_Delay(DELAY_TM); 

        //Bu komut gitmeden önce Enable device type 8 komutu gönderilmeli 
        uint16_t kk = (adr<<8)|0xEB;
        self->double_send(self,kk,16); 
        HAL_Delay(DELAY_TM); 

        // Doğrulama: DTR0 hâlâ az önce yazdığımız R değerini mi tutuyor?
        // (Eskiden sabit 0x55 bekleniyordu — bu bir DALI-209 kuralı değil,
        // spec'e uygun bir DT8 cihazı 0x98'e DTR0'ın gerçek içeriğini
        // döner, "0x55 = başarılı" diye bir sözleşme yok; bu yüzden gerçek
        // cihazlarda doğrulama hep "başarısız" sayılıp 3 kez tekrarlanıyordu.)
        rr9 = self->query(self,(adr<<8)|0x98, (uint8_t)16, QUERY_TIME);
        if (rr9==par[0]) break;
        retry++;
    } while (rr9 != par[0] && retry < 3);
   }

   if (type==1 ) // WAF ise
   {
    uint8_t retry = 0;
    int rr9 = -1;
    do {
        if (safe_assign(assign_DTR0, self, adr, par[3]) < 0) return;
        HAL_Delay(DELAY_TM);

        if (safe_assign(assign_DTR1, self, adr, par[4]) < 0) return;
        HAL_Delay(DELAY_TM);

        if (safe_assign(assign_DTR2, self, adr, par[5]) < 0) return;
        HAL_Delay(DELAY_TM); 

        //Bu komut gitmeden önce Enable device type 8 komutu gönderilmeli 
        uint16_t kk = (adr<<8)|0xEC;
        self->double_send(self,kk,16); 
        HAL_Delay(DELAY_TM); 

        rr9 = self->query(self,(adr<<8)|0x98, (uint8_t)16, QUERY_TIME);
        if (rr9==par[3]) break;
        retry++;
    } while (rr9 != par[3] && retry < 3);
   }


}

void DALI_getCHANNEL(DALI_t* self, uint8_t adr, uint8_t *val)
{
    // QUERY COLOUR VALUE CAPABILITIES (0xF9) — doğrudan cevap veren bir
    // sorgu, DTR0 üzerinden dolaylı okumaya gerek yok. Eskiden burada DTR0'a
    // 0 yazılıp aynı 0x98 (QUERY CONTENT DTR0) sorgusu iki kez gönderiliyordu;
    // bu yapısal olarak her zaman 0 dönerdi (0xF9 hiç sorulmuyordu).
    *val = 0;
    int zz = self->query(self,(adr<<8)|0xF9, (uint8_t)16, QUERY_TIME);
    if (zz != -1) *val = (uint8_t)zz;
}

#define SBEKLE 20000

void DALI_instance_search(DALI_t *self, uint8_t adr, DALI_InstanceSearchCallback_t inscb)
{
    int32_t cmd = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x35) ;
    int8_t ins = self->query(self,cmd,24,QUERY_TIME);            
    _delay_us(self,SBEKLE);
    if (ins==-1) ins = self->query(self,cmd,24,QUERY_TIME); 

    if (ins>-1 && ins<16) {
        HAL_IWDG_Refresh(iwdg);
        uint8_t ins_tp = 0xFF;
        for (int i=0;i<ins;i++) {
            HAL_IWDG_Refresh(iwdg);
            cmd = (((adr<<1)|1) << 16)| (i<<8) | (0x80) ;
            ins_tp = self->query(self,cmd,24,QUERY_TIME);
            DALI_Instance_t inst = {};
            inst.channel = self->channel;
            inst.ins_id = i;
            inst.short_addr = adr;
            inst.type = ins_tp;
            _delay_us(self,SBEKLE);
            cmd = (((adr<<1)|1) << 16)| (i<<8) | (0x86) ;
            uint8_t ins_act = self->query(self,cmd,24,QUERY_TIME);
            inst.active = (ins_act==0x01)?1:0;

            if (inscb!=NULL) inscb(self->channel,inst);
            _delay_us(self,SBEKLE); 
        }  
    }
}

void DALI_channel_search(DALI_t *self, DALI_SearchCallback_t cb, DALI_InstanceSearchCallback_t inscb)
{
    _delay_us(self,SBEKLE); 

    for (int adr=0;adr<64;adr++) {

        HAL_IWDG_Refresh(iwdg);
        uint32_t cmd =  (((adr<<1)|1) << 8)| QUERY_DEVICE_TYPE;
        int typ = self->query(self,cmd,16,QUERY_TIME);
        if (typ<0 || typ==255) {
            typ = self->query(self,cmd,16,QUERY_TIME);
                     }
        //if (adr==10 || adr==11 || adr==12 || adr==13 || adr==14 ) {
        //    HAL_IWDG_Refresh(iwdg);
        //}             
        
        if (typ==255)  typ=0x06;           
                     
        if (typ>-1) {
            _delay_us(self,SBEKLE);
            cmd =  (((adr<<1)|1) << 8)| QUERY_EXT_DEVICE_TYPE;
            int etyp = self->query(self,cmd,16,QUERY_TIME);
            if (etyp<0) {
                _delay_us(self,SBEKLE);
                etyp = self->query(self,cmd,16,QUERY_TIME);
            }
            if (etyp<0) {
                _delay_us(self,SBEKLE);
                etyp = self->query(self,cmd,16,QUERY_TIME);
            }

            if (etyp<0)
                 etyp = typ;
            if (etyp==0xFE)
                 etyp = typ;
            if (etyp==0xFF) etyp = typ;
            //HML sorgulanıyor
            _delay_us(self,SBEKLE);
            int h = self->query(self,(((adr<<1)|1) << 8)| QUERY_RAH,16,QUERY_TIME);
            _delay_us(self,SBEKLE);
            int m = self->query(self,(((adr<<1)|1) << 8)| QUERY_RAM,16,QUERY_TIME);
            _delay_us(self,SBEKLE);
            int l = self->query(self,(((adr<<1)|1) << 8)| QUERY_RAL,16,QUERY_TIME);
            uint32_t ra = 0x00FFFFFF;
            if (h>=0 && m>=0 && l>=0) {
                ra = ((uint32_t)h<<16) | ((uint32_t)m<<8) | (uint32_t)l;
            }
            HAL_IWDG_Refresh(iwdg);
            int ins = 0;
            if (typ==0x07 && etyp==0x0B) {
                //Buraya dikkat 24 bit sorgu
                _delay_us(self,SBEKLE);
                //Instance Adedini Sor
                cmd = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x35) ;
                ins = self->query(self,cmd,24,QUERY_TIME);
                if (ins<0) ins = 0; // sorgu başarısız: "instance yok" say, uint8_t alana taşmasın
                //Daha önce Tanımlanmış olan instancarı sil
                 _delay_us(self,SBEKLE);
                if (ins>-1 && ins<16) {
                    uint8_t ins_tp = 0xFF;
                    for (int i=0;i<ins;i++) {
                         cmd = (((adr<<1)|1) << 16)| (i<<8) | (0x80) ;
                        ins_tp = self->query(self,cmd,24,QUERY_TIME);
                        DALI_Instance_t inst = {};
                        inst.channel = self->channel;
                        inst.ins_id = i;
                        inst.short_addr = adr;
                        inst.type = ins_tp;
                        _delay_us(self,SBEKLE);
                        cmd = (((adr<<1)|1) << 16)| (i<<8) | (0x86) ;
                        uint8_t ins_act = self->query(self,cmd,24,QUERY_TIME);
                        inst.active = (ins_act==0x01)?1:0;

                        if (inscb!=NULL) inscb(self->channel,inst);
                        _delay_us(self,SBEKLE); 
                    }      
                } 
            }
            
            if (cb!=NULL) {
                DALI_Address_t dadr = {
                    self->channel,
                    ra,
                    adr,
                    typ,
                    etyp,
                    ins
                };
                cb(self->channel,dadr);
            }
        }
        HAL_IWDG_Refresh(iwdg);
        _delay_us(self,40000);
    }
    _delay_us(self,SBEKLE); 
}



uint8_t set_query(DALI_t* self, uint32_t cmd1, uint32_t cmd2)
{
    self->send(self,cmd1,24);
    HAL_Delay(DELAY_TM);
    uint8_t zz = self->query(self,cmd2,24,QUERY_TIME);

    return zz;
}


void DALI_setFILTER(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *val)
{
    uint8_t adr = par[0];
    uint8_t ins = par[1];
    uint8_t deg = par[2];

    uint32_t cmd1=0, cmd2=0;
    cmd1 = ((0xC1) << 16)| (0x30<<8) | (deg); //Set dtr
    cmd2 = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x36); //Query dtr
   
    if (set_query(self,cmd1,cmd2)!=deg)
      if (set_query(self,cmd1,cmd2)!=deg)
        if (set_query(self,cmd1,cmd2)!=deg) return;

    HAL_Delay(DELAY_TM);
    
    cmd1 = (((adr<<1)|1) << 16)| (ins<<8) | (0x68); //Set filter
    cmd2 = (((adr<<1)|1) << 16)| (ins<<8) | (0x90); //Query filter 
    if (set_query(self,cmd1,cmd2)!=deg)
      if (set_query(self,cmd1,cmd2)!=deg)
        if (set_query(self,cmd1,cmd2)!=deg) return;

    *val = 1;           
}

void DALI_getTIMER(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *val)
{
    uint8_t adr = par[0];
    uint8_t ins = par[1];

    uint32_t cmd = (((adr<<1)|1) << 16)| (ins<<8) | (0x0A); //Get Short
    val[0] = self->query(self,cmd,24,QUERY_TIME);
    HAL_Delay(DELAY_TM);

    cmd = (((adr<<1)|1) << 16)| (ins<<8) | (0x0E); //Get Long
    val[1] = self->query(self,cmd,24,QUERY_TIME);
    HAL_Delay(DELAY_TM);

    cmd = (((adr<<1)|1) << 16)| (ins<<8) | (0x0F); //Get Stuck
    val[2] = self->query(self,cmd,24,QUERY_TIME);         
}

void DALI_setTIMER(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *val)
{

    uint8_t adr = par[0];
    uint8_t ins = par[1];
    
    uint8_t sh = par[2];
    uint8_t lg = par[3];
    uint8_t st = par[4];

    *val = 0;


    uint32_t cmd1=0, cmd2=0;
    cmd1 = ((0xC1) << 16)| (0x30<<8) | (sh); //Set dtr
    cmd2 = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x36); //Query dtr
    if (set_query(self,cmd1,cmd2)!=sh)
      if (set_query(self,cmd1,cmd2)!=sh)
        if (set_query(self,cmd1,cmd2)!=sh) return;

    HAL_Delay(DELAY_TM);

    cmd1 = (((adr<<1)|1) << 16)| (ins<<8) | (0x00); //Set short
    cmd2 = (((adr<<1)|1) << 16)| (ins<<8) | (0x0A); //Query short
    if (set_query(self,cmd1,cmd2)!=sh)
      if (set_query(self,cmd1,cmd2)!=sh)
        if (set_query(self,cmd1,cmd2)!=sh) return;
    HAL_Delay(DELAY_TM);
    //----------------
    cmd1 = ((0xC1) << 16)| (0x30<<8) | (lg); //Set dtr
    cmd2 = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x36); //Query dtr
    if (set_query(self,cmd1,cmd2)!=lg)
      if (set_query(self,cmd1,cmd2)!=lg)
        if (set_query(self,cmd1,cmd2)!=lg) return;

    HAL_Delay(DELAY_TM);

    cmd1 = (((adr<<1)|1) << 16)| (ins<<8) | (0x02); //Set long
    cmd2 = (((adr<<1)|1) << 16)| (ins<<8) | (0x0E); //Query long
    if (set_query(self,cmd1,cmd2)!=lg)
      if (set_query(self,cmd1,cmd2)!=lg)
        if (set_query(self,cmd1,cmd2)!=lg) return;
    HAL_Delay(DELAY_TM);
    //----------------
    cmd1 = ((0xC1) << 16)| (0x30<<8) | (st); //Set dtr
    cmd2 = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x36); //Query dtr
    if (set_query(self,cmd1,cmd2)!=st)
      if (set_query(self,cmd1,cmd2)!=st)
        if (set_query(self,cmd1,cmd2)!=st) return;

    HAL_Delay(DELAY_TM);

    cmd1 = (((adr<<1)|1) << 16)| (ins<<8) | (0x03); //Set stuck
    cmd2 = (((adr<<1)|1) << 16)| (ins<<8) | (0x0F); //Query long
    if (set_query(self,cmd1,cmd2)!=st)
      if (set_query(self,cmd1,cmd2)!=st)
        if (set_query(self,cmd1,cmd2)!=st) return;

    *val = 1;

}

// PIR 303 SET_GROUP0/1/2 (0x64/0x65/0x66) -- Anahtar'ın mode 1 (lokal
// kontrol) davranışını (hedef tipi/aksiyon/hedef adresi) tek seferde
// yazar. DALI_setTIMER ile aynı desen: her alan için önce DTR0 set edilip
// query ile doğrulanır, sonra asıl SET_GROUPx komutu gönderilip yine
// query ile doğrulanır.
void DALI_setGROUPS(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *val)
{
    uint8_t adr = par[0];
    uint8_t ins = par[1];

    uint8_t g0 = par[2];
    uint8_t g1 = par[3];
    uint8_t g2 = par[4];

    *val = 0;

    uint32_t cmd1=0, cmd2=0;
    cmd1 = ((0xC1) << 16)| (0x30<<8) | (g0); //Set dtr
    cmd2 = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x36); //Query dtr
    if (set_query(self,cmd1,cmd2)!=g0)
      if (set_query(self,cmd1,cmd2)!=g0)
        if (set_query(self,cmd1,cmd2)!=g0) return;

    HAL_Delay(DELAY_TM);

    cmd1 = (((adr<<1)|1) << 16)| (ins<<8) | (0x64); //Set group0
    cmd2 = (((adr<<1)|1) << 16)| (ins<<8) | (0x88); //Query group0
    if (set_query(self,cmd1,cmd2)!=g0)
      if (set_query(self,cmd1,cmd2)!=g0)
        if (set_query(self,cmd1,cmd2)!=g0) return;
    HAL_Delay(DELAY_TM);
    //----------------
    cmd1 = ((0xC1) << 16)| (0x30<<8) | (g1); //Set dtr
    cmd2 = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x36); //Query dtr
    if (set_query(self,cmd1,cmd2)!=g1)
      if (set_query(self,cmd1,cmd2)!=g1)
        if (set_query(self,cmd1,cmd2)!=g1) return;

    HAL_Delay(DELAY_TM);

    cmd1 = (((adr<<1)|1) << 16)| (ins<<8) | (0x65); //Set group1
    cmd2 = (((adr<<1)|1) << 16)| (ins<<8) | (0x89); //Query group1
    if (set_query(self,cmd1,cmd2)!=g1)
      if (set_query(self,cmd1,cmd2)!=g1)
        if (set_query(self,cmd1,cmd2)!=g1) return;
    HAL_Delay(DELAY_TM);
    //----------------
    cmd1 = ((0xC1) << 16)| (0x30<<8) | (g2); //Set dtr
    cmd2 = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x36); //Query dtr
    if (set_query(self,cmd1,cmd2)!=g2)
      if (set_query(self,cmd1,cmd2)!=g2)
        if (set_query(self,cmd1,cmd2)!=g2) return;

    HAL_Delay(DELAY_TM);

    cmd1 = (((adr<<1)|1) << 16)| (ins<<8) | (0x66); //Set group2
    cmd2 = (((adr<<1)|1) << 16)| (ins<<8) | (0x8A); //Query group2
    if (set_query(self,cmd1,cmd2)!=g2)
      if (set_query(self,cmd1,cmd2)!=g2)
        if (set_query(self,cmd1,cmd2)!=g2) return;

    *val = 1;
}

void DALI_setMODE(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *val)
{
    uint8_t adr = par[0];
    uint8_t deg = par[1];

    uint32_t cmd1=0, cmd2=0;
    cmd1 = ((0xC1) << 16)| (0x30<<8) | (deg); //Set dtr
    cmd2 = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x36); //Query dtr
   
    if (set_query(self,cmd1,cmd2)!=deg)
      if (set_query(self,cmd1,cmd2)!=deg)
        if (set_query(self,cmd1,cmd2)!=deg) return;

    HAL_Delay(DELAY_TM);
    
    cmd1 = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x18); //Set Operating Mode
    cmd2 = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x3E); //Query Operating Mode
    if (set_query(self,cmd1,cmd2)!=deg)
      if (set_query(self,cmd1,cmd2)!=deg)
        if (set_query(self,cmd1,cmd2)!=deg) return;

    *val = 1;           
}

void DALI_putDEV(DALI_t* self, uint8_t kanal, uint8_t *par)
{
    uint8_t adr = par[0];
    uint32_t cmd = (((adr<<1)|1) << 16)| (0xFE<<8) | (0x21);
    self->send(self,cmd,24);
}

/* void DALI_setgetINSTANCE(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *ret){
    uint8_t adr = par[0];
    uint8_t ins = par[1];
    uint8_t onoff = par[2];

    uint32_t cmm = 0xFFFF;
    //Instance Active/Passive Komutu Gönder

    if (onoff==1) cmm=(((adr<<1)|1) << 16)| (ins<<8) | (0x62) ; 
    if (onoff==0) cmm=(((adr<<1)|1) << 16)| (ins<<8) | (0x63) ; 
    self->send(self,cmm,24);
    HAL_Delay(DELAY_TM);
    cmm = (((adr<<1)|1) << 16)| (ins<<8) | (0x86) ;
    int pp = self->query(self,cmm,24,QUERY_TIME);


    *ret = pp;
    if (pp<0 || pp>1) *ret = 0;    
} */

void DALI_setgetINSTANCE(DALI_t* self, uint8_t kanal, uint8_t *par, uint8_t *ret){
    uint8_t adr = par[0];
    uint8_t ins = par[1];
    uint8_t onoff = par[2];

    uint32_t cmm = 0xFFFF;
    
    // Döngü için gerekli kontrol değişkenleri
    uint8_t retry_count = 0;
    int pp = -1;  
        // Instance Active/Passive Komutu Gönder
        if (onoff == 1) cmm = (((adr << 1) | 1) << 16) | (ins << 8) | (0x62); 
        if (onoff == 0) cmm = (((adr << 1) | 1) << 16) | (ins << 8) | (0x63); 
        
        do {
            self->send(self, cmm, 24);
            HAL_Delay(DELAY_TM);        
            // Durumu sorgula (Query)
            cmm = (((adr << 1) | 1) << 16) | (ins << 8) | (0x86);
            pp = self->query(self, cmm, 24, QUERY_TIME);
            retry_count++;
            // Eğer pp, hedeflenen onoff değerine eşitse döngüden hemen çık
            if (pp == onoff) {
                break;
            }
            HAL_Delay(DELAY_TM);   
           } while (retry_count < 3); // Eşleşme sağlanamazsa en fazla 3 kez dene

    // Geri dönüş değerini ata
    *ret = pp;   
    // Eğer 3 deneme sonunda da hatalı/geçersiz bir yanıt kaldıysa ret değerini güvenli hale getir
    if (pp < 0 || pp > 1) {
        *ret = 0;    
    }
}



void DALI_getStatus(DALI_t* self, uint16_t comm, int *par) {
    int pp = -1;
    uint8_t retryCount = 0;
    do {
        pp = self->query(self, comm, (uint8_t)16, QUERY_TIME);
        if (pp >= 0) break;
        retryCount++;
        if (retryCount < 2) HAL_Delay(10);
    } while (pp < 0 && retryCount < 3);
 //   HAL_Delay(10);
    *par = pp;
}
