

#include "json_tool.c"
#include "stm32g0xx_hal.h"
#include "stm32g0xx_hal_gpio.h"

// DALI hatlarını diziye koyuyoruz
DALI_t* dali_bus[] = { &dali1, &dali2, &dali3 };

DALI_t *choice_channel(void)
{
    if (query_param.kanal==1) return &dali1;
    if (query_param.kanal==2) return &dali2;
    if (query_param.kanal==3) return &dali3;
    return NULL;
}



void send_dali_cmd(uint8_t chn, uint32_t cmd, uint8_t bit, uint8_t dbl) {
    // Toplam gönderim sayısını belirle (dbl > 0 ise 2 kez, değilse 1 kez)
    uint8_t repeat = (dbl > 0) ? 2 : 1;

    for (uint8_t i = 0; i < repeat; i++) {
        // Her denemede kanalları kontrol et
        for (uint8_t b = 0; b < 3; b++) {
            // chn == b+1 (spesifik kanal) veya chn > 3 (tüm kanallar)
            if (chn == (b + 1) || chn > 3) {
                dali_bus[b]->send(dali_bus[b], cmd, bit);
                HAL_Delay(5);
            }
        }

        // Eğer dbl varsa ve ilk gönderim bittiyse bekle
        if (repeat > 1 && i == 0) {
            HAL_Delay(30);
        }
    }
}

void command_485process(char * data)
{
    HAL_IWDG_Refresh(&hiwdg);
    cJSON *rcv_json = cJSON_Parse(data);
    if (rcv_json != NULL) {
        char *command = (char *)calloc(1,25);    
        JSON_getstring(rcv_json,"com", command,25);
        if (strcmp(command,"role")==0 || strcmp(command,"tus")==0) {
            printf("%s&\r\n",data);
        }

        // ROLE1'in "rl1_" önekli tüm komutları: içeriğine bakmadan olduğu
        // gibi ESP32'ye ilet. Yeni bir rl1_ komutu eklemek burada değişiklik
        // gerektirmez.
        if (strncmp(command,"rl1_",4)==0) {
            printf("%s&\r\n",data);
        }

        if (strcmp(command,"pong")==0) {
            uint8_t id=0;
            JSON_getint(rcv_json,"id",&id);
            cJSON *root = cJSON_CreateObject();
            cJSON_AddStringToObject(root, "com", "response");
            cJSON_AddNumberToObject(root,"A0",id);
            char *data1 = cJSON_PrintUnformatted(root);
            printf("%s&\r\n",data1);
            free(data1);
            cJSON_Delete(root);
        }


        if (strcmp(command,"adres")==0) {
            uint8_t id=0, fout=0, fin=0;
            JSON_getint(rcv_json,"id",&id);
            JSON_getint(rcv_json,"fout",&fout);
            JSON_getint(rcv_json,"fin",&fin);

            cJSON *root = cJSON_CreateObject();
            cJSON_AddStringToObject(root, "com", "response");
            cJSON_AddNumberToObject(root,"A0",id);
            cJSON_AddNumberToObject(root,"A1",fout);
            cJSON_AddNumberToObject(root,"A2",fin);
            char *data1 = cJSON_PrintUnformatted(root);
            printf("%s&\r\n",data1);
            free(data1);
            cJSON_Delete(root);
        }

        free(command);
    }
    cJSON_Delete(rcv_json);
}



void command_process(char * data)
{
    HAL_IWDG_Refresh(&hiwdg);

    if (data[0] != '{') {
        // JSON değil — ESP32'nin renk komutları için gönderdiği ham
        // "hexcom:bit_len:msg_type:kanal:..." çerçeveleri buraya düşer.
        // cJSON_Parse'a HİÇ sokmuyoruz: cJSON_Parse "4700:10:0C:..." gibi
        // bir string'i, require_null_terminated=0 olduğu için başındaki
        // "4700" kısmını tek başına geçerli bir JSON sayısı sayıp "başarılı"
        // (NULL olmayan) dönüyordu — bu yüzden eskiden bu kontrol
        // `cJSON_Parse` sonucuna (rcv_json==NULL) bakılarak yapılıyordu ve
        // hiçbir zaman tetiklenmiyordu (kod hep JSON dalına giriyordu).
        uart_command_t cmd = {0};
        uint8_t field_count = parse_uart_buffer((uint8_t*)data, &cmd);

        // DALI adres baytı ayrı bir alan olarak gelmiyor — ESP32'nin
        // create_command() ile kodladığı hexcom'un (raw_data) üst baytında
        // (bit 8-15: selector + addr_val + type_bit) doğrudan DALI'nin
        // standart adres baytı formatında (kısa_adres<<1)|1 taşınıyor.
        // Sadece addr_val'i (bit 9-14) çekmek selector bitini (bit 8) atlar
        // ve assign_DTR0/1/2'nin beklediği adres baytını bozar.
        uint8_t adr = (cmd.raw_data >> 8) & 0xFF;

        if (field_count >= 7 && cmd.msg_type == 0x0C && cmd.channel >= 1 && cmd.channel <= 3) {
            // set_color: DTR0/1/2 yükle + 0xEB/0xEC + doğrula (DALI_setCOLOR içinde)
            uint8_t val[9] = {0};
            DALI_setCOLOR(dali_bus[cmd.channel - 1], adr, cmd.par, val);
        }

        if (field_count >= 5 && cmd.msg_type == 0x0B && cmd.channel >= 1 && cmd.channel <= 3) {
            // get_color: ESP32 cevabı searchQueue üzerinden ancak standart
            // {"com":"response","A0":...,"A5":...} JSON'ıyla alıyor (bkz.
            // main.cpp:1025) — ham çerçeveyle değil, o yüzden burada
            // DALI_getCOLOR'ın sonucunu bu formatta geri basıyoruz.
            uint8_t val[6] = {0};
            DALI_getCOLOR(dali_bus[cmd.channel - 1], adr, val);
            cJSON *root = cJSON_CreateObject();
            cJSON_AddStringToObject(root, "com", "response");
            cJSON_AddNumberToObject(root, "A0", val[0]);
            cJSON_AddNumberToObject(root, "A1", val[1]);
            cJSON_AddNumberToObject(root, "A2", val[2]);
            cJSON_AddNumberToObject(root, "A3", val[3]);
            cJSON_AddNumberToObject(root, "A4", val[4]);
            cJSON_AddNumberToObject(root, "A5", val[5]);
            char *rdata = cJSON_PrintUnformatted(root);
            printf("%s&\r\n", rdata);
            free(rdata);
            cJSON_Delete(root);
        }

        if (field_count >= 4 && cmd.msg_type == 0x01 && cmd.channel >= 1 && cmd.channel <= 3) {
            // get_qkanal: QUERY COLOUR VALUE CAPABILITIES (0xF9) — kanal
            // sayısı bilgisini DALI_getCHANNEL üzerinden okuyup get_color
            // ile aynı şekilde standart response JSON'ıyla geri basıyoruz.
            uint8_t val = 0;
            DALI_getCHANNEL(dali_bus[cmd.channel - 1], adr, &val);
            cJSON *root = cJSON_CreateObject();
            cJSON_AddStringToObject(root, "com", "response");
            cJSON_AddNumberToObject(root, "A0", val);
            char *rdata = cJSON_PrintUnformatted(root);
            printf("%s&\r\n", rdata);
            free(rdata);
            cJSON_Delete(root);
        }
        return;
    }

    cJSON *rcv_json = cJSON_Parse(data);
    if (rcv_json != NULL) {
        char *command = (char *)calloc(1,25);
        JSON_getstring(rcv_json,"com", command,25);

        // ROLE1'in "rl1_" önekli tüm komutları: içeriğine bakmadan olduğu
        // gibi RS485/ROLE1'e ilet. Yeni bir rl1_ komutu eklemek burada
        // değişiklik gerektirmez.
        if (strncmp(command,"rl1_",4)==0) {
            char *mm = (char *)calloc(1,strlen(data)+3);
            strcpy(mm,data);
            strcat(mm,"#\n");
            HAL_UART_Transmit(&huart3, (uint8_t*)mm, (uint16_t)strlen(mm), HAL_MAX_DELAY);
            HAL_Delay(20);
            free(mm);
        }

        if (strcmp(command,"stm_status")==0) {
            uint8_t id = 0;
            stm_status_flag = true;
            JSON_getint(rcv_json,"ping",&id);
            esp_ping = id;

            // ESP32'nin açılışta bildirdiği kalıcı kanal durumlarıyla is_on'u senkronla
            uint8_t k1=0, k2=0, k3=0;
            if (JSON_getint(rcv_json,"kanal1",&k1)) { if (k1) DALI_ON(&dali1); else DALI_OFF(&dali1); }
            if (JSON_getint(rcv_json,"kanal2",&k2)) { if (k2) DALI_ON(&dali2); else DALI_OFF(&dali2); }
            if (JSON_getint(rcv_json,"kanal3",&k3)) { if (k3) DALI_ON(&dali3); else DALI_OFF(&dali3); }
        }
        if (strcmp(command,"ping")==0) {
            uint8_t id=0;
            JSON_getint(rcv_json,"id",&id);
            cJSON *root = cJSON_CreateObject();
            cJSON_AddStringToObject(root, "com", "ping");
            cJSON_AddNumberToObject(root,"id",id);
            char *data = cJSON_PrintUnformatted(root);
            char *mm = (char *)calloc(1,strlen(data)+3);
            strcpy(mm,data);
            strcat(mm,"#\n");
            HAL_UART_Transmit(&huart3, (uint8_t*)mm, (uint16_t)strlen(mm), HAL_MAX_DELAY);
            HAL_Delay(20);
            free(mm);
            free(data);
            cJSON_Delete(root);
        }

        if (strcmp(command,"adres")==0) {
            uint8_t id=0, fout=0, fin=0;
            JSON_getint(rcv_json,"id",&id);
            JSON_getint(rcv_json,"fout",&fout);
            JSON_getint(rcv_json,"fin",&fin);

            //485 hattı ile konuşulup cihaza bilgi yazılacak
            cJSON *root = cJSON_CreateObject();
            cJSON_AddStringToObject(root, "com", "adres");
            cJSON_AddNumberToObject(root,"id",id);
            cJSON_AddNumberToObject(root,"fout",fout);
            cJSON_AddNumberToObject(root,"fin",fin);
            char *data = cJSON_PrintUnformatted(root);
            char *mm = (char *)calloc(1,strlen(data)+3);
            strcpy(mm,data);
            strcat(mm,"#\n");        
            HAL_UART_Transmit(&huart3, (uint8_t*)mm, (uint16_t)strlen(mm), HAL_MAX_DELAY);
            HAL_Delay(20);
            free(mm);
            free(data);
            cJSON_Delete(root);
        }

        if (strcmp(command,"modbus_identfy")==0) {
            uint8_t id=0;
            JSON_getint(rcv_json,"id",&id);

            cJSON *root = cJSON_CreateObject();
            cJSON_AddStringToObject(root, "com", "identfy");
            cJSON_AddNumberToObject(root,"id",id);
            char *data = cJSON_PrintUnformatted(root);
            char *mm = (char *)calloc(1,strlen(data)+3);
            strcpy(mm,data);
            strcat(mm,"#\n");
            HAL_UART_Transmit(&huart3, (uint8_t*)mm, (uint16_t)strlen(mm), HAL_MAX_DELAY);
            HAL_Delay(20);
            free(mm);
            free(data);
            cJSON_Delete(root);
        }


        if (strcmp(command,"role")==0) {
            uint8_t pin=0, stat=0;
            JSON_getint(rcv_json,"pin",&pin);
            JSON_getint(rcv_json,"stat",&stat);
            if (pin>0 && pin<5) {
                if (pin==1) HAL_GPIO_WritePin(ROLE1_GPIO_Port, ROLE1_Pin,stat);
                if (pin==2) HAL_GPIO_WritePin(ROLE2_GPIO_Port, ROLE2_Pin,stat);
                if (pin==3) HAL_GPIO_WritePin(ROLE3_GPIO_Port, ROLE3_Pin,stat);
                if (pin==4) HAL_GPIO_WritePin(ROLE4_GPIO_Port, ROLE4_Pin,stat);
                printf("{\"com\":\"role\",\"pin\":%d, \"stat\":%d}&\r\n",pin,stat);
            }

            if (pin>4) {
                //printf("EK KUTU GIDEN %s\n",data);
                char *mm = (char *)calloc(1,strlen(data)+3);
                strcpy(mm,data);
                strcat(mm,"#\n");
                HAL_UART_Transmit(&huart3, (uint8_t*)mm, (uint16_t)strlen(mm), HAL_MAX_DELAY);
                HAL_Delay(20);
                free(mm);
            }

        }

        if (strcmp(command,"hat_status")==0) {
            query_param.komut = 3;
            query_flag = true;
        }

        if (strcmp(command,"search")==0) {
            uint8_t chn=0;
            JSON_getint(rcv_json,"kanal",&chn);
            query_param.komut = 2;
            query_param.kanal = chn;
            query_flag = true;
        }

        if (strcmp(command,"send")==0) {
            uint8_t chn=0, bit=0, dbl=0;
            uint32_t cmd=0;
            JSON_getint(rcv_json,"kanal",&chn);
            JSON_getint(rcv_json,"bit",&bit);
            JSON_getint(rcv_json,"double",&dbl);
            JSON_getlong(rcv_json,"hexcom",&cmd);
            send_dali_cmd(chn,cmd,bit,dbl);                       
        }

        if (strcmp(command,"query")==0) {
            uint8_t chn=0, bit=0, spec=0, scene=0, val = 0, p1=0,p2=0,p3=0;
            uint32_t cmd=0;
            JSON_getint(rcv_json,"kanal",&chn);
            JSON_getint(rcv_json,"bit",&bit);
            JSON_getlong(rcv_json,"hexcom",&cmd);
            JSON_getint(rcv_json,"special",&spec);
            JSON_getint(rcv_json,"scene",&scene);
            JSON_getint(rcv_json,"val",&val);
            JSON_getint(rcv_json,"par1",&p1);
            JSON_getint(rcv_json,"par2",&p2);
            JSON_getint(rcv_json,"par3",&p3);

            query_param.komut = (spec>0)?10+spec:1;
            query_param.kanal = chn;
            query_param.bit = bit;
            query_param.hexcom = cmd;
            query_param.scene = scene;
            query_param.value = val;
            query_param.par1 = p1;
            query_param.par2 = p2;
            query_param.par3 = p3;
            query_flag = true;
        }
     
        if (strcmp(command,"led")==0) {
            uint8_t val=0;
            JSON_getint(rcv_json,"stat",&val);
            HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, val);
        }

        if (strcmp(command,"DALI")==0) {
            uint8_t chn = 0, val=0;
            JSON_getint(rcv_json,"kanal",&chn);
            JSON_getint(rcv_json,"stat",&val);
            query_param.kanal = chn;
            DALI_t *DL = choice_channel();
            if (DL!=NULL) {
                if (val==1) DALI_ON(DL);
                if (val==0) DALI_OFF(DL);
                          }
        }

        if (strcmp(command,"get_DALI")==0) {
            uint8_t chn = 0, res=0;
            JSON_getint(rcv_json,"kanal",&chn);
            query_param.kanal = chn;
            DALI_t *DL = choice_channel();
            if (DL!=NULL) res = DL->is_on;
            
            cJSON *root = cJSON_CreateObject();
            cJSON_AddStringToObject(root, "com", "response");
            cJSON_AddNumberToObject(root,"A0",res);
            char *data = cJSON_PrintUnformatted(root);
            printf("%s&\r\n",data);
            free(data);
            cJSON_Delete(root);
        }

        free(command);
    }
    cJSON_Delete(rcv_json);

}


void DaliSearchCallback(uint8_t chn, DALI_Address_t adr)
{
  printf("{\"com\":\"device\",\"rnd\" : %ld, \"adr\" :%d, \"type\" : %d, \"ext\" : %d, \"ins\":%d, \"chn\":%d}&\r\n",
         adr.random_addr,
         adr.short_addr, 
         adr.type, 
         adr.ext_type,
         adr.instance,
         adr.channel
        );
}

void InstanceSearchCallback(uint8_t chn, DALI_Instance_t ins)
{
  printf("{\"com\":\"instance\",\"adr\" : %d, \"id\" : %d, \"type\" : %d, \"chn\":%d, \"act\":%d}&\r\n",
         ins.short_addr,
         ins.ins_id, 
         ins.type, 
         chn,
         ins.active
        );
}

// bkz. dual_dali.h QUERY_TIME açıklaması: delayTimer periyodu (ARR) 50000,
// bu değer ona eşit olursa query_imp'in bekleme döngüsü sonsuza kalabilir.
#define QUERY_RESPONSE_TIME 49000

void queryAndResponse(void)
{
    if (query_param.komut==1) {
        int res = 0;
        DALI_t *DL = choice_channel();
        if (DL!=NULL) res = DL->query(DL,query_param.hexcom,query_param.bit,QUERY_RESPONSE_TIME);
        
        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",res);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);
    }
    if (query_param.komut==2) {
        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "search");
        cJSON_AddStringToObject(root,"stat","start");
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);   

        DALI_t *DL = choice_channel();
        if (DL!=NULL)
            DALI_channel_search(DL,DaliSearchCallback, InstanceSearchCallback);
        
        root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "search");
        cJSON_AddStringToObject(root,"stat","stop");
        data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);  
    }

    if (query_param.komut==3) {
        uint8_t ret = 0x00;
        if (dali1.hat_error_flag) ret |= (1<<0);
        if (dali2.hat_error_flag) ret |= (1<<1);
        if (dali3.hat_error_flag) ret |= (1<<2);
        ret &= dali_active_mask();
        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);
    }


    if (query_param.komut==11) {
        //Query Group
        uint8_t ret[3]={}, adr = query_param.hexcom>>8;
        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_Read_Gurup(DL,adr,ret);
        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret[0]);
        cJSON_AddNumberToObject(root,"A1",ret[1]);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);
    }

    if (query_param.komut==12) {
        //Get Set Scene
        uint8_t ret=0, adr = query_param.hexcom>>8;
        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_SetGet_Scene(DL,adr,query_param.scene,query_param.value,&ret);

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);
    }
    if (query_param.komut==13) {
        //Query Detail
        uint8_t ret[8]={}, adr = query_param.hexcom>>8;
        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_Read_Detail(DL,adr,ret);
        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret[0]);
        cJSON_AddNumberToObject(root,"A1",ret[1]);
        cJSON_AddNumberToObject(root,"A2",ret[3]);
        cJSON_AddNumberToObject(root,"A3",ret[2]);
        cJSON_AddNumberToObject(root,"A4",ret[4]);
        cJSON_AddNumberToObject(root,"A5",ret[5]);
        cJSON_AddNumberToObject(root,"A6",ret[6]);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);
    }
    if (query_param.komut==14) {
        //Get Set Scene
        uint8_t ret=0, adr = query_param.hexcom>>8;
        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_Set_Get(DL,adr,query_param.hexcom,query_param.value,&ret);

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);
    }
    if (query_param.komut==15) {
        //Get Set fade
        uint8_t ret=0, adr = query_param.hexcom>>8;
        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_Set_fade(DL,adr,query_param.hexcom,query_param.value,&ret);

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);
    }
    if (query_param.komut==16) {
        //Get Set efade
        uint8_t ret=0, adr = query_param.hexcom>>8;
        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_Set_efade(DL,adr,query_param.hexcom,query_param.value,&ret);
        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);
    }

    if (query_param.komut==17) {
        //Get Set efade
        printf("{\"com\":\"search\",\"stat\":\"start\"}&\r\n");
        uint8_t adr = query_param.hexcom>>9;
        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_instance_search(DL,adr, InstanceSearchCallback);
        printf("{\"com\":\"search\",\"stat\":\"stop\"}&\r\n");
    }

    if (query_param.komut==18) {
        //Set MODE
        uint8_t par[2] = {};
        par[0]  = query_param.hexcom;
        par[1] = query_param.value;
        uint8_t kan  = query_param.kanal, ret=0;

        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_setMODE(DL,kan, par, &ret);

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);       
    }

    if (query_param.komut==19) {
        //Instance filter set
        uint8_t par[3] = {};
        par[0]  = query_param.hexcom;
        par[1]  = query_param.scene;
        par[2] = query_param.value;
        uint8_t kan  = query_param.kanal, ret=0;

        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_setFILTER(DL,kan, par, &ret);

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);       
    }

    if (query_param.komut==20) {
        //Instance filter set
        uint8_t par[7] = {};
        par[0]  = query_param.hexcom;
        par[1]  = query_param.value;

        uint8_t kan  = query_param.kanal, ret[4]={};

        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_getTIMER(DL,kan, par, ret); 

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret[0]);
        cJSON_AddNumberToObject(root,"A1",ret[1]);
        cJSON_AddNumberToObject(root,"A2",ret[2]);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);       
    }

    if (query_param.komut==21) {
        //Instance filter set
        uint8_t par[7] = {};
        par[0]  = query_param.hexcom;
        par[1]  = query_param.value;
        par[2]  = query_param.par1;
        par[3]  = query_param.par2;
        par[4]  = query_param.par3;
        uint8_t kan  = query_param.kanal, ret[4]={};

        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_setTIMER(DL,kan, par, ret); 

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret[0]);
        cJSON_AddNumberToObject(root,"A1",ret[1]);
        cJSON_AddNumberToObject(root,"A2",ret[2]);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);       
    }

    if (query_param.komut==22) {
        //Dali2 Cihaz On/Off
        uint8_t par[7] = {};
        par[0]  = query_param.hexcom; //Adr
        par[1]  = query_param.par1;  //instance
        par[2]  = query_param.par2;  //OnOff

        uint8_t kan  = query_param.kanal, ret=0;

        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_setgetINSTANCE(DL,kan, par, &ret); 

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);       
    }

    if (query_param.komut==23) {
        //Dali2 Put Devive
        uint8_t par[2] = {};
        par[0]  = query_param.hexcom; //Adr
        uint8_t kan  = query_param.kanal;

        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_putDEV(DL,kan, par); 

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",1);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);       
    }

    if (query_param.komut==24) {
        uint8_t adr = query_param.hexcom;
        uint8_t ret[4] = {};

        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_Refresh(DL,adr,ret);
        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret[0]);
        cJSON_AddNumberToObject(root,"A1",ret[1]);
        cJSON_AddNumberToObject(root,"A2",ret[2]);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);  

    }

    if (query_param.komut==25) {
        uint8_t val = query_param.hexcom;
        //uint8_t kan = query_param.kanal;
        //ADRESLEME
        Address_Flag = true;
        DALI_t *DL = choice_channel();
        if (DL!=NULL) {
            //Kanal için boş adres tablosu oluştur.
            /*
               Eger tüm cihazları adresle (val=1) gelmişse dolu adresler bizi
               ilgilendirmiyor. 0 dan başlayarak cihazları adresleyecegiz. 
               Yok eger Adressizleri adresle (val=2) gelmişse o zaman hattaki 
               dolu adresleri bulup boş olanları adresleyecegiz. 
            */
           if (val==1) {
             for (uint8_t i=0;i<64;i++) free_chn[i]=0x00;
           }
           if (val==2) {
                Adress_Callback(query_param.kanal,0x00,3,NULL);
                for (uint8_t i=0;i<64;i++) {
                    free_chn[i]=0x00;
                    uint8_t adr = ((i<<1)|1);
                    uint16_t comm = (adr<<8)|0x90;
                    int pp = 0xFF;
                    DALI_getStatus(DL, comm, &pp);
                    if (pp>-1) {
                        if(pp==0) pp=0xFF;
                        free_chn[i] = (uint8_t)pp;
                        printf("{\"com\":\"log\",\"txt\" : \"Bulunan Cihaz Adresi : %2d\"}\r\n",i);
                    }
                }
            Adress_Callback(query_param.kanal,0x00,4,NULL);  
            HAL_Delay(200);
           }
           DL->random_address(DL,val,Adress_Callback);
           Address_Flag = false;
           HAL_GPIO_WritePin(LED2_GPIO_Port,LED2_Pin,0);
        } 
 
    }

    if (query_param.komut==26) {
       // uint8_t val = query_param.hexcom; //adr var
       // uint8_t kan = query_param.kanal;
        //TOGGLE Yapılacak


    }

    if (query_param.komut==27) {
        //Instance group0/1/2 set (Anahtar mode 1 lokal davranış: hedef tipi/aksiyon/adres)
        uint8_t par[5] = {};
        par[0]  = query_param.hexcom; //Adr
        par[1]  = query_param.value;  //Instance
        par[2]  = query_param.par1;   //group0 (tip)
        par[3]  = query_param.par2;   //group1 (aksiyon)
        par[4]  = query_param.par3;   //group2 (hedef adres)
        uint8_t kan  = query_param.kanal, ret=0;

        DALI_t *DL = choice_channel();
        if (DL!=NULL) DALI_setGROUPS(DL,kan, par, &ret);

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "com", "response");
        cJSON_AddNumberToObject(root,"A0",ret);
        char *data = cJSON_PrintUnformatted(root);
        printf("%s&\r\n",data);
        free(data);
        cJSON_Delete(root);
    }

}