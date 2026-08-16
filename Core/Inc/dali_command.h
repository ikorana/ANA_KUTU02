#ifndef DALI_COMMAND_H_
#define DALI_COMMAND_H_

   #define QUERY_DEVICE_TYPE 0x99
   #define QUERY_EXT_DEVICE_TYPE 0xA7
   #define QUERY_RAH 0xC2
   #define QUERY_RAM 0xC3
   #define QUERY_RAL 0xC4

#define STORE_DTR          0xA3
#define QUERY_DTR          0x98

#define DALI_TERMINATE          0xA100
#define DALI_STORE_DTR          0xA300
#define DALI_INITIALISE         0xA500
#define DALI_RANDOMISE          0xA700
#define DALI_COMPARE            0xA900
#define DALI_WITHDRAW           0xAB00
#define DALI_PING               0xAD00
#define DALI_SEARCHADDRH        0xB100
#define DALI_SEARCHADDRM        0xB300
#define DALI_SEARCHADDRL        0xB500
#define DALI_PROG_SHORT_ADDR    0xB700
#define DALI_VERIFY_SHORT_ADDR  0xB900
#define DALI_QUERY_SHORT_ADDR   0xBB00


#endif