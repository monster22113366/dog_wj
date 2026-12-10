#include "tusb.h"
#include <string.h>
/* 实验室私用描述符，勿当成可发布 VID/PID。 */
uint8_t tud_network_mac_address[6]={0x02, 0x44, 0, 0, 0, 0};
static const tusb_desc_device_t dev={
    .bLength=sizeof(tusb_desc_device_t),.bDescriptorType=TUSB_DESC_DEVICE,.bcdUSB=0x0200,
    .bDeviceClass=TUSB_CLASS_MISC,.bDeviceSubClass=MISC_SUBCLASS_COMMON,.bDeviceProtocol=MISC_PROTOCOL_IAD,
    .bMaxPacketSize0=CFG_TUD_ENDPOINT0_SIZE,.idVendor=0xcafe,.idProduct=0x7230,.bcdDevice=0x0100,
    .iManufacturer=1,.iProduct=2,.iSerialNumber=0,.bNumConfigurations=1
};
static const uint8_t desc[]={
    TUD_CONFIG_DESCRIPTOR(1,2,0,TUD_CONFIG_DESC_LEN+TUD_CDC_ECM_DESC_LEN,0,100),
    TUD_CDC_ECM_DESCRIPTOR(0,3,4,0x81,64,0x02,0x82,64,CFG_TUD_NET_MTU)
};
uint8_t const *tud_descriptor_device_cb(void) { return (const uint8_t*)&dev; }
uint8_t const *tud_descriptor_configuration_cb(uint8_t index) { return index==0?desc:NULL; }
uint16_t const *tud_descriptor_string_cb(uint8_t index,uint16_t langid)
{
    (void)langid;
    static uint16_t out[32];
    static const char *const names[]={NULL,"MC02 laboratory","dog_wj CDC ECM","ECM interface"};
    unsigned n=0;
    if(index==0) {out[1]=0x0409;n=1;}
    else if(index==4) {
        const char digits[]="0123456789ABCDEF";
        for(unsigned i=0;i<6;i++) {
            out[++n]=(uint16_t)digits[tud_network_mac_address[i]>>4];
            out[++n]=(uint16_t)digits[tud_network_mac_address[i]&15];
        }
    } else if(index<4) {
        const char *s=names[index]; while(*s) out[++n]=(uint8_t)*s++;
    } else return NULL;
    out[0]=(uint16_t)((TUSB_DESC_STRING<<8)|(2+2*n)); return out;
}
