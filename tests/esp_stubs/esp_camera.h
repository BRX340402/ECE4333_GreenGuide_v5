#pragma once
#include <stdint.h>
#include <stddef.h>
typedef int framesize_t;
#define FRAMESIZE_QQVGA 1
#define FRAMESIZE_QVGA 2
#define FRAMESIZE_CIF 3
#define FRAMESIZE_VGA 4
#define FRAMESIZE_SVGA 5
struct camera_config_t{
 int ledc_channel,ledc_timer;
 int pin_d0,pin_d1,pin_d2,pin_d3,pin_d4,pin_d5,pin_d6,pin_d7;
 int pin_xclk,pin_pclk,pin_vsync,pin_href,pin_sscb_sda,pin_sscb_scl,pin_pwdn,pin_reset;
 int xclk_freq_hz,pixel_format,frame_size,jpeg_quality,fb_count;
};
struct camera_fb_t{unsigned char*buf;size_t len;int width,height,format;};
struct sensor_t{int (*set_framesize)(sensor_t*,framesize_t);int (*set_vflip)(sensor_t*,int);int (*set_hmirror)(sensor_t*,int);struct{framesize_t framesize;}status;};
inline int esp_camera_init(camera_config_t*){return 0;}
inline sensor_t* esp_camera_sensor_get(){return nullptr;}
static camera_fb_t test_fb={nullptr,0,400,296,1};
static bool test_fb_on=false;
inline camera_fb_t* esp_camera_fb_get(){return test_fb_on?&test_fb:nullptr;}
inline void esp_camera_fb_return(camera_fb_t*){}
