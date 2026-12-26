/* What mabur's encoder does not do and our camera needs: exposure limits, a sensor
 * that really runs slower (more light, less heat), the noise filter, the detector.
 * The first group may be called from any thread, also before the encoder runs.
 * Nothing here acts until one of them has been called: maburd without WYVERN_CAM
 * runs as upstream's. */
#ifndef WYVERN_CAM_VENC_H
#define WYVERN_CAM_VENC_H
#include "../detect/detect_host.h"
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* 0: the sensor file's own. The shutter never passes the time of one picture. */
void wyvern_cam_exposure(uint32_t max_us, uint32_t min_us, uint32_t gain_max);
/* The sensor's rate; 0: venc.fps. Taken with the next venc_set_fps. */
void wyvern_cam_sensor_fps(uint32_t fps);
/* The same for mabur's low power (disarmed), beside it: the slower of the two. */
void wyvern_cam_sensor_rest(uint32_t fps);
void wyvern_cam_noise(int level);            /* 0..7, from the next pipeline start */
/* guard: a file that is there while the detector is starting. Found there at the
 * first start, the detector is what ended the last maburd, or the whole camera: it
 * stays off for this maburd, or until it is asked for again. The file goes once
 * maburd has run a minute without it, so the next power-up tries again (unplugging
 * the camera while it starts looks the same as a crash). */
void wyvern_cam_detect(const WyvernDetectCfg *c, const char *guard, int asked);

/* --- from drone/venc (HOOKS.md) --- */
struct wyvern_pipeline {
	int pad;
	uint32_t *sensor_fps;                /* what the sensor was set to */
	int mirror, flip, width, height;
	int port1_taken;                     /* the recorder uses the second output */
};
void wyvern_cam_pipeline_up(const struct wyvern_pipeline *p);
void wyvern_cam_pipeline_down(void);         /* the detector is gone when it returns */
int wyvern_cam_noise_level(void);
/* Takes the sensor to its wanted rate. 1: it runs at another one now. The caller
 * holds the encoder's verb lock. */
int wyvern_cam_sensor_follow(void);
uint32_t wyvern_cam_sensor_home(void);       /* its rate when the pipeline started */
/* 1: it should be back at that rate and is not: the fps verb has failed, ask again */
int wyvern_cam_sensor_behind(void);

#ifdef __cplusplus
}
#endif
#endif
