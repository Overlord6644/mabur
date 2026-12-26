#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "cam_venc.h"
#include "sensor_cal.h"
#include "star6e.h"
#include "star6e_cus3a.h"
#include "star6e_pipeline.h"
#include "star6e_runtime.h"

#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define SETTLE_S 3                           /* the video first, then the detector */
#define PROVEN_S 20                          /* it runs this long: it is not what crashes */
#ifndef WITHOUT_S
#define WITHOUT_S 60                         /* left off because of the guard: this long */
#endif

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;     /* short: everything below */
static uint32_t shutter_max, shutter_min, gain_max, sensor_want, sensor_rest;
static int exposure_ours, noise;
static struct wyvern_pipeline pipe_;
static int up;
static uint32_t home, refused;

static WyvernDetectCfg want;
static char guard[64];
static int want_gen, asked_gen, worker_on;
static time_t up_at;
static pthread_cond_t wake;
static pthread_mutex_t run = PTHREAD_MUTEX_INITIALIZER;      /* long: loading, unloading */
static WyvernDetect *running;                /* under run */

static time_t now_s(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec;
}

/* --- exposure ----------------------------------------------------------- */

/* The exposure thread copies these at its next turn. fps: what the sensor runs at,
 * or is about to. */
static void exposure_give(uint32_t fps)
{
	uint32_t cap = fps ? sensor_cal_shutter_cap_us(fps) : 0, max = shutter_max;

	if (!exposure_ours)
		return;
	if (cap && max > cap)
		max = cap;
	star6e_cus3a_set_shutter_max(max);
	star6e_cus3a_set_shutter_min(shutter_min);
	star6e_cus3a_set_gain_max(gain_max);
}

void wyvern_cam_exposure(uint32_t max_us, uint32_t min_us, uint32_t gain)
{
	pthread_mutex_lock(&lock);
	shutter_max = max_us;
	shutter_min = min_us;
	gain_max = gain;
	if (max_us || min_us || gain)
		exposure_ours = 1;
	if (up)
		exposure_give(*pipe_.sensor_fps);
	pthread_mutex_unlock(&lock);
}

void wyvern_cam_noise(int level)
{
	__atomic_store_n(&noise, level < 0 ? 0 : level > 7 ? 7 : level, __ATOMIC_RELAXED);
}

int wyvern_cam_noise_level(void)
{
	return __atomic_load_n(&noise, __ATOMIC_RELAXED);
}

/* --- the sensor's rate --------------------------------------------------- */

static void sensor_set(uint32_t *which, uint32_t fps)
{
	pthread_mutex_lock(&lock);
	if (*which != fps)
		refused = 0;                 /* something new: worth another try */
	*which = fps;
	pthread_mutex_unlock(&lock);
}

void wyvern_cam_sensor_fps(uint32_t fps) { sensor_set(&sensor_want, fps); }
void wyvern_cam_sensor_rest(uint32_t fps) { sensor_set(&sensor_rest, fps); }

/* The rate it is to run at: the slowest asked for, never above its own. */
static uint32_t sensor_goal(void)
{
	uint32_t to = home;

	if (sensor_want && sensor_want < to)
		to = sensor_want;
	if (sensor_rest && sensor_rest < to)
		to = sensor_rest;
	return to;
}

uint32_t wyvern_cam_sensor_home(void)
{
	return home;
}

int wyvern_cam_sensor_behind(void)
{
	int behind;

	pthread_mutex_lock(&lock);
	behind = up && home && *pipe_.sensor_fps < home && sensor_goal() == home;
	pthread_mutex_unlock(&lock);
	return behind;
}

int wyvern_cam_sensor_follow(void)
{
	uint32_t from, to;
	int ret = 0, slower;

	pthread_mutex_lock(&lock);
	if (!up)
		goto out;
	from = *pipe_.sensor_fps;
	to = sensor_goal();
	if (!from || !to || from == to || to == refused)
		goto out;
	slower = to < from;
	/* the exposure has to be shorter than a picture at every moment: before the
	 * sensor gets faster, after it got slower */
	if (!slower)
		exposure_give(to);
	/* at once, where the exposure thread would come too late. With a limit of ours
	 * that fits anyway, not: it would widen it, and the thread would not see that. */
	if (!slower && (!exposure_ours || !shutter_max || shutter_max > sensor_cal_shutter_cap_us(to)))
		(void)star6e_pipeline_cap_exposure_for_fps(to, false);
	star6e_runtime_sensor_lock();
	if (MI_SNR_SetFps(pipe_.pad, to) == 0) {
		*pipe_.sensor_fps = to;
		star6e_runtime_sensor_moved(to);
		ret = 1;
	}
	star6e_runtime_sensor_unlock();
	if (ret == slower) {
		if (!exposure_ours || !shutter_max)
			(void)star6e_pipeline_cap_exposure_for_fps(*pipe_.sensor_fps, false);
		exposure_give(*pipe_.sensor_fps);
	}
	/* a slower rate refused: the encoder leaves pictures out instead. The way back
	 * is never given up: it ran at that rate before. */
	if (!ret && to != home)
		refused = to;
	/* some sensors forget it with the rate */
	else if (pipe_.mirror || pipe_.flip)
		(void)MI_SNR_SetOrien(pipe_.pad, pipe_.mirror, pipe_.flip);
	fprintf(stderr, "wyvern cam: sensor %u -> %u fps%s\n", from, to, ret ? "" : " refused");
out:
	pthread_mutex_unlock(&lock);
	return ret;
}

/* --- the detector -------------------------------------------------------- */

static void guard_set(const char *path, int on)
{
	int fd;

	if (!*path)
		return;
	if (!on) {
		unlink(path);
		return;
	}
	fd = open(path, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);
	if (fd >= 0)
		close(fd);
	sync();                              /* there after a reset of the camera too */
}

static void *worker(void *arg)
{
	int tried = 0, first = 1, proving = 0, without = 0, left_off = 0;
	time_t started = 0;

	(void)arg;
	for (;;) {
		struct timespec until;
		struct wyvern_pipeline p;
		WyvernDetectCfg c;
		char g[sizeof(guard)];
		int gen, asked, is_up, busy;
		time_t since;

		pthread_mutex_lock(&lock);
		if (tried == want_gen || !up) {
			clock_gettime(CLOCK_MONOTONIC, &until);
			until.tv_sec++;
			pthread_cond_timedwait(&wake, &lock, &until);
		}
		c = want;
		p = pipe_;
		gen = want_gen;
		asked = asked_gen == want_gen;
		is_up = up;
		since = up_at;
		memcpy(g, guard, sizeof(g));
		pthread_mutex_unlock(&lock);

		if (proving && now_s() - started >= PROVEN_S) {
			guard_set(g, 0);
			proving = 0;
		}
		if (without && now_s() - started >= WITHOUT_S) {
			guard_set(g, 0);
			without = 0;
		}
		if (tried == gen || !is_up)
			continue;
		pthread_mutex_lock(&run);
		busy = running != NULL;
		pthread_mutex_unlock(&run);
		if (c.enabled && !asked && !busy && now_s() - since < SETTLE_S) {
			usleep(100000);
			continue;
		}
		pthread_mutex_lock(&run);
		/* only the thresholds are new: the model stays */
		if (running && c.enabled) {
			if (!wyvern_detect_thresholds(running, c.conf, c.iou)) {
				tried = gen;
				pthread_mutex_unlock(&run);
				continue;
			}
		}
		if (running) {
			wyvern_detect_close(running);
			running = NULL;
			guard_set(g, 0);
			proving = 0;
		}
		pthread_mutex_lock(&lock);
		is_up = up && want_gen == gen;
		pthread_mutex_unlock(&lock);
		if (!is_up) {                /* gone while we waited: look again */
			pthread_mutex_unlock(&run);
			continue;
		}
		tried = gen;
		if (c.enabled && first && !asked && (left_off || (*g && !access(g, F_OK)))) {
			fprintf(stderr, "wyvern ai: off: the last maburd ended with it\n");
			if (!left_off) {
				started = now_s();
				without = 1;
			}
			left_off = 1;
		} else if (c.enabled && p.port1_taken) {
			fprintf(stderr, "wyvern ai: off: the recorder uses the second picture\n");
		} else if (c.enabled) {
			guard_set(g, 1);
			without = 0;
			running = wyvern_detect_open(&c, p.width, p.height);
			started = now_s();
			proving = running != NULL;
			if (!running)
				guard_set(g, 0);
			first = 0;
		}
		pthread_mutex_unlock(&run);
	}
	return NULL;
}

void wyvern_cam_detect(const WyvernDetectCfg *c, const char *guard_path, int asked)
{
	pthread_condattr_t a;
	pthread_t t;

	pthread_mutex_lock(&lock);
	want = *c;
	snprintf(guard, sizeof(guard), "%s", guard_path);
	want_gen++;
	if (asked)
		asked_gen = want_gen;
	if (!worker_on) {
		pthread_condattr_init(&a);
		pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
		pthread_cond_init(&wake, &a);
		worker_on = !pthread_create(&t, NULL, worker, NULL);
		if (worker_on)
			pthread_detach(t);
	} else {
		pthread_cond_signal(&wake);
	}
	pthread_mutex_unlock(&lock);
}

/* --- the pipeline -------------------------------------------------------- */

void wyvern_cam_pipeline_up(const struct wyvern_pipeline *p)
{
	pthread_mutex_lock(&lock);
	pipe_ = *p;
	home = *p->sensor_fps;
	refused = 0;
	up = 1;
	up_at = now_s();
	exposure_give(home);
	if (worker_on) {
		want_gen++;                  /* a new pipeline: start it again */
		pthread_cond_signal(&wake);
	}
	pthread_mutex_unlock(&lock);
}

void wyvern_cam_pipeline_down(void)
{
	pthread_mutex_lock(&lock);
	up = 0;
	pthread_mutex_unlock(&lock);
	/* a load in progress ends first; after this the worker sees up == 0 */
	pthread_mutex_lock(&run);
	if (running) {
		wyvern_detect_close(running);
		running = NULL;
		guard_set(guard, 0);
	}
	pthread_mutex_unlock(&run);
}
