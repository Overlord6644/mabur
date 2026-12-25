#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "boxes_out.h"

#include <arpa/inet.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define FORGET_US 5000000                    /* as waybeam */

int boxes_out_open(struct boxes_out *o, uint16_t port)
{
	struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(port),
				 .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };

	memset(o, 0, sizeof(*o));
	o->fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
	if (o->fd < 0)
		return -1;
	if (bind(o->fd, (struct sockaddr *)&a, sizeof(a))) {
		boxes_out_close(o);
		return -1;
	}
	return 0;
}

void boxes_out_close(struct boxes_out *o)
{
	if (o->fd >= 0)
		close(o->fd);
	o->fd = -1;
}

static uint8_t *put16(uint8_t *p, unsigned v)
{
	p[0] = v >> 8;
	p[1] = v;
	return p + 2;
}

/* 0..1 as 0..top; not a number: 0 */
static unsigned part(float v, unsigned top)
{
	return !(v > 0) ? 0 : v >= 1 ? top : (unsigned)(v * top + 0.5f);
}

size_t boxes_out_build(uint8_t *d, uint32_t seq, const DetectBox *b, int n, uint32_t net_w,
		       uint32_t net_h, uint16_t model_id)
{
	int left[64], all = n < 0 ? 0 : n > 64 ? 64 : n, take = all, i, j;
	uint8_t *p = d + 52;

	if (take > BOXES_OUT_MAX)
		take = BOXES_OUT_MAX;
	memset(d, 0, 52);
	memcpy(d, "RTPS", 4);
	d[4] = 1;                            /* version */
	d[5] = 2;                            /* a frame */
	d[7] = 0x10;                         /* detections follow */
	p = put16(p, model_id);
	p = put16(p, 1);                     /* layout of the records */
	p = put16(p, take);
	p = put16(p, all > take || n > all); /* cut */
	p = put16(p, seq >> 16);
	p = put16(p, seq & 0xffff);
	p = put16(p, take * 12);
	p = put16(p, 0);                     /* age: sent at once */
	for (i = 0; i < all; i++)
		left[i] = i;
	for (i = 0; i < take; i++) {
		const DetectBox *x;
		int best = i, t;

		for (j = i + 1; j < all; j++)
			if (b[left[j]].score > b[left[best]].score)
				best = j;
		t = left[i];
		left[i] = left[best];
		left[best] = t;
		x = &b[left[i]];
		*p++ = 1;                    /* a box, */
		*p++ = 10;                   /* 10 bytes */
		p = put16(p, part(x->x1 / net_w, 65535));
		p = put16(p, part(x->y1 / net_h, 65535));
		p = put16(p, part(x->x2 / net_w, 65535));
		p = put16(p, part(x->y2 / net_h, 65535));
		*p++ = part(x->score, 255);
		*p++ = x->cls < 0 ? 0 : x->cls > 255 ? 255 : x->cls;
	}
	return p - d;
}

void boxes_out_send(struct boxes_out *o, const DetectBox *b, int n, uint32_t net_w,
		    uint32_t net_h, uint16_t model_id, uint64_t now_us)
{
	uint8_t d[BOXES_OUT_BYTES];
	struct sockaddr_in from;
	socklen_t fl = sizeof(from);
	ssize_t got;

	if (o->fd < 0)
		return;
	while ((got = recvfrom(o->fd, d, sizeof(d), 0, (struct sockaddr *)&from, &fl)) >= 0) {
		if (got >= 8 && !memcmp(d, "RTPS\1\1", 6)) {
			o->to = from;
			o->asked_us = now_us;
			o->known = 1;
		}
		fl = sizeof(from);
	}
	o->seq++;
	if (!o->known || now_us - o->asked_us > FORGET_US)
		return;
	(void)!sendto(o->fd, d, boxes_out_build(d, o->seq, b, n, net_w, net_h, model_id), 0,
		      (struct sockaddr *)&o->to, sizeof(o->to));
}
