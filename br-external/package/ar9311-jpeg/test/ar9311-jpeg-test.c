// jpegtest DEV FMT W H STRIDE COUNT QUALITY FPS IN OUT [jpeg_size] : FMT nv12 yu12 nm12 ym12
// IN: packed I420 W x H. Reports times, checks every JPEG is the same and nothing is written past its size.
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#define N 3
#define GUARD (c > 11 ? 524288 : 65536)
typedef unsigned char u8;
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }
static void io(int fd, unsigned long r, void *a, const char *n) { if (ioctl(fd, r, a)) { perror(n); exit(1); } }
static unsigned sum(const u8 *p, size_t n) { unsigned h = 2166136261u; while (n--) h = (h ^ *p++) * 16777619u; return h; }
int main(int c, char **v)
{
	if (c < 11) return 2;
	int fd = open(v[1], O_RDWR), W = atoi(v[3]), H = atoi(v[4]), count = atoi(v[6]), fps = atoi(v[8]);
	unsigned fcc = !strcmp(v[2], "nv12") ? V4L2_PIX_FMT_NV12 : !strcmp(v[2], "yu12") ? V4L2_PIX_FMT_YUV420 :
		!strcmp(v[2], "nm12") ? V4L2_PIX_FMT_NV12M : V4L2_PIX_FMT_YUV420M;
	int semi = fcc == V4L2_PIX_FMT_NV12 || fcc == V4L2_PIX_FMT_NV12M;
	if (fd < 0) { perror(v[1]); return 1; }
	struct v4l2_format o = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE }, j = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE };
	o.fmt.pix_mp.pixelformat = fcc; o.fmt.pix_mp.colorspace = V4L2_COLORSPACE_REC709; o.fmt.pix_mp.quantization = getenv("LIM") ? V4L2_QUANTIZATION_LIM_RANGE : V4L2_QUANTIZATION_FULL_RANGE; o.fmt.pix_mp.width = W; o.fmt.pix_mp.height = H;
	o.fmt.pix_mp.plane_fmt[0].bytesperline = atoi(v[5]);
	io(fd, VIDIOC_S_FMT, &o, "S_FMT out");
	j.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_JPEG;
	if (c > 11) j.fmt.pix_mp.plane_fmt[0].sizeimage = atoi(v[11]);
	io(fd, VIDIOC_S_FMT, &j, "S_FMT jpeg");
	struct v4l2_control q = { V4L2_CID_JPEG_COMPRESSION_QUALITY, atoi(v[7]) };
	io(fd, VIDIOC_S_CTRL, &q, "quality");
	int S = o.fmt.pix_mp.plane_fmt[0].bytesperline, CH = o.fmt.pix_mp.height, mp = o.fmt.pix_mp.num_planes;
	size_t js = j.fmt.pix_mp.plane_fmt[0].sizeimage;
	fprintf(stderr, "%s: %ux%u stride %d, %d planes, picture %ux%u, jpeg room %zu\n", v[2], o.fmt.pix_mp.width, CH, S, mp,
		j.fmt.pix_mp.width, j.fmt.pix_mp.height, js);
	struct v4l2_requestbuffers rb = { .count = 1, .type = o.type, .memory = V4L2_MEMORY_MMAP };
	io(fd, VIDIOC_REQBUFS, &rb, "REQBUFS");
	struct v4l2_create_buffers cb = { .count = N, .memory = V4L2_MEMORY_MMAP, .format = j, .flags = V4L2_MEMORY_FLAG_NON_COHERENT };
	cb.format.fmt.pix_mp.plane_fmt[0].sizeimage = js + GUARD;
	io(fd, VIDIOC_CREATE_BUFS, &cb, "CREATE_BUFS");
	struct v4l2_plane pl[3] = {}; u8 *out[N], *p[3] = {};
	struct v4l2_buffer b = { .type = o.type, .memory = V4L2_MEMORY_MMAP, .m.planes = pl, .length = mp };
	io(fd, VIDIOC_QUERYBUF, &b, "QUERYBUF");
	for (int i = 0; i < mp; i++) p[i] = mmap(0, pl[i].length, 3, MAP_SHARED, fd, pl[i].m.mem_offset);
	if (mp == 1) { p[1] = p[0] + S * CH; p[2] = p[1] + S / 2 * CH / 2; }
	FILE *f = fopen(v[9], "rb"); u8 *src = malloc(W * H * 3 / 2);
	if (!f || fread(src, 1, W * H * 3 / 2, f) != (size_t)W * H * 3 / 2) { fprintf(stderr, "input\n"); return 1; }
	/* The hidden rows repeat the last one, the padding right of the picture is noise that must not show. */
	for (int y = 0; y < CH; y++) { int s = y < H ? y : H - 1; memset(p[0] + y * S, y * 37, S); memcpy(p[0] + y * S, src + s * W, W); }
	const u8 *U = src + W * H, *V = U + W * H / 4;
	for (int y = 0; y < CH / 2; y++) { int s = (y < H / 2 ? y : H / 2 - 1) * (W / 2);
		if (semi) for (int x = 0; x < W / 2; x++) { p[1][y * S + 2 * x] = U[s + x]; p[1][y * S + 2 * x + 1] = V[s + x]; }
		else { memcpy(p[1] + y * S / 2, U + s, W / 2); memcpy(p[2] + y * S / 2, V + s, W / 2); } }
	for (int i = 0; i < N; i++) {
		struct v4l2_plane pp = {}; struct v4l2_buffer d = { .index = cb.index + i, .type = j.type, .memory = V4L2_MEMORY_MMAP, .m.planes = &pp, .length = 1 };
		io(fd, VIDIOC_QUERYBUF, &d, "QUERYBUF j");
		out[i] = mmap(0, pp.length, 3, MAP_SHARED, fd, pp.m.mem_offset);
		memset(out[i], 0xa5, pp.length);
		io(fd, VIDIOC_QBUF, &d, "QBUF j");
	}
	int t = o.type; io(fd, VIDIOC_STREAMON, &t, "on"); t = j.type; io(fd, VIDIOC_STREAMON, &t, "on j");
	double lo = 1e9, hi = 0, all = 0, rd = 0, t0 = now(); unsigned first = 0; int bad = 0, diff = 0, past = 0; size_t used = 0;
	for (int n = 0; n < count; n++) {
		if (fps) { double w = t0 + n * 1000.0 / fps - now(); if (w > 0) usleep(w * 1000); }
		struct v4l2_plane sp[3] = {}, dp = {};
		struct v4l2_buffer s = { .type = o.type, .memory = V4L2_MEMORY_MMAP, .m.planes = sp, .length = mp, .timestamp.tv_sec = n + 1 };
		struct v4l2_buffer d = { .type = j.type, .memory = V4L2_MEMORY_MMAP, .m.planes = &dp, .length = 1 };
		for (int i = 0; i < mp; i++) sp[i].bytesused = o.fmt.pix_mp.plane_fmt[i].sizeimage;
		double a = now(); io(fd, VIDIOC_QBUF, &s, "QBUF");
		struct pollfd pf = { fd, POLLIN }; if (poll(&pf, 1, 2000) <= 0) { fprintf(stderr, "no picture %d\n", n); return 1; }
		io(fd, VIDIOC_DQBUF, &d, "DQBUF j"); double e = now() - a; s.length = mp; io(fd, VIDIOC_DQBUF, &s, "DQBUF");
		lo = e < lo ? e : lo; hi = e > hi ? e : hi; all += e;
		u8 *J = out[d.index - cb.index]; used = dp.bytesused;
		if (d.flags & V4L2_BUF_FLAG_ERROR) bad++;
		else { a = now(); unsigned h = sum(J, used); rd += now() - a; if (!n) first = h; if (h != first) diff++; }
		if (d.timestamp.tv_sec != n + 1) fprintf(stderr, "timestamp\n");
		for (size_t i = js; i < js + GUARD; i++) if (J[i] != 0xa5) { past++; size_t e = js + GUARD; while (J[e - 1] == 0xa5) e--; if (n < 2) fprintf(stderr, "  written to %zu, %zu past the end\n", e, e - js); memset(J + js, 0xa5, GUARD); break; }
		if (n == count - 1 && used) { FILE *w = fopen(v[10], "wb"); fwrite(J, 1, used, w); fclose(w); }
		io(fd, VIDIOC_QBUF, &d, "requeue");
	}
	fprintf(stderr, "  %d pictures: %zu bytes, ms min %.2f avg %.2f max %.2f, checksum %.2f ms; errors %d, different %d, past the end %d\n",
		count, used, lo, all / count, hi, rd / count, bad, diff, past);
	return bad || diff || past;
}
