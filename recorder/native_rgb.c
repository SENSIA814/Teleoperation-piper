/* Linux V4L2 only. Build: gcc -std=c11 -O2 -fPIC -shared -Wall -Wextra native_rgb.c -o native_rgb.so
 * One reader per handle. Stop and join the reader before camera_close().
 * A nonempty err on success warns of optional metadata loss. No camera controls.
 */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <linux/videodev2.h>

#ifndef V4L2_META_FMT_UVC
#define V4L2_META_FMT_UVC v4l2_fourcc('U', 'V', 'C', 'H')
#endif

enum { NBUF = 8, CACHE = 32, MS = 1000000 };
struct mapping { unsigned char *data; size_t size; };
struct stream {
    int fd, live;
    enum v4l2_buf_type type;
    unsigned count;
    unsigned char bus[32];
    struct mapping buf[NBUF];
};
struct header { uint32_t sequence; int valid; uint64_t pts, ns; };
struct camera {
    struct stream video, meta;
    size_t row, stride, height;
    struct header headers[CACHE];
};

static uint64_t mono(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec;
}

static int ctl(int fd, unsigned long op, void *arg)
{
    int rc;
    do { rc = ioctl(fd, op, arg); } while (rc == -1 && errno == EINTR);
    return rc;
}

static int fail(char *err, const char *what)
{
    int e = errno;
    if (err) snprintf(err, 256, "%s: %s", what, strerror(e));
    return -1;
}

static int wait_ready(int fd, uint64_t until, char *err)
{
    struct pollfd p = {.fd = fd, .events = POLLIN};
    for (;;) {
        uint64_t now = mono();
        if (now >= until) return 0;
        int rc = poll(&p, 1, (int)((until - now + MS - 1) / MS));
        if (rc < 0 && errno == EINTR) continue;
        if (rc < 0) return fail(err, "poll");
        if (!rc) return 0;
        if (p.revents & (POLLHUP | POLLERR | POLLNVAL)) {
            errno = EIO;
            return fail(err, "V4L2 stream disconnected or stopped");
        }
        if (p.revents & POLLIN) return 1;
    }
}

static void stop(struct stream *s)
{
    if (s->fd < 0) return;
    if (s->live) ctl(s->fd, VIDIOC_STREAMOFF, &s->type);
    for (unsigned i = 0; i < s->count; i++)
        if (s->buf[i].size) munmap(s->buf[i].data, s->buf[i].size);
    close(s->fd);
    s->fd = -1;
}

void camera_close(void *handle)
{
    struct camera *c = handle;
    if (!c) return;
    stop(&c->video);
    stop(&c->meta);
    free(c);
}

static int open_node(struct stream *s, const char *path, enum v4l2_buf_type type, char *err)
{
    struct v4l2_capability cap = {0};
    s->type = type;
    s->fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (s->fd < 0) return fail(err, path);
    if (ctl(s->fd, VIDIOC_QUERYCAP, &cap) < 0) return fail(err, "VIDIOC_QUERYCAP");
    uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    uint32_t needed = type == V4L2_BUF_TYPE_META_CAPTURE ? V4L2_CAP_META_CAPTURE : V4L2_CAP_VIDEO_CAPTURE;
    if (!(caps & V4L2_CAP_STREAMING) || !(caps & needed)) {
        errno = ENOTSUP;
        return fail(err, "not a streaming V4L2 capture node of the requested type");
    }
    memcpy(s->bus, cap.bus_info, sizeof(s->bus));
    return 0;
}

static int start(struct stream *s, char *err)
{
    struct v4l2_requestbuffers req = {.type = s->type, .memory = V4L2_MEMORY_MMAP, .count = NBUF};
    if (ctl(s->fd, VIDIOC_REQBUFS, &req) < 0) return fail(err, "VIDIOC_REQBUFS");
    if (req.count < 2 || req.count > NBUF) {
        errno = ENOBUFS;
        return fail(err, "unexpected V4L2 mmap buffer count");
    }
    s->count = req.count;
    for (unsigned i = 0; i < s->count; i++) {
        struct v4l2_buffer b = {.type = s->type, .memory = V4L2_MEMORY_MMAP, .index = i};
        if (ctl(s->fd, VIDIOC_QUERYBUF, &b) < 0) return fail(err, "VIDIOC_QUERYBUF");
        void *ptr = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, s->fd, b.m.offset);
        if (ptr == MAP_FAILED) return fail(err, "mmap");
        s->buf[i] = (struct mapping){ptr, b.length};
        if (ctl(s->fd, VIDIOC_QBUF, &b) < 0) return fail(err, "VIDIOC_QBUF");
    }
    if (ctl(s->fd, VIDIOC_STREAMON, &s->type) < 0) return fail(err, "VIDIOC_STREAMON");
    s->live = 1;
    return 0;
}

static int start_meta(struct camera *c, const char *path, char *err)
{
    struct stream *s = &c->meta;
    if (open_node(s, path, V4L2_BUF_TYPE_META_CAPTURE, err) < 0) return -1;
    if (s->bus[0] && c->video.bus[0] &&
        strncmp((char *)s->bus, (char *)c->video.bus, sizeof(s->bus))) {
        if (err) snprintf(err, 256, "UVCH node belongs to a different USB bus path");
        return -1;
    }
    struct v4l2_format fmt = {.type = s->type};
    fmt.fmt.meta.dataformat = V4L2_META_FMT_UVC;
    if (ctl(s->fd, VIDIOC_S_FMT, &fmt) < 0) return fail(err, "metadata VIDIOC_S_FMT");
    if (fmt.fmt.meta.dataformat != V4L2_META_FMT_UVC) {
        if (err) snprintf(err, 256, "UVCH format unavailable");
        return -1;
    }
    return start(s, err);
}

void *camera_open(const char *video, const char *meta, int width, int height, int fps, char *err)
{
    if (err) *err = 0;
    if (!video || !*video || width <= 0 || (width & 1) || height <= 0 || fps <= 0 ||
        (uint64_t)width * height * 2 > UINT32_MAX) {
        if (err) snprintf(err, 256, "invalid YUYV path, size or fps");
        return NULL;
    }
    struct camera *c = calloc(1, sizeof(*c));
    if (!c) { fail(err, "calloc"); return NULL; }
    c->video.fd = c->meta.fd = -1;
    c->row = (size_t)width * 2;
    c->height = (size_t)height;
    if (open_node(&c->video, video, V4L2_BUF_TYPE_VIDEO_CAPTURE, err) < 0) goto bad;
    struct v4l2_format fmt = {.type = c->video.type};
    struct v4l2_pix_format *pix = &fmt.fmt.pix;
    pix->width = width;
    pix->height = height;
    pix->pixelformat = V4L2_PIX_FMT_YUYV;
    pix->field = V4L2_FIELD_NONE;
    if (ctl(c->video.fd, VIDIOC_S_FMT, &fmt) < 0) { fail(err, "video VIDIOC_S_FMT"); goto bad; }
    c->stride = pix->bytesperline ? pix->bytesperline : c->row;
    if (pix->pixelformat != V4L2_PIX_FMT_YUYV || pix->width != (unsigned)width ||
        pix->height != (unsigned)height || c->stride < c->row || c->stride > SIZE_MAX/c->height) {
        if (err) snprintf(err, 256, "driver did not accept YUYV %dx%d", width, height);
        goto bad;
    }
    struct v4l2_streamparm sp = {.type = c->video.type};
    struct v4l2_fract *interval = &sp.parm.capture.timeperframe;
    interval->numerator = 1;
    interval->denominator = fps;
    if (ctl(c->video.fd, VIDIOC_S_PARM, &sp) < 0) { fail(err, "VIDIOC_S_PARM"); goto bad; }
    double rate = interval->numerator ? (double)interval->denominator / interval->numerator : 0;
    if (rate < fps * 0.998 || rate > fps * 1.002) {
        if (err) snprintf(err, 256, "driver returned %.4f fps, requested %d", rate, fps);
        goto bad;
    }
    /* Arm the metadata queue before starting the associated video stream. */
    if (meta && *meta && start_meta(c, meta, err) < 0) stop(&c->meta);
    if (start(&c->video, err) < 0) goto bad;
    return c;
bad:
    camera_close(c);
    return NULL;
}

/* UVCH copies only the standard part even if bHeaderLength includes device extensions.
 * See Linux drivers/media/usb/uvc/uvc_video.c, uvc_video_decode_meta(). */
static struct header parse_uvch(uint32_t sequence, const unsigned char *p, size_t n)
{
    struct header h = {.sequence = sequence, .valid = 1, .pts = UINT64_MAX};
    while (n >= 12) {
        unsigned flags = p[11];
        size_t standard = 2 + ((flags & 4) ? 4 : 0) + ((flags & 8) ? 6 : 0);
        if (p[10] < standard || n < 10 + standard) break;
        if (!(flags & 0x40)) {
            uint64_t ns;
            memcpy(&ns, p, sizeof(ns)); /* host endian and potentially unaligned */
            if (!h.ns) h.ns = ns;
            if (flags & 4) {
                h.pts = (uint32_t)p[12] | ((uint32_t)p[13] << 8) |
                        ((uint32_t)p[14] << 16) | ((uint32_t)p[15] << 24);
                h.ns = ns;
                break;
            }
        }
        p += 10 + standard;
        n -= 10 + standard;
    }
    return h;
}

static int match_meta(struct camera *c, uint32_t seq, uint64_t *out, uint64_t limit, char *err)
{
    struct stream *s = &c->meta;
    struct header *wanted = &c->headers[seq % CACHE];
    while (s->fd >= 0) {
        if (wanted->valid && wanted->sequence == seq) {
            out[3] = wanted->pts;
            out[4] = wanted->ns;
            wanted->valid = 0;
            return 0;
        }
        struct v4l2_buffer b = {.type = s->type, .memory = V4L2_MEMORY_MMAP};
        if (ctl(s->fd, VIDIOC_DQBUF, &b) < 0) {
            if (errno != EAGAIN) return fail(err, "metadata VIDIOC_DQBUF");
            int ready = wait_ready(s->fd, limit, err);
            if (ready <= 0) return ready;
            continue;
        }
        if (b.index >= s->count || b.bytesused > s->buf[b.index].size) {
            errno = EPROTO;
            return fail(err, "invalid UVCH buffer");
        }
        size_t used = (b.flags & V4L2_BUF_FLAG_ERROR) ? 0 : b.bytesused;
        c->headers[b.sequence % CACHE] = parse_uvch(b.sequence, s->buf[b.index].data, used);
        if (ctl(s->fd, VIDIOC_QBUF, &b) < 0) return fail(err, "metadata VIDIOC_QBUF");
        if ((!wanted->valid || wanted->sequence != seq) && mono() >= limit) break;
    }
    return 0;
}

/* yuyv_out: width*height*2 bytes. out: six uint64_t slots. 1=frame, 0=timeout, -1=error. */
int camera_read(void *handle, unsigned char *yuyv_out, uint64_t *out, char *err)
{
    if (err) *err = 0;
    if (!handle || !yuyv_out || !out) { errno = EINVAL; return fail(err, "camera_read"); }
    struct camera *c = handle;
    struct stream *s = &c->video;
    uint64_t end = mono() + 500ULL * MS;
    for (;;) {
        int ready = wait_ready(s->fd, end, err);
        if (ready <= 0) return ready;
        struct v4l2_buffer b = {.type = s->type, .memory = V4L2_MEMORY_MMAP};
        if (ctl(s->fd, VIDIOC_DQBUF, &b) < 0) {
            if (errno == EAGAIN) continue;
            return fail(err, "video VIDIOC_DQBUF");
        }
        uint64_t dq = mono();
        if (b.index >= s->count) { errno = EPROTO; return fail(err, "invalid video buffer index"); }
        int good = !(b.flags & V4L2_BUF_FLAG_ERROR) && b.bytesused <= s->buf[b.index].size &&
                   b.bytesused >= c->stride * (c->height - 1) + c->row;
        if (good) {
            const unsigned char *p = s->buf[b.index].data;
            if (c->stride == c->row) memcpy(yuyv_out, p, c->height * c->row);
            else for (size_t i = 0; i < c->height; i++)
                memcpy(yuyv_out + i*c->row, p + i*c->stride, c->row);
            out[0] = b.sequence;
            out[1] = (b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC
                   ? (uint64_t)b.timestamp.tv_sec * 1000000000ULL + (uint64_t)b.timestamp.tv_usec * 1000 : 0;
            out[2] = dq;
            out[3] = UINT64_MAX;
            out[4] = 0;
            out[5] = b.flags & (V4L2_BUF_FLAG_TIMESTAMP_MASK | V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
        }
        if (ctl(s->fd, VIDIOC_QBUF, &b) < 0) return fail(err, "video VIDIOC_QBUF");
        if (!good) continue; /* dropped damaged frame, same absolute timeout */
        uint64_t limit = mono() + 5ULL * MS;
        if (match_meta(c, (uint32_t)out[0], out, limit < end ? limit : end, err) < 0)
            stop(&c->meta); /* warn, keep RGB live */
        return 1;
    }
}
