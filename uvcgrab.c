// uvcgrab: user-space UVC capture for the ARKMICRO FPV receiver, bypassing the macOS camera driver.
//
// The receiver shows up in one of two firmware modes (seen switching between sessions):
//   18ec:3399  uncompressed YUY2: 1=640x480 2=160x120 3=176x144 4=320x240 5=352x288
//   18ec:5850  MJPEG:             1=640x480 2=352x288
//   No frame index (or 0) picks 352x288 in YUY2 mode and 640x480 in MJPEG mode; a size such as 352x288
//   picks that size in whichever mode the receiver is in (352x288 exists in both).
//
// usage: sudo ./uvcgrab [frame_index] > out     frames to stdout (raw yuyv422, or concatenated JPEGs)
//        ./uvcgrab --info [frame_index]         print "<yuyv422|mjpeg> WxH" and exit (no root needed)
//        ./uvcgrab --fix                        make the receiver visible to macOS again (no root needed)
//        ./uvcgrab --mode mjpeg|yuyv            reset the receiver until it comes up in that mode (no root needed)
// Per-second stats go to stderr. Nothing is written when stdout is a terminal.
// env: PAD=1    YUY2 only: also output short frames, padded with black. Without a video signal the chip
//               only sends short frames, and those carry the snow that Linux shows but macOS drops.
//      DEBUG=1  print the first payload headers
//      ALT=n    force the streaming alt setting
//      SECS=n   stop after n seconds
//      HDR=1    precede every frame with a 32-byte header, for programs (see fpvcap.py):
//               "FPV1", u32 payload length, u16 width, u16 height, fourcc "YUY2"/"MJPG",
//               f64 time the frame's first USB packet arrived, f64 time the frame was complete
//               (seconds on CLOCK_UPTIME_RAW = Python time.clock_gettime(time.CLOCK_UPTIME_RAW)), little-endian
// Needs root to stream: macOS only lets libusb take the device away from its own driver when running as root.
#include <pthread.h>
#include <pthread/qos.h>
#include <signal.h>
#include <sys/uio.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <libusb.h>

#define VID 0x18ec
#define VC_IF 0
#define VS_IF 1
#define NT 16  // transfers in flight
#define NP 8   // iso packets (125 us microframes) per transfer: a finished frame waits at most ~1 ms

static volatile int stop;
static libusb_device_handle *h;
static unsigned char *frame;
static size_t fsize;  // YUY2: exact frame size; MJPEG: buffer capacity
static size_t flen;
static int mjpeg, fid = -1, ferr, active, out_on, pad_short, debug_left;
static long s_ok, s_short, s_long, s_err, s_pkts, s_perr, s_noeoi;
static size_t s_lastlen;

static void on_sig(int s) { (void)s; stop = 1; }

// latency stats: first USB packet of a frame -> frame handed to the writer
static double t_first, span_sum, span_max;
static long span_n;
static double now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_UPTIME_RAW, &ts);  // the clock HDR timestamps use
    return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}
static void record_span(void) {
    double d = now_ms() - t_first;
    span_sum += d;
    if (d > span_max) span_max = d;
    span_n++;
}

// empty variables count as unset, so wrappers can pass them through unconditionally
static const char *env(const char *name) {
    const char *v = getenv(name);
    return v && *v ? v : NULL;
}

static void put32(unsigned char *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static uint32_t get32(const unsigned char *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

// Frames are handed to a writer thread: writing to the pipe inside the USB callback stalls event
// handling while the reader is busy, and the isochronous packets that arrive meanwhile are lost.
static unsigned char *outbuf;
static size_t outlen;
static int out_ready, hdr, frame_w, frame_h;
static double out_tfirst, out_tready;  // ms
static long s_dropped;
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;

static void *writer(void *arg) {
    (void)arg;
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    pthread_mutex_lock(&mu);
    while (!stop) {
        while (!out_ready && !stop) pthread_cond_wait(&cv, &mu);
        if (stop) break;
        pthread_mutex_unlock(&mu);
        unsigned char hd[32];
        struct iovec iov[2] = {{hd, 0}, {outbuf, outlen}};
        if (hdr) {
            uint32_t len32 = (uint32_t)outlen;
            uint16_t wh[2] = {(uint16_t)frame_w, (uint16_t)frame_h};
            double ts[2] = {out_tfirst / 1e3, out_tready / 1e3};
            memcpy(hd, "FPV1", 4);
            memcpy(hd + 4, &len32, 4);
            memcpy(hd + 8, wh, 4);
            memcpy(hd + 12, mjpeg ? "MJPG" : "YUY2", 4);
            memcpy(hd + 16, ts, 16);
            iov[0].iov_len = sizeof hd;
        }
        // header and frame in one unbuffered write; loop over partial writes to the pipe
        int bad = 0;
        for (int k = 0; k < 2 && !bad;) {
            if (!iov[k].iov_len) { k++; continue; }
            ssize_t n = writev(STDOUT_FILENO, iov + k, 2 - k);
            if (n <= 0) { bad = 1; break; }
            while (k < 2 && (size_t)n >= iov[k].iov_len) n -= iov[k++].iov_len;
            if (k < 2) { iov[k].iov_base = (char *)iov[k].iov_base + n; iov[k].iov_len -= n; }
        }
        pthread_mutex_lock(&mu);
        out_ready = 0;
        if (bad) stop = 1;  // reader went away
    }
    pthread_mutex_unlock(&mu);
    return NULL;
}

static void write_frame(size_t len) {
    if (!out_on) return;
    pthread_mutex_lock(&mu);
    if (out_ready) {
        s_dropped++;  // writer still busy with the previous frame
    } else {
        memcpy(outbuf, frame, len);
        outlen = len;
        out_tfirst = t_first;
        out_tready = now_ms();
        out_ready = 1;
        pthread_cond_signal(&cv);
    }
    pthread_mutex_unlock(&mu);
}

static void emit(void) {
    if (flen == 0) return;
    s_lastlen = flen;
    if (ferr) s_err++;
    if (mjpeg) {
        // a usable JPEG fits the buffer and starts with the SOI marker
        if (flen <= fsize && frame[0] == 0xFF && frame[1] == 0xD8) {
            // a complete JPEG ends with EOI (FFD9), possibly followed by padding
            int eoi = 0;
            for (size_t i = flen; i >= 2 && i > flen - 16 && !eoi; i--) eoi = frame[i - 2] == 0xFF && frame[i - 1] == 0xD9;
            if (!eoi) s_noeoi++;
            s_ok++;
            record_span();
            write_frame(flen);
        } else if (flen > fsize) {
            s_long++;
        } else {
            s_short++;
        }
    } else if (flen == fsize) {
        s_ok++;
        record_span();
        write_frame(fsize);
    } else if (flen < fsize) {
        s_short++;
        // Without a video signal the chip sends ~425 KB per 640x480 frame, and now and then about half
        // of that; only the longest ones are shown, so the picture doesn't flicker between the two.
        static size_t longest;
        if (flen > longest) longest = flen;
        if (pad_short && flen >= longest * 9 / 10) {
            for (size_t i = flen; i < fsize; i++) frame[i] = (i & 1) ? 128 : 16;
            record_span();
            write_frame(fsize);
        }
    } else {
        s_long++;
    }
    flen = 0;
    ferr = 0;
}

static void LIBUSB_CALL on_xfer(struct libusb_transfer *t) {
    if (stop || t->status == LIBUSB_TRANSFER_CANCELLED || t->status == LIBUSB_TRANSFER_NO_DEVICE) {
        active--;
        return;
    }
    for (int i = 0; i < t->num_iso_packets; i++) {
        struct libusb_iso_packet_descriptor *p = &t->iso_packet_desc[i];
        if (p->status != LIBUSB_TRANSFER_COMPLETED) {
            s_perr++;  // lost packet: its part of the frame is missing
            ferr = 1;
            continue;
        }
        if (p->actual_length < 2) continue;
        unsigned char *b = libusb_get_iso_packet_buffer_simple(t, i);
        int hl = b[0], fl = b[1];
        if (hl < 2 || hl > (int)p->actual_length) continue;
        s_pkts++;
        if (debug_left > 0) {
            debug_left--;
            fprintf(stderr, "pkt len=%u hdr=%d flags=0x%02x fid=%d eof=%d err=%d\n",
                    p->actual_length, hl, fl, fl & 1, !!(fl & 2), !!(fl & 0x40));
        }
        int f = fl & 1;
        if (fid != -1 && f != fid) emit();  // frame id toggled: previous frame is over
        fid = f;
        if (fl & 0x40) ferr = 1;
        size_t n = p->actual_length - hl;
        if (n) {
            if (flen == 0) t_first = now_ms();
            if (flen + n <= fsize) memcpy(frame + flen, b + hl, n);
            flen += n;
        }
        if (fl & 0x02) emit();  // end-of-frame bit
    }
    if (libusb_submit_transfer(t)) active--;
}

static int vs_ctl(uint8_t req, int cs, unsigned char *d, int len) {
    return libusb_control_transfer(h, (req & 0x80) ? 0xA1 : 0x21, req, cs << 8, VS_IF, d, len, 1000);
}

// first device from the vendor, whatever product id its current firmware mode reports
static libusb_device *find_receiver(void) {
    libusb_device **list, *found = NULL;
    ssize_t n = libusb_get_device_list(NULL, &list);
    for (ssize_t i = 0; i < n && !found; i++) {
        struct libusb_device_descriptor dd;
        if (libusb_get_device_descriptor(list[i], &dd) == 0 && dd.idVendor == VID) found = libusb_ref_device(list[i]);
    }
    libusb_free_device_list(list, 1);
    return found;
}

// When our session ends, macOS gets the receiver back but leaves it unconfigured: it has no interfaces
// then, AVFoundation doesn't list it, and --info can't read its formats. Nobody owns such a device, so
// even without root we can open it and select configuration 1, after which macOS attaches its UVC driver.
static int configured(libusb_device *dev) {
    struct libusb_config_descriptor *cfg;
    if (libusb_get_active_config_descriptor(dev, &cfg)) return 0;
    libusb_free_config_descriptor(cfg);
    return 1;
}

// A USB port reset re-enumerates the receiver from scratch, like replugging it. It also cures firmware that
// stalls SET_CONFIGURATION after our session, and it is what flips the firmware mode (YUY2 <-> MJPEG),
// apparently at random. Needs no root either.
static void reset_receiver(void) {
    libusb_device *dev = find_receiver();
    libusb_device_handle *hh;
    if (!dev) return;
    if (libusb_open(dev, &hh) == 0) {
        libusb_reset_device(hh);  // the handle goes stale here; LIBUSB_ERROR_NOT_FOUND is expected
        libusb_close(hh);
    }
    libusb_unref_device(dev);
}

static int restore_config(int wait_s) {
    double deadline = now_ms() + wait_s * 1000.0, next_reset = now_ms() + 3000;
    for (; now_ms() < deadline; usleep(250000)) {
        libusb_device *dev = find_receiver();
        if (!dev) continue;  // still re-enumerating
        int ok = configured(dev);
        libusb_device_handle *hh;
        if (!ok && libusb_open(dev, &hh) == 0) {
            ok = libusb_set_configuration(hh, 1) == 0;
            libusb_close(hh);
        }
        libusb_unref_device(dev);
        if (ok) return 0;
        if (now_ms() > next_reset) {  // configuring doesn't take: start it over
            reset_receiver();
            next_reset = now_ms() + 4000;
        }
    }
    return -1;
}

static int receiver_pid(void) {
    libusb_device *dev = find_receiver();
    struct libusb_device_descriptor dd;
    int pid = dev && libusb_get_device_descriptor(dev, &dd) == 0 ? dd.idProduct : -1;
    if (dev) libusb_unref_device(dev);
    return pid;
}

// reset until the receiver comes up in the wanted firmware mode
static int switch_mode(int want_pid) {
    for (int i = 0; i < 12; i++) {
        if (restore_config(20)) return -1;
        int pid = receiver_pid();
        if (pid == want_pid) return 0;
        fprintf(stderr, "receiver is %04x:%04x, resetting...\n", VID, pid);
        reset_receiver();
        usleep(2000000);
    }
    return -1;
}

int main(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "--fix") == 0) {
        if (libusb_init(NULL)) return 1;
        int r = restore_config(20);
        fprintf(stderr, r ? "could not configure the receiver; replug it\n" : "receiver configured\n");
        return r ? 1 : 0;
    }
    if (argc > 2 && strcmp(argv[1], "--mode") == 0) {
        int want = strcmp(argv[2], "mjpeg") == 0 ? 0x5850 : strcmp(argv[2], "yuyv") == 0 ? 0x3399 : 0;
        if (!want) { fprintf(stderr, "--mode mjpeg|yuyv\n"); return 1; }
        if (libusb_init(NULL)) return 1;
        int r = switch_mode(want);
        fprintf(stderr, r ? "could not switch the receiver to %s\n" : "receiver in %s mode\n", argv[2]);
        return r ? 1 : 0;
    }
    int info = argc > 1 && strcmp(argv[1], "--info") == 0;
    // frame index 0 = auto: picked below from the mode the receiver is in right now (it can change
    // between sessions, so a caller that chose an index from an earlier --info could be wrong)
    int fidx = argc > 1 + info ? atoi(argv[1 + info]) : 0;
    // or a size, "352x288": the same size in both modes where the mode has it
    int want_w = 0, want_h = 0;
    if (argc > 1 + info && strchr(argv[1 + info], 'x')) {
        sscanf(argv[1 + info], "%dx%d", &want_w, &want_h);
        fidx = 0;
    }
    pad_short = env("PAD") != NULL;
    debug_left = env("DEBUG") ? 60 : 0;
    out_on = !isatty(STDOUT_FILENO);
    hdr = env("HDR") != NULL;

    if (libusb_init(NULL)) { fprintf(stderr, "libusb init failed\n"); return 1; }
    // After a session macOS re-enumerates the receiver (and may ask to "Allow accessory"), so wait for it.
    libusb_device *dev;
    for (int i = 0; !(dev = find_receiver()); i++) {
        if (i == 0) fprintf(stderr, "waiting for the receiver (vendor %04x; click Allow if macOS asks)...\n", VID);
        if (i == 40) { fprintf(stderr, "receiver not found\n"); return 1; }
        usleep(500000);
    }
    struct libusb_device_descriptor dd;
    libusb_get_device_descriptor(dev, &dd);

    if (!configured(dev)) {
        // left over from an earlier session that ended before this fix
        libusb_unref_device(dev);
        if (restore_config(20) || !(dev = find_receiver())) {
            fprintf(stderr, "receiver %04x:%04x is not configured; replug it\n", dd.idVendor, dd.idProduct);
            return 1;
        }
    }
    struct libusb_config_descriptor *cfg;
    if (libusb_get_active_config_descriptor(dev, &cfg)) return 1;

    // bcdUVC decides the probe/commit structure length
    int bcd = 0x0100;
    const struct libusb_interface_descriptor *vc = &cfg->interface[VC_IF].altsetting[0];
    for (const unsigned char *p = vc->extra; p + 2 < vc->extra + vc->extra_length && p[0]; p += p[0])
        if (p[1] == 0x24 && p[2] == 0x01) bcd = p[3] | p[4] << 8;
    int plen = bcd >= 0x0150 ? 48 : bcd >= 0x0110 ? 34 : 26;

    // format (uncompressed 0x04/0x05 or MJPEG 0x06/0x07 descriptors) and the chosen frame's size
    int fmt_idx = 0, w = 0, hgt = 0;
    const struct libusb_interface *vsi = &cfg->interface[VS_IF];
    const struct libusb_interface_descriptor *vs0 = &vsi->altsetting[0];
    for (const unsigned char *p = vs0->extra; p + 8 < vs0->extra + vs0->extra_length && p[0]; p += p[0]) {
        if (p[1] != 0x24) continue;
        if ((p[2] == 0x04 || p[2] == 0x06) && !fmt_idx) { fmt_idx = p[3]; mjpeg = p[2] == 0x06; }
        if ((p[2] == 0x05 || p[2] == 0x07) && !w) {
            int fw = p[5] | p[6] << 8, fh = p[7] | p[8] << 8;
            // auto: 352x288 in YUY2 (the largest complete uncompressed frame), 640x480 in MJPEG
            int want = want_w ? fw == want_w && fh == want_h : fidx ? p[3] == fidx : fw == (p[2] == 0x05 ? 352 : 640);
            if (want) { w = fw; hgt = fh; fidx = p[3]; }
        }
    }
    if (!w) {
        if (want_w) fprintf(stderr, "no %dx%d frames in %s mode\n", want_w, want_h, mjpeg ? "MJPEG" : "YUY2");
        else fprintf(stderr, "no frame index %d\n", fidx);
        return 1;
    }
    if (info) {
        printf("%s %dx%d\n", mjpeg ? "mjpeg" : "yuyv422", w, hgt);
        return 0;
    }
    fsize = (size_t)w * hgt * 2;  // also a safe upper bound for a JPEG of this size
    frame_w = w;
    frame_h = hgt;

    int r;
    if ((r = libusb_open(dev, &h))) { fprintf(stderr, "open: %s\n", libusb_error_name(r)); return 1; }
    libusb_set_auto_detach_kernel_driver(h, 1);
    if ((r = libusb_claim_interface(h, VC_IF)) || (r = libusb_claim_interface(h, VS_IF))) {
        fprintf(stderr, "claim failed: %s (run with sudo, and close ffplay/QuickTime first)\n", libusb_error_name(r));
        return 1;
    }

    // Right after a previous session the chip can still be busy and fail the probe with an I/O error:
    // stop any streaming it might still be doing (alt 0) and give it a few tries.
    libusb_set_interface_alt_setting(h, VS_IF, 0);
    unsigned char pc[48];
    for (int attempt = 1;; attempt++) {
        memset(pc, 0, sizeof pc);
        vs_ctl(0x81, 1, pc, plen);  // GET_CUR probe: start from the device's own values
        pc[0] = 1; pc[1] = 0;       // bmHint: keep dwFrameInterval
        pc[2] = fmt_idx;
        pc[3] = fidx;
        put32(pc + 4, 333333);      // 30 fps
        if ((r = vs_ctl(0x01, 1, pc, plen)) == plen) break;
        fprintf(stderr, "probe SET_CUR attempt %d: %s\n", attempt, libusb_error_name(r));
        if (attempt == 5) { fprintf(stderr, "receiver not answering; unplug and replug it\n"); return 1; }
        usleep(500000);
    }
    vs_ctl(0x81, 1, pc, plen);
    uint32_t maxpay = get32(pc + 22), maxframe = get32(pc + 18);
    if (mjpeg && maxframe > fsize) fsize = maxframe;
    fprintf(stderr, "device %04x:%04x, UVC %x.%02x, %s %dx%d, probe: frame=%d interval=%u maxframe=%u maxpayload=%u\n",
            dd.idVendor, dd.idProduct, bcd >> 8, bcd & 0xff, mjpeg ? "MJPEG" : "YUY2", w, hgt, pc[3],
            get32(pc + 4), maxframe, maxpay);
    if ((r = vs_ctl(0x01, 2, pc, plen)) != plen) { fprintf(stderr, "commit SET_CUR: %s\n", libusb_error_name(r)); return 1; }
    frame = malloc(fsize);
    outbuf = malloc(fsize);

    // The alt setting with the most bandwidth. With a live picture the chip negotiated 1280 B/microframe for
    // MJPEG 352x288 but then sent frames with parts missing; nothing else shares this USB link, so there's no
    // reason to give it less than the most it supports.
    int alt = -1, best = 0, ep = 0, pkt = 0;
    for (int a = 1; a < vsi->num_altsetting; a++) {
        const struct libusb_interface_descriptor *d = &vsi->altsetting[a];
        if (!d->bNumEndpoints) continue;
        int m = d->endpoint[0].wMaxPacketSize, bytes = (m & 0x7ff) * (((m >> 11) & 3) + 1);
        if (bytes > best) { alt = a; best = bytes; ep = d->endpoint[0].bEndpointAddress; }
    }
    if (env("ALT")) {
        alt = atoi(env("ALT"));
        int m = vsi->altsetting[alt].endpoint[0].wMaxPacketSize;
        best = (m & 0x7ff) * (((m >> 11) & 3) + 1);
        ep = vsi->altsetting[alt].endpoint[0].bEndpointAddress;
    }
    pkt = best;
    if ((r = libusb_set_interface_alt_setting(h, VS_IF, alt))) { fprintf(stderr, "alt %d: %s\n", alt, libusb_error_name(r)); return 1; }
    fprintf(stderr, "streaming: alt %d, ep 0x%02x, %d bytes/packet; frame buffer %zu bytes\n", alt, ep, pkt, fsize);

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);
    // keep the USB event loop on performance cores with the least scheduling delay
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);

    pthread_t wt;
    pthread_create(&wt, NULL, writer, NULL);

    struct libusb_transfer *xf[NT];
    for (int i = 0; i < NT; i++) {
        xf[i] = libusb_alloc_transfer(NP);
        libusb_fill_iso_transfer(xf[i], h, ep, malloc((size_t)pkt * NP), pkt * NP, NP, on_xfer, NULL, 1000);
        libusb_set_iso_packet_lengths(xf[i], pkt);
        if (libusb_submit_transfer(xf[i]) == 0) active++;
    }

    time_t last = time(NULL), until = env("SECS") ? last + atoi(env("SECS")) : 0;
    while (!stop && active > 0 && (!until || time(NULL) < until)) {
        struct timeval tv = {0, 100000};
        libusb_handle_events_timeout_completed(NULL, &tv, NULL);
        if (time(NULL) != last) {
            last = time(NULL);
            fprintf(stderr, "frames/s ok=%ld short=%ld long=%ld err-flag=%ld dropped=%ld jpeg-no-end=%ld | packets=%ld"
                    " lost=%ld last=%zu | first packet -> frame ready avg %.1f max %.1f ms\n",
                    s_ok, s_short, s_long, s_err, s_dropped, s_noeoi, s_pkts, s_perr, s_lastlen,
                    span_n ? span_sum / span_n : 0.0, span_max);
            // a YUY2 size that fits the USB bandwidth yet only short frames: the chip is in the wedged state
            // seen after killed sessions and repeated resets; only physically replugging it has cured that
            static int warned;
            if (!mjpeg && !pad_short && s_ok == 0 && s_short > 10 && fsize * 50 < 23000000 && !warned++)
                fprintf(stderr, "receiver sends only short frames (%zu of %zu bytes): unplug and replug it\n",
                        s_lastlen, fsize);
            s_ok = s_short = s_long = s_err = s_pkts = s_dropped = s_perr = s_noeoi = 0;
            span_sum = span_max = 0;
            span_n = 0;
        }
    }

    pthread_mutex_lock(&mu);
    stop = 1;
    pthread_cond_signal(&cv);
    pthread_mutex_unlock(&mu);
    pthread_join(wt, NULL);
    for (int i = 0; i < NT; i++) libusb_cancel_transfer(xf[i]);
    for (int k = 0; k < 20 && active > 0; k++) {
        struct timeval tv = {0, 100000};
        libusb_handle_events_timeout_completed(NULL, &tv, NULL);
    }
    libusb_set_interface_alt_setting(h, VS_IF, 0);
    libusb_release_interface(h, VS_IF);
    libusb_release_interface(h, VC_IF);  // with auto-detach this hands the device back to macOS
    libusb_close(h);
    // ...but it comes back unconfigured; configure it so other apps can use it again
    if (restore_config(20)) fprintf(stderr, "receiver did not come back configured; run: uvcgrab --fix, or replug it\n");
    libusb_exit(NULL);
    return 0;
}
