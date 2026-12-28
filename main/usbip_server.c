// USB/IP v1.1.1 server implementation. See usbip_server.h and PLAN.md for the
// protocol facts and design decisions this file is based on.
//
// Architecture (one import session at a time):
//
//  * conn task (one per TCP connection): handles DEVLIST / IMPORT. After a
//    successful import it becomes the RX side of the session: it reads URB
//    PDUs (plus their OUT payload) off the socket and posts them to the
//    session event queue. It never sends on the socket.
//  * worker task (one per import session): owns all URB state, all esp-usb
//    transfers and ALL socket sends. It processes events in order:
//    new submits, unlinks, and transfer completions (posted by the esp-usb
//    client callback).
//
// URB bridging rules:
//  * Each endpoint has a FIFO of URBs; only the head is on the bus (one
//    esp-usb transfer per endpoint). This keeps per-endpoint ordering intact
//    when big URBs are split into several esp-usb transfers ("chunks"):
//    the DWC HAL limits one transfer to 127 packets on this P4 revision and
//    transfer buffers must live in internal DMA RAM, while usb-storage sends
//    single 120 KB URBs (vhci does scatter-gather).
//  * IN transfer sizes are rounded up to MPS (esp-usb requirement); a short
//    packet ends the URB.
//  * CMD_UNLINK of an in-flight URB halts+flushes its endpoint (esp-usb has
//    no per-transfer cancel; with one transfer per endpoint this cancels
//    exactly that URB) and answers RET_UNLINK(-LX_ECONNRESET) INSTEAD of a
//    RET_SUBMIT. Sending a RET_SUBMIT for an unlinked seqnum makes vhci-hcd
//    drop the whole connection (VDEV_EVENT_ERROR_TCP).
//  * After a STALL/error the esp-usb pipe is halted: the worker un-halts it
//    so the next URB reaches the device (which keeps returning STALL until
//    the client clears it, as on a real host controller).
//  * CLEAR_FEATURE(ENDPOINT_HALT), SET_CONFIGURATION and SET_INTERFACE reset
//    the device-side data toggles, so the host-side toggles are reset too
//    once the forwarded request succeeds (usb_clear_halt() semantics).
//
// Isochronous IN (webcams, microphones):
//  * A client's ISO URBs cannot simply be forwarded: over WiFi they come back
//    far too late to keep the endpoint scheduled. The first ISO IN URB starts
//    a read-ahead stream instead: ISO_NXFER esp-usb transfers are kept on the
//    bus and recycled directly in the completion callback; their packets go
//    into a PSRAM ring, from which the worker fills the client's URBs (packed
//    data + per-packet descriptors, as in the usbip wire format). The stream
//    stops on SET_INTERFACE for its interface and at session teardown.
//  * Packets lost on the bus are passed on as failed packets (-EPROTO), so
//    the class driver discards the damaged frame / period.
//  * High-bandwidth endpoints (2-3 transactions per microframe, e.g. the
//    1080p alt settings of a webcam) work by setting HCCHAR.EC on the
//    channel ourselves; esp-usb does not program it (iso_set_multicount()).
//  * UVC video streams get frame-aware dropping: when the network cannot keep
//    up, whole video frames are skipped instead of packets in the middle of
//    frames, and the FID bit of forwarded payloads is kept alternating.
//  * UVC cameras are always offered their fastest alt setting
//    (uvc_fix_payload_size()) because some under-report their bandwidth.
//  * Isochronous OUT is not supported (-LX_EINVAL).

#include <errno.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>

#include "lwip/sockets.h"
#include "lwip/inet.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"

#include "usb/usb_host.h"
#include "soc/usb_dwc_struct.h"

#include "usbhs.h"
#include "usbip_proto.h"
#include "usbip_server.h"

static const char *TAG = "usbip_srv";

#define USBIP_PORT        3240
#define MAX_INTERFACES    16
#define MAX_EP_DESCS      32
#define NUM_SLOTS         32                // [0..15] OUT/control, [16..31] IN
#define CONTROL_DATA_CAP  4096              // control data stage cap (bytes)
#define CHUNK_CAP         (16 * 1024)       // max bytes per esp-usb bulk/intr transfer
#define DWC_MAX_PACKETS   127               // DWC HAL per-transfer packet limit (P4 rev < 3)
#define URB_MAX_LEN       (1024 * 1024)     // sanity cap for one URB's data
#define MAX_URBS          128               // outstanding URBs per session
#define RX_CREDITS        16                // RX events queued at most
#define ISO_NXFER         4                 // esp-usb transfers kept queued per ISO IN stream
#define ISO_MAX_PKTS      32                // packets per esp-usb ISO transfer (at most)
#define ISO_XFER_BYTES    (32 * 1024)       // target buffer size per esp-usb ISO transfer (internal RAM)
#define ISO_QTD_LIMIT     61                // esp-usb: packets * interval <= 64 - 3 margin
#define ISO_RING_BYTES    (2 * 1024 * 1024) // read-ahead buffer per ISO IN stream (PSRAM)
#define UVC_RING_MAX      (12 * 1024 * 1024) // UVC: ring holds two video frames, up to this size
#define ISO_URB_MAX_PKTS  1024              // sanity cap for number_of_packets
#define UVC_ADMIT_BYTES   (256 * 1024)      // UVC: skip a new video frame while this much is still unsent
#define MAX_ORPHANS       32                // stopped ISO transfers awaiting completion
#define EVQ_DEPTH         (RX_CREDITS + NUM_SLOTS * (ISO_NXFER + 2) + MAX_ORPHANS + 8)
#define SEND_TIMEOUT_S    15
#define TEARDOWN_WAIT_MS  2000

// Linux URB transfer_flags carried in CMD_SUBMIT
#define URB_SHORT_NOT_OK  0x0001
#define URB_ZERO_PACKET   0x0040

// Status values on the wire are LINUX errno numbers (the kernel interprets
// them); newlib's errno.h differs for several (ETIMEDOUT, EOVERFLOW, ...).
#define LX_EIO        5
#define LX_ENOMEM     12
#define LX_EXDEV      18
#define LX_EINVAL     22
#define LX_EPIPE      32
#define LX_EPROTO     71
#define LX_EOVERFLOW  75
#define LX_EMSGSIZE   90
#define LX_ECONNRESET 104
#define LX_ESHUTDOWN  108
#define LX_ETIMEDOUT  110
#define LX_EREMOTEIO  121

#define EP_TYPE_CTRL 0
#define EP_TYPE_ISOC 1
#define EP_TYPE_BULK 2
#define EP_TYPE_INTR 3

// ---------------------------------------------------------------------------
// Device registry (single device on the USB-A port)
// ---------------------------------------------------------------------------

typedef struct {
    uint8_t  addr;   // bEndpointAddress
    uint8_t  attr;   // bmAttributes
    uint16_t mps;    // wMaxPacketSize (raw)
    uint8_t  intf;   // bInterfaceNumber of the owning interface
    uint8_t  alt;    // bAlternateSetting of the owning interface
    uint8_t  interval; // bInterval
} ep_desc_info_t;

typedef struct {
    bool present;
    uint8_t dev_addr;
    uint8_t ctrl_mps0;          // device descriptor bMaxPacketSize0
    usbip_usb_device_t udev;    // host order, filled at attach time
    usbip_usb_interface_t ifaces[MAX_INTERFACES]; // alt-0 interfaces (DEVLIST)
    uint8_t intf_nums[MAX_INTERFACES];
    int num_ifaces;
    ep_desc_info_t eps[MAX_EP_DESCS];             // all alternate settings
    int num_eps;
} dev_registry_t;

static dev_registry_t s_dev;
static SemaphoreHandle_t s_lock;   // protects s_dev and s_conn_sock
static int s_listen_sock = -1;
static bool s_session_busy;        // an import session exists (protected by s_lock)
static int s_conn_sock = -1;       // socket of the import session (protected by s_lock)

// ---------------------------------------------------------------------------
// Session state (owned by the worker task)
// ---------------------------------------------------------------------------

typedef struct urb {
    struct urb *next;
    uint32_t seqnum;
    uint32_t flags;      // Linux transfer_flags
    int32_t  len;        // transfer_buffer_length
    int32_t  done;       // bytes transferred so far
    int32_t  status;     // != 0: answer immediately with this error
    uint8_t  ep;         // endpoint number
    bool     is_in;
    bool     unlinked;
    uint32_t unlink_seq; // seqnum of the CMD_UNLINK that cancels this URB
    uint8_t  setup[8];
    uint8_t *buf;        // len bytes (OUT payload / IN assembly; ISO IN: packed packets)
    // isochronous only
    int      np;         // number_of_packets
    int      iso_filled; // packets filled so far
    int32_t  iso_bytes;  // packed payload bytes so far
    int      iso_errs;   // packets that carry an error status
    struct iso_desc { uint32_t offset, length, actual; int32_t status; } *iso;
} urb_t;

// Read-ahead stream of one isochronous IN endpoint. The esp-usb transfers are
// recycled directly in the completion callback (independent of the network),
// received packets go into a ring, and the worker packs ring packets into the
// client's URBs. Fields marked [L] are protected by s_gen_lock.
typedef struct {
    bool     active;                     // [L] callback may resubmit
    bool     notify_pending;             // [L] EV_ISO_DATA queued
    uint16_t mps;
    uint8_t  pkts;                       // packets per transfer
    usb_transfer_t *xfer[ISO_NXFER];
    bool     inflight[ISO_NXFER];        // [L]
    uint8_t *ring;                       // [L] ring_cap packets of mps bytes
    uint16_t *ring_len;                  // [L]
    uint32_t ring_cap, ring_head, ring_count; // [L]
    uint32_t drops, errors, packets;     // [L] statistics
    uint32_t zlps, tiny;                 // [L] empty / <= 12 byte packets received
    uint64_t bytes;                      // [L] payload bytes received
    uint32_t ring_bytes;                 // [L] payload bytes buffered in the ring
    // UVC video stream (frame-aware dropping), all [L]
    bool     uvc;
    bool     uvc_started;                // first payload header seen
    bool     uvc_skip;                   // discarding the current video frame
    uint8_t  uvc_fid;                    // FID bit of the frame being received
    uint8_t  uvc_fid_xor;                // applied to FID of forwarded payloads
    uint32_t uvc_frame_pkts;             // packets of the current frame in the ring
    uint32_t uvc_frames, uvc_skipped, uvc_eof, uvc_err, uvc_nohdr;
    // last periodic report (worker only)
    TickType_t rep_tick;
    uint64_t rep_bytes;
    uint32_t rep_pkts, rep_drops;
} iso_stream_t;

typedef struct {
    bool     valid;
    uint8_t  addr;       // bEndpointAddress (0 for EP0)
    uint8_t  type;       // EP_TYPE_*
    uint8_t  intf;
    uint16_t mps;        // packet size (bits 10:0)
    uint16_t mps_raw;    // wMaxPacketSize incl. high-bandwidth bits
    uint8_t  bintv;      // bInterval
    iso_stream_t *iso;   // ISO IN read-ahead stream (NULL if not streaming)
    bool     iso_warned; // unsupported-endpoint warning already logged
    usb_transfer_t *xfer;
    size_t   cap;        // data bytes per transfer (excludes the setup packet)
    bool     busy;       // xfer submitted, completion not processed yet
    int      chunk;      // data bytes requested by the current transfer
    urb_t   *head, *tail;
} ep_slot_t;

typedef enum { EV_SUBMIT = 1, EV_UNLINK, EV_XFER_DONE, EV_ISO_DATA, EV_SHUTDOWN } ev_type_t;

// Transfer context: generation, ISO flag, transfer index and slot.
#define CTX_MAKE(gen, iso, xi, slot) ((void *)(uintptr_t)(((uint32_t)(gen) << 9) | ((uint32_t)(iso) << 8) | \
                                                        ((uint32_t)(xi) << 5) | (uint32_t)(slot)))
#define CTX_GEN(c)  ((uint32_t)(c) >> 9)
#define CTX_ISO(c)  (((uint32_t)(c) >> 8) & 1)
#define CTX_XI(c)   (((uint32_t)(c) >> 5) & 7)
#define CTX_SLOT(c) ((uint32_t)(c) & 0x1F)
#define GEN_MASK    0x007FFFFF

typedef struct {
    uint8_t  type;
    uint8_t  slot;
    uint8_t  xi;
    uint8_t  iso;
    uint32_t gen;
    uint32_t seq;         // EV_UNLINK: seqnum of the unlink PDU
    uint32_t target;      // EV_UNLINK: seqnum to cancel
    urb_t   *urb;         // EV_SUBMIT
    usb_transfer_t *xfer; // EV_XFER_DONE
} ev_t;

typedef struct {
    int sock;
    uint32_t gen;
    usb_device_handle_t hdl;
    uint8_t mps0;
    uint8_t intf_nums[MAX_INTERFACES];
    uint8_t intf_alt[MAX_INTERFACES];
    int n_intfs;
    ep_slot_t slots[NUM_SLOTS];
    bool dead;            // socket failed; stop sending
    bool closing;         // teardown in progress
    int  n_inflight;      // esp-usb transfers submitted and not yet returned to us
    usb_transfer_t *orphans[MAX_ORPHANS]; // transfers of stopped ISO streams
    int  n_orphans;
    uint32_t uvc_frame_size[MAX_INTERFACES]; // committed dwMaxVideoFrameSize per interface number
    SemaphoreHandle_t worker_done;
    // statistics
    uint32_t n_submit, n_unlink, n_err;
} session_t;

static session_t s_sess;
static QueueHandle_t s_evq;
static SemaphoreHandle_t s_rx_credits;
static SemaphoreHandle_t s_gen_lock;
static volatile uint32_t s_active_gen;  // generation accepted by xfer_cb
static uint32_t s_next_gen = 1;
static volatile int s_rx_urbs;          // URBs posted by RX, not yet freed

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

static uint32_t map_speed(usb_speed_t s) {
    switch (s) {
    case USB_SPEED_LOW:  return USBIP_SPEED_LOW;
    case USB_SPEED_FULL: return USBIP_SPEED_FULL;
    case USB_SPEED_HIGH: return USBIP_SPEED_HIGH;
    default:             return USBIP_SPEED_UNKNOWN;
    }
}

static int32_t map_urb_status(usb_transfer_status_t st) {
    switch (st) {
    case USB_TRANSFER_STATUS_COMPLETED: return 0;
    case USB_TRANSFER_STATUS_ERROR:     return -LX_EPROTO;
    case USB_TRANSFER_STATUS_TIMED_OUT: return -LX_ETIMEDOUT;
    case USB_TRANSFER_STATUS_CANCELED:  return -LX_ECONNRESET;
    case USB_TRANSFER_STATUS_STALL:     return -LX_EPIPE;
    case USB_TRANSFER_STATUS_OVERFLOW:  return -LX_EOVERFLOW;
    case USB_TRANSFER_STATUS_SKIPPED:   return -LX_EXDEV;
    case USB_TRANSFER_STATUS_NO_DEVICE: return -LX_ESHUTDOWN;
    default:                            return -LX_EIO;
    }
}

static inline int slot_index(uint8_t ep_num, bool is_in) {
    if (ep_num == 0) {
        return 0; // control: one slot for both directions
    }
    return (is_in ? 16 : 0) + (ep_num & 0x0F);
}

static inline int slot_index_addr(uint8_t ep_addr) {
    return slot_index(ep_addr & 0x0F, (ep_addr & 0x80) != 0);
}

// Read exactly len bytes or fail (peer closed / error).
static int recv_full(int sock, void *buf, size_t len) {
    uint8_t *p = (uint8_t *)buf;
    size_t got = 0;
    while (got < len) {
        int n = recv(sock, p + got, len - got, 0);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) {
                continue;
            }
            return -1;
        }
        got += (size_t)n;
    }
    return 0;
}

// Read and throw away len bytes.
static int recv_discard(int sock, size_t len) {
    uint8_t tmp[256];
    while (len > 0) {
        size_t n = len < sizeof(tmp) ? len : sizeof(tmp);
        if (recv_full(sock, tmp, n) != 0) {
            return -1;
        }
        len -= n;
    }
    return 0;
}

static int send_full(int sock, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t sent = 0;
    while (sent < len) {
        int n = send(sock, p + sent, len - sent, 0);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) {
                continue;
            }
            return -1;
        }
        sent += (size_t)n;
    }
    return 0;
}

// Gather-write all buffers (as few TCP segments as possible). Modifies iov.
// No vector handed to lwIP may exceed 0xFFFF bytes: lwip_netconn_do_writemore
// compares the bytes it can send with the remaining length truncated to u16_t,
// and spins forever in the tcpip thread when a larger vector that is followed
// by another one meets a full send buffer exactly 64 KB before its end.
#define SENDV_MAX_VEC 0xFFFF
static int sendv(int sock, struct iovec *iov, int cnt) {
    // lwIP's sendmsg() rejects empty / NULL entries: compact them away.
    int k = 0;
    for (int i = 0; i < cnt; i++) {
        if (iov[i].iov_len > 0) {
            iov[k++] = iov[i];
        }
    }
    cnt = k;
    int idx = 0;
    while (idx < cnt) {
        struct iovec part[8];
        int np = 0;
        for (int i = idx; i < cnt && np < 8; i++) {
            part[np] = iov[i];
            if (part[np].iov_len > SENDV_MAX_VEC) {
                part[np++].iov_len = SENDV_MAX_VEC;
                break; // the rest of this vector goes in the next call
            }
            np++;
        }
        struct msghdr msg = { 0 };
        msg.msg_iov = part;
        msg.msg_iovlen = np;
        int n = sendmsg(sock, &msg, 0);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) {
                continue;
            }
            return -1;
        }
        size_t left = (size_t)n;
        while (idx < cnt && left >= iov[idx].iov_len) {
            left -= iov[idx].iov_len;
            idx++;
        }
        if (idx < cnt) {
            iov[idx].iov_base = (uint8_t *)iov[idx].iov_base + left;
            iov[idx].iov_len -= left;
        }
    }
    return 0;
}

// Send header + payload as one write (one TCP segment for small replies).
static int send_two(int sock, const void *a, size_t alen, const void *b, size_t blen) {
    struct iovec iov[2] = {
        { .iov_base = (void *)a, .iov_len = alen },
        { .iov_base = (void *)b, .iov_len = blen },
    };
    return sendv(sock, iov, 2);
}

// Parse interface + endpoint descriptors out of a full configuration blob.
static void parse_config_descriptors(const uint8_t *d, uint16_t total_len, dev_registry_t *dev) {
    uint16_t off = 0;
    uint8_t cur_intf = 0, cur_alt = 0;
    while (off + 2 <= total_len) {
        uint8_t len = d[off];
        uint8_t type = d[off + 1];
        if (len < 2 || off + len > total_len) {
            break;
        }
        if (type == 0x04 && len >= 9) { // interface descriptor
            cur_intf = d[off + 2];
            cur_alt = d[off + 3];
            if (cur_alt == 0 && dev->num_ifaces < MAX_INTERFACES) {
                usbip_usb_interface_t *i = &dev->ifaces[dev->num_ifaces];
                i->bInterfaceClass = d[off + 5];
                i->bInterfaceSubClass = d[off + 6];
                i->bInterfaceProtocol = d[off + 7];
                i->padding = 0;
                dev->intf_nums[dev->num_ifaces] = cur_intf;
                dev->num_ifaces++;
            }
        } else if (type == 0x05 && len >= 7) { // endpoint descriptor
            if (dev->num_eps < MAX_EP_DESCS) {
                ep_desc_info_t *e = &dev->eps[dev->num_eps++];
                e->addr = d[off + 2];
                e->attr = d[off + 3];
                e->mps = (uint16_t)(d[off + 4] | ((uint16_t)d[off + 5] << 8));
                e->intf = cur_intf;
                e->alt = cur_alt;
                e->interval = d[off + 6];
                ESP_LOGI(TAG, "  intf %u alt %u ep %02x attr=%02x mps=%u", cur_intf, cur_alt,
                         e->addr, e->attr, e->mps);
            }
        }
        off += len;
    }
    ESP_LOGI(TAG, "cfg parse: %d iface(s), %d ep desc(s)", dev->num_ifaces, dev->num_eps);
}

// ---------------------------------------------------------------------------
// Device attach/detach (called from the usbhs devmgr task)
// ---------------------------------------------------------------------------

static void device_cb(bool attached, uint8_t addr) {
    if (!attached) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_dev.present = false;
        int sock = s_conn_sock;
        xSemaphoreGive(s_lock);
        if (sock >= 0) {
            // Only shut the socket down: the session's own tasks notice the
            // EOF, tear down and close it (closing an fd that another task is
            // blocked on is not safe in lwIP).
            ESP_LOGW(TAG, "device detached while imported: dropping connection");
            shutdown(sock, SHUT_RDWR);
        }
        return;
    }

    // Attach: open the device briefly to snapshot descriptors, then close it
    // again. The import re-opens and claims it (import_open_device).
    usb_host_client_handle_t client = usbhs_get_client();
    usb_device_handle_t hdl = NULL;
    esp_err_t err = usb_host_device_open(client, addr, &hdl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "attach: open failed (%s)", esp_err_to_name(err));
        return;
    }
    usb_device_info_t info = { 0 };
    usb_host_device_info(hdl, &info);
    const usb_device_desc_t *ddesc = NULL;
    usb_host_get_device_descriptor(hdl, &ddesc);
    const usb_config_desc_t *cfg = NULL;
    usb_host_get_active_config_descriptor(hdl, &cfg);

    dev_registry_t snap = { 0 };
    snap.present = true;
    snap.dev_addr = addr;
    snap.udev.busnum = 1;
    snap.udev.devnum = addr;
    snap.udev.speed = map_speed(info.speed);
    snprintf(snap.udev.busid, SYSFS_BUS_ID_SIZE, "1-1");
    snprintf(snap.udev.path, SYSFS_PATH_MAX, "tanmatsu-usbip/usb-hs");
    if (ddesc) {
        snap.ctrl_mps0 = ddesc->bMaxPacketSize0;
        snap.udev.idVendor = ddesc->idVendor;
        snap.udev.idProduct = ddesc->idProduct;
        snap.udev.bcdDevice = ddesc->bcdDevice;
        snap.udev.bDeviceClass = ddesc->bDeviceClass;
        snap.udev.bDeviceSubClass = ddesc->bDeviceSubClass;
        snap.udev.bDeviceProtocol = ddesc->bDeviceProtocol;
        snap.udev.bNumConfigurations = ddesc->bNumConfigurations;
    }
    if (cfg) {
        snap.udev.bConfigurationValue = cfg->bConfigurationValue;
        parse_config_descriptors((const uint8_t *)cfg, cfg->wTotalLength, &snap);
    }
    // Advertise exactly as many interface records as we send in DEVLIST.
    snap.udev.bNumInterfaces = (uint8_t)snap.num_ifaces;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_dev = snap;
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "attached: %04x:%04x addr=%d speed=%u ifaces=%d eps=%d",
             snap.udev.idVendor, snap.udev.idProduct, addr,
             (unsigned)snap.udev.speed, snap.num_ifaces, snap.num_eps);

    usb_host_device_close(client, hdl);
}

// ---------------------------------------------------------------------------
// Endpoint pipe helpers (host side only, no bus traffic)
// ---------------------------------------------------------------------------

// Cancel whatever is in flight on the pipe and leave it active again.
// Optionally resync the host-side data toggle to DATA0 (only valid when the
// device-side toggle was reset too).
static void pipe_recover(usb_device_handle_t hdl, uint8_t ep_addr, bool reset_toggle) {
    esp_err_t e = usb_host_endpoint_halt(hdl, ep_addr);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "ep %02x halt: %s", ep_addr, esp_err_to_name(e));
        return;
    }
    e = usb_host_endpoint_flush(hdl, ep_addr);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "ep %02x flush: %s", ep_addr, esp_err_to_name(e));
    }
    if (reset_toggle) {
        e = usb_host_endpoint_reset_data_toggle(hdl, ep_addr);
        if (e != ESP_OK) {
            ESP_LOGW(TAG, "ep %02x toggle: %s", ep_addr, esp_err_to_name(e));
        }
    }
    e = usb_host_endpoint_clear(hdl, ep_addr);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "ep %02x clear: %s", ep_addr, esp_err_to_name(e));
    }
}

// ---------------------------------------------------------------------------
// Import / cleanup
// ---------------------------------------------------------------------------

// Open the device and claim all its interfaces (alt 0). Fills the session's
// handle and interface list.
static esp_err_t import_open_device(uint8_t addr, session_t *s) {
    usb_host_client_handle_t client = usbhs_get_client();
    usb_device_handle_t hdl = NULL;
    esp_err_t err = usb_host_device_open(client, addr, &hdl);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t intfs[MAX_INTERFACES];
    int nintf;
    uint8_t eps[MAX_EP_DESCS];
    int neps = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    nintf = s_dev.num_ifaces;
    memcpy(intfs, s_dev.intf_nums, (size_t)nintf);
    for (int i = 0; i < s_dev.num_eps; i++) {
        if (s_dev.eps[i].alt == 0) {
            eps[neps++] = s_dev.eps[i].addr;
        }
    }
    xSemaphoreGive(s_lock);

    int claimed = 0;
    for (int i = 0; i < nintf; i++) {
        err = usb_host_interface_claim(client, hdl, intfs[i], 0);
        if (err == ESP_OK) {
            s->intf_nums[claimed] = intfs[i];
            s->intf_alt[claimed] = 0;
            claimed++;
        } else {
            ESP_LOGW(TAG, "claim intf %u: %s", intfs[i], esp_err_to_name(err));
        }
    }
    if (nintf > 0 && claimed == 0) {
        usb_host_device_close(client, hdl);
        return ESP_ERR_INVALID_STATE;
    }

    // Resync host-side data toggles: the pipes may carry stale toggles from
    // an earlier session. The client's SET_CONFIGURATION resets them again.
    for (int i = 0; i < neps; i++) {
        pipe_recover(hdl, eps[i], true);
    }

    s->hdl = hdl;
    s->n_intfs = claimed;
    return ESP_OK;
}

static void release_and_close_device(session_t *s) {
    if (s->hdl == NULL) {
        return;
    }
    usb_host_client_handle_t client = usbhs_get_client();

    // Make sure nothing is left in flight and pipes are un-halted, otherwise
    // interface_release() fails and the device can never be closed.
    for (int i = 1; i < NUM_SLOTS; i++) {
        if (s->slots[i].valid) {
            pipe_recover(s->hdl, s->slots[i].addr, false);
        }
    }
    for (int i = 0; i < s->n_intfs; i++) {
        esp_err_t err = usb_host_interface_release(client, s->hdl, s->intf_nums[i]);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "release intf %u: %s", s->intf_nums[i], esp_err_to_name(err));
        }
    }
    esp_err_t err = usb_host_device_close(client, s->hdl);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "device close: %s", esp_err_to_name(err));
    }
    s->hdl = NULL;
}

// (Re)build the endpoint slots of one interface for its current alt setting.
static void build_intf_slots(session_t *s, uint8_t intf, uint8_t alt) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < s_dev.num_eps; i++) {
        const ep_desc_info_t *e = &s_dev.eps[i];
        if (e->intf != intf || e->alt != alt) {
            continue;
        }
        ep_slot_t *sl = &s->slots[slot_index_addr(e->addr)];
        sl->valid = true;
        sl->addr = e->addr;
        sl->type = e->attr & 0x03;
        sl->intf = intf;
        sl->mps = e->mps & 0x07FF;
        sl->mps_raw = e->mps;
        sl->bintv = e->interval;
    }
    xSemaphoreGive(s_lock);
}

// ---------------------------------------------------------------------------
// Handshake: DEVLIST / IMPORT
// ---------------------------------------------------------------------------

static void handle_devlist(int sock) {
    // op_common + u32 ndev + [312-byte udev + 4-byte interface records]
    uint8_t buf[8 + 4 + 312 + MAX_INTERFACES * 4];
    size_t off = 0;
    usbip_pack_op_common(buf, OP_REP_DEVLIST, ST_OK);
    off = 8;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint32_t ndev = s_dev.present ? 1 : 0;
    usbip_usb_device_t udev = s_dev.udev;
    usbip_usb_interface_t ifaces[MAX_INTERFACES];
    int nintf = s_dev.num_ifaces;
    memcpy(ifaces, s_dev.ifaces, sizeof(ifaces[0]) * (size_t)nintf);
    xSemaphoreGive(s_lock);

    udev.bNumInterfaces = (uint8_t)nintf; // match the records we actually send
    usbip_put_u32(buf + off, ndev);
    off += 4;
    if (ndev) {
        usbip_pack_usb_device(buf + off, &udev);
        off += 312;
        for (int i = 0; i < nintf; i++) {
            usbip_pack_usb_interface(buf + off, &ifaces[i]);
            off += 4;
        }
    }
    if (send_full(sock, buf, off) != 0) {
        ESP_LOGW(TAG, "devlist send failed");
    }
}

// Returns 0 on successful import (session prepared, udev sent), negative on
// failure (an error reply was already sent to the client).
static int handle_import(int sock, session_t *s) {
    uint8_t busid[SYSFS_BUS_ID_SIZE];
    if (recv_full(sock, busid, sizeof(busid)) != 0) {
        return -1;
    }

    uint8_t reply[8];
    uint8_t addr = 0;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_dev.present) {
        xSemaphoreGive(s_lock);
        usbip_pack_op_common(reply, OP_REP_IMPORT, ST_NODEV);
        send_full(sock, reply, sizeof(reply));
        return -1;
    }
    if (s_session_busy) {
        xSemaphoreGive(s_lock);
        ESP_LOGW(TAG, "import refused: device busy");
        usbip_pack_op_common(reply, OP_REP_IMPORT, ST_DEV_BUSY);
        send_full(sock, reply, sizeof(reply));
        return -1;
    }
    if (strncmp((const char *)busid, s_dev.udev.busid, SYSFS_BUS_ID_SIZE) != 0) {
        xSemaphoreGive(s_lock);
        ESP_LOGW(TAG, "import refused: busid mismatch");
        usbip_pack_op_common(reply, OP_REP_IMPORT, ST_NA);
        send_full(sock, reply, sizeof(reply));
        return -1;
    }
    addr = s_dev.dev_addr;
    uint8_t mps0 = s_dev.ctrl_mps0;
    s_session_busy = true; // reserve the session while we open/claim
    xSemaphoreGive(s_lock);

    memset(s, 0, sizeof(*s));
    s->sock = sock;
    s->mps0 = mps0 ? mps0 : 64;
    esp_err_t err = import_open_device(addr, s);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "import: open/claim failed (%s)", esp_err_to_name(err));
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_session_busy = false;
        xSemaphoreGive(s_lock);
        usbip_pack_op_common(reply, OP_REP_IMPORT, ST_DEV_ERR);
        send_full(sock, reply, sizeof(reply));
        return -1;
    }

    // Endpoint slots: EP0 + the alt-0 endpoints of every claimed interface.
    s->slots[0].valid = true;
    s->slots[0].addr = 0;
    s->slots[0].type = EP_TYPE_CTRL;
    s->slots[0].mps = s->mps0;
    for (int i = 0; i < s->n_intfs; i++) {
        build_intf_slots(s, s->intf_nums[i], 0);
    }

    // Success: op_common + 312-byte udev.
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_conn_sock = sock;
    usbip_usb_device_t udev = s_dev.udev;
    udev.bNumInterfaces = (uint8_t)s_dev.num_ifaces;
    xSemaphoreGive(s_lock);

    usbip_pack_op_common(reply, OP_REP_IMPORT, ST_OK);
    uint8_t udev_buf[312];
    usbip_pack_usb_device(udev_buf, &udev);
    if (send_two(sock, reply, sizeof(reply), udev_buf, sizeof(udev_buf)) != 0) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_conn_sock = -1;
        s_session_busy = false;
        xSemaphoreGive(s_lock);
        release_and_close_device(s);
        return -1;
    }
    ESP_LOGI(TAG, "import ok: busid '%s' addr=%d (internal heap free %u, largest %u; psram free %u)", udev.busid,
             addr, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    return 0;
}

// ---------------------------------------------------------------------------
// Worker: URB execution and replies
// ---------------------------------------------------------------------------

// Store the received packets of an ISO IN transfer in the stream ring.
// Called with s_gen_lock held.
// n == 0 stores an error marker (packets with data are never empty).
static void iso_ring_put(iso_stream_t *st, const uint8_t *p, int n) {
    uint32_t w = (st->ring_head + st->ring_count) % st->ring_cap;
    if (n > 0) {
        memcpy(st->ring + (size_t)w * st->mps, p, (size_t)n);
    }
    st->ring_len[w] = (uint16_t)n;
    st->ring_count++;
    st->ring_bytes += (uint32_t)n;
    st->packets++;
}

// UVC payload: forward whole video frames only. When the client falls behind,
// a frame is skipped completely (decided when it starts, or when the ring
// fills up while it is being received) instead of losing packets in the
// middle of frames. uvcvideo finds frame boundaries by the FID bit toggling,
// so after an odd number of skipped frames the FID of the forwarded payloads
// is inverted to keep it alternating. Returns true if the packet was stored.
static bool iso_ring_push_uvc(iso_stream_t *st, uint8_t *p, int n) {
    if (n < 2 || p[0] < 2 || p[0] > n) {
        st->uvc_nohdr++;
        if (st->uvc_skip || st->ring_count == st->ring_cap) {
            return false;
        }
        iso_ring_put(st, p, n);
        st->uvc_frame_pkts++;
        return true;
    }
    const uint8_t bfh = p[1];
    const uint8_t fid = bfh & 0x01;
    st->uvc_eof += (bfh & 0x02) ? 1 : 0;
    st->uvc_err += (bfh & 0x40) ? 1 : 0;
    if (!st->uvc_started) {
        // The camera starts sending when the alt setting is selected, a bit
        // before our first transfer is on the bus: the first frame may be
        // incomplete. Skip it; forwarding starts at the first FID toggle.
        st->uvc_started = true;
        st->uvc_fid = fid;
        st->uvc_skip = true;
        st->uvc_skipped++;
    } else if (fid != st->uvc_fid) {
        // A new video frame starts: admit it only if the backlog is small.
        st->uvc_fid = fid;
        st->uvc_frames++;
        st->uvc_frame_pkts = 0;
        st->uvc_skip = st->ring_bytes > UVC_ADMIT_BYTES;
        if (st->uvc_skip) {
            st->uvc_skipped++;
            st->uvc_fid_xor ^= 0x01;
        }
    }
    if (st->uvc_skip) {
        return false;
    }
    if (st->ring_count == st->ring_cap) {
        // Frame does not fit: take back what was stored of it so far (if the
        // client has not started on it yet) and skip the rest.
        uint32_t k = st->uvc_frame_pkts < st->ring_count ? st->uvc_frame_pkts : st->ring_count;
        for (uint32_t i = 0; i < k; i++) {
            uint32_t t = (st->ring_head + st->ring_count - 1) % st->ring_cap;
            st->ring_bytes -= st->ring_len[t];
            st->ring_count--;
            st->drops++;
        }
        st->uvc_skip = true;
        st->uvc_skipped++;
        if (k == st->uvc_frame_pkts) {
            st->uvc_fid_xor ^= 0x01; // frame removed completely
        }
        return false;
    }
    p[1] = bfh ^ st->uvc_fid_xor;
    iso_ring_put(st, p, n);
    st->uvc_frame_pkts++;
    return true;
}

// Store the received packets of an ISO IN transfer in the stream ring.
// Called with s_gen_lock held.
static void iso_ring_push(iso_stream_t *st, usb_transfer_t *x) {
    uint8_t *p = x->data_buffer;
    for (int i = 0; i < x->num_isoc_packets; i++, p += st->mps) {
        const usb_isoc_packet_desc_t *d = &x->isoc_packet_desc[i];
        if (d->status != USB_TRANSFER_STATUS_COMPLETED) {
            st->errors++;
            // Lost data: pass a failed packet on (ring entry of length 0),
            // as a local host controller would; the class driver then knows
            // the frame / audio period is damaged. Unscheduled (skipped)
            // microframes lose nothing.
            if (d->status == USB_TRANSFER_STATUS_ERROR) {
                if (st->uvc) {
                    if (st->uvc_started && !st->uvc_skip && st->ring_count < st->ring_cap) {
                        iso_ring_put(st, p, 0);
                        st->uvc_frame_pkts++;
                    }
                } else {
                    if (st->ring_count == st->ring_cap) {
                        st->ring_bytes -= st->ring_len[st->ring_head];
                        st->ring_head = (st->ring_head + 1) % st->ring_cap;
                        st->ring_count--;
                        st->drops++;
                    }
                    iso_ring_put(st, p, 0);
                }
            }
            continue;
        }
        int n = d->actual_num_bytes;
        if (n <= 0) {
            st->zlps++;
            continue; // idle (micro)frame: nothing to forward
        }
        if (n <= 12) {
            st->tiny++;
        }
        st->bytes += (uint32_t)n;
        if (n > st->mps) {
            n = st->mps;
        }
        if (st->uvc) {
            if (!iso_ring_push_uvc(st, p, n)) {
                st->drops++;
            }
            continue;
        }
        if (st->ring_count == st->ring_cap) {
            // Client is not keeping up: drop the oldest packet.
            st->ring_bytes -= st->ring_len[st->ring_head];
            st->ring_head = (st->ring_head + 1) % st->ring_cap;
            st->ring_count--;
            st->drops++;
        }
        iso_ring_put(st, p, n);
    }
}

// esp-usb completion callback (runs in the usbhs client task).
static void xfer_cb(usb_transfer_t *xfer) {
    const uint32_t ctx = (uint32_t)(uintptr_t)xfer->context;
    ev_t ev = {
        .type = EV_XFER_DONE,
        .slot = (uint8_t)CTX_SLOT(ctx),
        .xi = (uint8_t)CTX_XI(ctx),
        .iso = (uint8_t)CTX_ISO(ctx),
        .gen = CTX_GEN(ctx),
        .xfer = xfer,
    };
    xSemaphoreTake(s_gen_lock, portMAX_DELAY);
    if (ev.gen != s_active_gen) {
        // Transfer of a session that is already gone: nobody owns it any more.
        usb_host_transfer_free(xfer);
        xSemaphoreGive(s_gen_lock);
        return;
    }
    if (ev.iso) {
        // Isochronous IN read-ahead: recycle the transfer right here so the
        // endpoint stays scheduled no matter how slow the network is.
        iso_stream_t *st = s_sess.slots[ev.slot].iso;
        if (st != NULL && st->active && st->xfer[ev.xi] == xfer) {
            iso_ring_push(st, xfer);
            for (int i = 0; i < xfer->num_isoc_packets; i++) {
                xfer->isoc_packet_desc[i].num_bytes = st->mps;
            }
            xfer->num_bytes = st->mps * xfer->num_isoc_packets;
            bool resubmitted = usb_host_transfer_submit(xfer) == ESP_OK;
            if (!resubmitted) {
                st->inflight[ev.xi] = false;
            }
            if (!st->notify_pending && st->ring_count > 0) {
                ev_t dev = { .type = EV_ISO_DATA, .slot = ev.slot, .gen = ev.gen };
                if (xQueueSend(s_evq, &dev, 0) == pdTRUE) {
                    st->notify_pending = true;
                }
            }
            if (resubmitted) {
                xSemaphoreGive(s_gen_lock);
                return;
            }
            // fall through: tell the worker the transfer is no longer in flight
        }
    }
    // The queue has room for every transfer we can have in flight, so this
    // never fails in practice.
    if (xQueueSend(s_evq, &ev, 0) != pdTRUE) {
        ESP_LOGE(TAG, "event queue overflow: completion lost (slot %u)", ev.slot);
    }
    xSemaphoreGive(s_gen_lock);
}

static void urb_free(session_t *s, urb_t *u) {
    free(u->iso);
    free(u->buf);
    free(u);
    (void)s;
    __atomic_sub_fetch(&s_rx_urbs, 1, __ATOMIC_RELAXED);
}

static void mark_dead(session_t *s) {
    if (!s->dead) {
        s->dead = true;
        ESP_LOGW(TAG, "send failed: closing connection");
        shutdown(s->sock, SHUT_RDWR); // kicks the RX task out of recv()
    }
}

static void send_ret_submit_iso(session_t *s, urb_t *u, int32_t status);

static void send_ret_submit(session_t *s, urb_t *u, int32_t status, int32_t actual) {
    if (s->dead || s->closing) {
        return;
    }
    if (u->np > 0) {
        send_ret_submit_iso(s, u, status);
        return;
    }
    usbip_header_t ret = { 0 };
    ret.base.command = USBIP_RET_SUBMIT;
    ret.base.seqnum = u->seqnum;
    ret.u.ret_submit.status = status;
    ret.u.ret_submit.actual_length = actual;
    usbip_header_byteswap(&ret);
    // IN payload goes out whenever actual_length > 0 (also with an error
    // status): vhci reads actual_length bytes for every IN RET_SUBMIT.
    size_t dlen = (u->is_in && actual > 0) ? (size_t)actual : 0;
    if (send_two(s->sock, &ret, sizeof(ret), u->buf, dlen) != 0) {
        mark_dead(s);
    }
}

// Answer an ISO URB: header, packed packet data, packet descriptors. vhci
// requires the descriptors for every ISO RET_SUBMIT, error replies included.
static void send_ret_submit_iso(session_t *s, urb_t *u, int32_t status) {
    if (s->dead || s->closing) {
        return;
    }
    if (status != 0) {
        u->iso_filled = 0;
        u->iso_bytes = 0;
    }
    usbip_header_t ret = { 0 };
    ret.base.command = USBIP_RET_SUBMIT;
    ret.base.seqnum = u->seqnum;
    ret.u.ret_submit.status = status;
    ret.u.ret_submit.actual_length = u->iso_bytes;
    ret.u.ret_submit.number_of_packets = u->np;
    ret.u.ret_submit.error_count = status != 0 ? u->np : u->iso_errs;
    usbip_header_byteswap(&ret);
    uint8_t *desc = (uint8_t *)calloc((size_t)u->np, 16);
    if (desc == NULL) {
        mark_dead(s);
        return;
    }
    for (int i = 0; i < u->np && u->iso != NULL; i++) {
        const bool filled = i < u->iso_filled;
        usbip_put_u32(desc + i * 16 + 0, u->iso[i].offset);
        usbip_put_u32(desc + i * 16 + 4, u->iso[i].length);
        usbip_put_u32(desc + i * 16 + 8, filled ? u->iso[i].actual : 0);
        usbip_put_u32(desc + i * 16 + 12, (uint32_t)(filled ? u->iso[i].status : status));
    }
    struct iovec iov[3] = {
        { .iov_base = &ret, .iov_len = sizeof(ret) },
        { .iov_base = u->buf, .iov_len = (size_t)u->iso_bytes },
        { .iov_base = desc, .iov_len = (size_t)u->np * 16 },
    };
    if (sendv(s->sock, iov, 3) != 0) {
        mark_dead(s);
    }
    free(desc);
}

static void send_ret_unlink(session_t *s, uint32_t seq, int32_t status) {
    if (s->dead || s->closing) {
        return;
    }
    usbip_header_t ret = { 0 };
    ret.base.command = USBIP_RET_UNLINK;
    ret.base.seqnum = seq;
    ret.u.ret_unlink.status = status;
    usbip_header_byteswap(&ret);
    if (send_full(s->sock, &ret, sizeof(ret)) != 0) {
        mark_dead(s);
    }
}

static esp_err_t slot_alloc_xfer(session_t *s, ep_slot_t *sl, int idx) {
    if (sl->xfer != NULL) {
        return ESP_OK;
    }
    size_t cap, alloc;
    if (sl->type == EP_TYPE_CTRL) {
        cap = CONTROL_DATA_CAP;
        alloc = 8 + cap;
    } else {
        uint32_t mps = sl->mps ? sl->mps : 64;
        uint32_t limit = DWC_MAX_PACKETS * mps;
        cap = CHUNK_CAP < limit ? CHUNK_CAP : limit;
        cap -= cap % mps;
        if (cap == 0) {
            cap = mps;
        }
        alloc = cap;
    }
    esp_err_t err = usb_host_transfer_alloc(alloc, 0, &sl->xfer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "transfer alloc (%u bytes): %s", (unsigned)alloc, esp_err_to_name(err));
        sl->xfer = NULL;
        return err;
    }
    sl->cap = cap;
    sl->xfer->device_handle = s->hdl;
    sl->xfer->callback = xfer_cb;
    sl->xfer->context = CTX_MAKE(s->gen, 0, 0, idx);
    sl->xfer->timeout_ms = 0;
    return ESP_OK;
}

// Put the next piece of the slot's head URB on the bus. Returns 0 or a
// negative errno for the URB.
static int32_t submit_chunk(session_t *s, ep_slot_t *sl, int idx, urb_t *u) {
    if (slot_alloc_xfer(s, sl, idx) != ESP_OK) {
        return -LX_ENOMEM;
    }
    usb_transfer_t *x = sl->xfer;
    x->bEndpointAddress = sl->addr;
    x->flags = 0;
    esp_err_t err;

    if (sl->type == EP_TYPE_CTRL) {
        const bool ctrl_in = (u->setup[0] & 0x80) != 0;
        const uint16_t wlen = (uint16_t)(u->setup[6] | ((uint16_t)u->setup[7] << 8));
        memcpy(x->data_buffer, u->setup, 8);
        uint32_t n = wlen;
        if (ctrl_in) {
            // IN data stages must be a whole number of packets.
            n = (n + sl->mps - 1) / sl->mps * sl->mps;
        } else if (wlen > 0) {
            memcpy(x->data_buffer + 8, u->buf, wlen);
        }
        if (n > sl->cap) {
            return -LX_EINVAL;
        }
        x->num_bytes = 8 + (int)n;
        sl->chunk = wlen;
        ESP_LOGD(TAG, "seq %" PRIu32 " ctrl %02x %02x %02x%02x %02x%02x len %u",
                 u->seqnum, u->setup[0], u->setup[1], u->setup[3], u->setup[2],
                 u->setup[5], u->setup[4], wlen);
        err = usb_host_transfer_submit_control(usbhs_get_client(), x);
    } else {
        int32_t remaining = u->len - u->done;
        uint32_t n = (uint32_t)remaining < sl->cap ? (uint32_t)remaining : (uint32_t)sl->cap;
        if (u->is_in) {
            uint32_t r = (n + sl->mps - 1) / sl->mps * sl->mps;
            x->num_bytes = (int)(r ? r : sl->mps);
        } else {
            if (n > 0) {
                memcpy(x->data_buffer, u->buf + u->done, n);
            }
            x->num_bytes = (int)n;
            if ((u->flags & URB_ZERO_PACKET) && n == (uint32_t)remaining) {
                x->flags = USB_TRANSFER_FLAG_ZERO_PACK;
            }
        }
        sl->chunk = (int)n;
        err = usb_host_transfer_submit(x);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "seq %" PRIu32 " ep %02x submit: %s", u->seqnum, sl->addr, esp_err_to_name(err));
        return err == ESP_ERR_NO_MEM ? -LX_ENOMEM : -LX_EPIPE;
    }
    sl->busy = true;
    s->n_inflight++;
    return 0;
}

static urb_t *slot_pop(ep_slot_t *sl) {
    urb_t *u = sl->head;
    if (u) {
        sl->head = u->next;
        if (sl->head == NULL) {
            sl->tail = NULL;
        }
        u->next = NULL;
    }
    return u;
}

// Start the head URB of a slot (if idle); URBs that cannot be started are
// answered with an error right away.
static void slot_kick(session_t *s, int idx) {
    ep_slot_t *sl = &s->slots[idx];
    while (!sl->busy && sl->head != NULL && !s->closing) {
        urb_t *u = sl->head;
        int32_t st = submit_chunk(s, sl, idx, u);
        if (st == 0) {
            return;
        }
        slot_pop(sl);
        s->n_err++;
        send_ret_submit(s, u, st, 0);
        urb_free(s, u);
    }
}

// ---------------------------------------------------------------------------
// Isochronous IN read-ahead streams
// ---------------------------------------------------------------------------

static void orphan_add(session_t *s, usb_transfer_t *x) {
    if (s->n_orphans < MAX_ORPHANS) {
        s->orphans[s->n_orphans++] = x;
    } else {
        // Should not happen; the completion will find nobody and free it.
        ESP_LOGW(TAG, "orphan list full");
    }
}

static bool orphan_take(session_t *s, usb_transfer_t *x) {
    for (int i = 0; i < s->n_orphans; i++) {
        if (s->orphans[i] == x) {
            s->orphans[i] = s->orphans[--s->n_orphans];
            return true;
        }
    }
    return false;
}

// esp-usb has no support for high-bandwidth (2-3 transactions per
// microframe) isochronous endpoints, but the DWC2 core does: in descriptor
// DMA mode each ISO descriptor simply covers all bytes of one microframe, and
// HCCHAR.EC tells the channel how many transactions to issue. esp-usb never
// programs EC, so set it on the endpoint's channel ourselves. The channel is
// allocated when the interface is claimed and its HCCHAR is not rewritten
// afterwards; it must be idle (not enabled) while we touch it.
static bool iso_set_multicount(uint8_t dev_addr, uint8_t ep_addr, unsigned count) {
    for (int i = 0; i < 16; i++) {
        volatile usb_dwc_host_chan_regs_t *ch = &USB_DWC_HS.host_chans[i];
        usb_dwc_hcchar_reg_t v;
        v.val = ch->hcchar_reg.val;
        if (v.devaddr == dev_addr && v.epnum == (ep_addr & 0x0F) && v.epdir == ((ep_addr & 0x80) ? 1 : 0) &&
            v.eptype == EP_TYPE_ISOC && !v.chena) {
            v.ec = count;
            v.chdis = 0;
            ch->hcchar_reg.val = v.val;
            return true;
        }
    }
    return false;
}

// Stop the read-ahead stream of a slot: cancel its transfers (their
// completions are freed as orphans) and drop buffered data.
static void iso_stop(session_t *s, ep_slot_t *sl) {
    iso_stream_t *st = sl->iso;
    if (st == NULL) {
        return;
    }
    xSemaphoreTake(s_gen_lock, portMAX_DELAY);
    st->active = false;
    sl->iso = NULL;
    xSemaphoreGive(s_gen_lock);

    bool any = false;
    for (int i = 0; i < ISO_NXFER; i++) {
        any |= st->inflight[i];
    }
    if (any) {
        pipe_recover(s->hdl, sl->addr, false); // halt + flush: in-flight transfers complete as CANCELED
    }
    xSemaphoreTake(s_gen_lock, portMAX_DELAY);
    for (int i = 0; i < ISO_NXFER; i++) {
        if (st->xfer[i] == NULL) {
            continue;
        }
        if (st->inflight[i]) {
            orphan_add(s, st->xfer[i]);
        } else {
            usb_host_transfer_free(st->xfer[i]);
        }
    }
    xSemaphoreGive(s_gen_lock);
    ESP_LOGI(TAG, "iso ep %02x stream stopped: %" PRIu32 " packets (%" PRIu32 " tiny, %" PRIu32 " empty), %" PRIu64
             " bytes, %" PRIu32 " dropped, %" PRIu32 " errors",
             sl->addr, st->packets, st->tiny, st->zlps, st->bytes, st->drops, st->errors);
    heap_caps_free(st->ring);
    heap_caps_free(st->ring_len);
    free(st);
}

// Start continuous reception on an ISO IN endpoint. Returns 0 or -errno.
static int32_t iso_start(session_t *s, ep_slot_t *sl, int idx) {
    const unsigned mult = ((sl->mps_raw >> 11) & 0x3) + 1; // transactions per microframe
    if (mult > 3 || (mult > 1 && !iso_set_multicount(s_dev.dev_addr, sl->addr, mult))) {
        if (!sl->iso_warned) {
            ESP_LOGW(TAG, "iso ep %02x: high-bandwidth setup failed (wMaxPacketSize 0x%04x)", sl->addr, sl->mps_raw);
            sl->iso_warned = true;
        }
        return -LX_EINVAL;
    }
    const uint32_t psize = (uint32_t)sl->mps * mult; // bytes per (micro)frame
    uint32_t interval = 1u << ((sl->bintv ? sl->bintv : 1) - 1);
    if (interval > ISO_QTD_LIMIT || sl->mps == 0) {
        ESP_LOGW(TAG, "iso ep %02x: interval %" PRIu32 " not supported", sl->addr, interval);
        return -LX_EINVAL;
    }
    uint32_t pkts = ISO_QTD_LIMIT / interval;
    if (pkts > ISO_MAX_PKTS) {
        pkts = ISO_MAX_PKTS;
    }
    if (pkts > ISO_XFER_BYTES / psize && ISO_XFER_BYTES / psize >= 8) {
        pkts = ISO_XFER_BYTES / psize;
    }

    iso_stream_t *st = (iso_stream_t *)calloc(1, sizeof(*st));
    if (st == NULL) {
        return -LX_ENOMEM;
    }
    st->mps = (uint16_t)psize;
    st->pkts = (uint8_t)pkts;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < s_dev.num_ifaces; i++) {
        if (s_dev.intf_nums[i] == sl->intf && s_dev.ifaces[i].bInterfaceClass == 0x0E &&
            s_dev.ifaces[i].bInterfaceSubClass == 0x02) {
            st->uvc = true;
        }
    }
    xSemaphoreGive(s_lock);
    // A UVC stream only forwards whole frames, so its ring must hold at least
    // one (uncompressed 1080p: 4 MB). Fall back to the default size.
    size_t ring_bytes = ISO_RING_BYTES;
    if (st->uvc && sl->intf < MAX_INTERFACES && s->uvc_frame_size[sl->intf] > ISO_RING_BYTES / 2) {
        ring_bytes = (size_t)s->uvc_frame_size[sl->intf] * 2;
        if (ring_bytes > UVC_RING_MAX) {
            ring_bytes = UVC_RING_MAX;
        }
    }
    st->ring_cap = ring_bytes / st->mps;
    st->ring = (uint8_t *)heap_caps_malloc((size_t)st->ring_cap * st->mps, MALLOC_CAP_SPIRAM);
    if (st->ring == NULL && ring_bytes > ISO_RING_BYTES) {
        st->ring_cap = ISO_RING_BYTES / st->mps;
        st->ring = (uint8_t *)heap_caps_malloc((size_t)st->ring_cap * st->mps, MALLOC_CAP_SPIRAM);
    }
    st->ring_len = (uint16_t *)heap_caps_malloc(st->ring_cap * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (st->ring == NULL || st->ring_len == NULL) {
        heap_caps_free(st->ring);
        heap_caps_free(st->ring_len);
        free(st);
        return -LX_ENOMEM;
    }
    for (int i = 0; i < ISO_NXFER; i++) {
        usb_transfer_t *x = NULL;
        if (usb_host_transfer_alloc((size_t)pkts * st->mps, (int)pkts, &x) != ESP_OK) {
            break;
        }
        x->device_handle = s->hdl;
        x->bEndpointAddress = sl->addr;
        x->callback = xfer_cb;
        x->context = CTX_MAKE(s->gen, 1, i, idx);
        x->timeout_ms = 0;
        x->flags = 0;
        x->num_bytes = (int)(pkts * st->mps);
        for (uint32_t k = 0; k < pkts; k++) {
            x->isoc_packet_desc[k].num_bytes = st->mps;
        }
        st->xfer[i] = x;
    }
    if (st->xfer[0] == NULL) {
        heap_caps_free(st->ring);
        heap_caps_free(st->ring_len);
        free(st);
        return -LX_ENOMEM;
    }

    xSemaphoreTake(s_gen_lock, portMAX_DELAY);
    st->active = true;
    sl->iso = st;
    int started = 0;
    for (int i = 0; i < ISO_NXFER; i++) {
        if (st->xfer[i] && usb_host_transfer_submit(st->xfer[i]) == ESP_OK) {
            st->inflight[i] = true;
            s->n_inflight++;
            started++;
        }
    }
    xSemaphoreGive(s_gen_lock);
    ESP_LOGI(TAG, "iso ep %02x stream started: %u x %u bytes, %" PRIu32 " pkts x %d transfers, interval %" PRIu32
             ", ring %u kB",
             sl->addr, mult, sl->mps, pkts, started, interval, (unsigned)(st->ring_cap * st->mps / 1024));
    if (started == 0) {
        iso_stop(s, sl);
        return -LX_EPIPE;
    }
    return 0;
}

// Move buffered packets into the client's queued URBs (packed, as the wire
// format wants them). Full URBs are answered; with flush_partial, a URB that
// got at least one packet is answered once the ring runs dry.
static void iso_fill(session_t *s, ep_slot_t *sl, bool flush_partial) {
    for (;;) {
        urb_t *u = sl->head;
        iso_stream_t *st = sl->iso;
        if (u == NULL || st == NULL) {
            return;
        }
        bool ring_empty = false;
        // One packet per lock hold, so the completion callback is never
        // blocked for long.
        while (u->iso_filled < u->np) {
            xSemaphoreTake(s_gen_lock, portMAX_DELAY);
            st->notify_pending = false;
            if (st->ring_count == 0) {
                ring_empty = true;
                xSemaphoreGive(s_gen_lock);
                break;
            }
            struct iso_desc *d = &u->iso[u->iso_filled];
            uint32_t n = st->ring_len[st->ring_head];
            const bool failed = n == 0; // error marker
            if (n > d->length) {
                n = d->length; // never overrun the client's packet buffer
            }
            if ((uint32_t)u->iso_bytes + n > (uint32_t)u->len) {
                n = (uint32_t)(u->len - u->iso_bytes);
            }
            memcpy(u->buf + u->iso_bytes, st->ring + (size_t)st->ring_head * st->mps, n);
            st->ring_bytes -= st->ring_len[st->ring_head];
            st->ring_head = (st->ring_head + 1) % st->ring_cap;
            st->ring_count--;
            ring_empty = st->ring_count == 0;
            xSemaphoreGive(s_gen_lock);
            d->actual = n;
            d->status = failed ? -LX_EPROTO : 0;
            u->iso_errs += failed ? 1 : 0;
            u->iso_bytes += (int32_t)n;
            u->iso_filled++;
        }

        if (u->iso_filled == u->np || (flush_partial && ring_empty && u->iso_filled > 0)) {
            slot_pop(sl);
            send_ret_submit_iso(s, u, 0);
            urb_free(s, u);
            continue;
        }
        return;
    }
}

// Fail every URB queued on a slot (used when its endpoint goes away).
static void slot_fail_queued(session_t *s, ep_slot_t *sl, int32_t status) {
    urb_t *u;
    while ((u = slot_pop(sl)) != NULL) {
        send_ret_submit(s, u, status, 0);
        urb_free(s, u);
    }
}

// A UVC camera states the bandwidth it wants in dwMaxPayloadTransferSize of
// its PROBE/COMMIT control, and uvcvideo picks the smallest alt setting that
// offers it. Some cameras under-report: a C920 asks for 944 bytes/microframe
// at 1080p 5 fps and then corrupts almost every frame. The device has this bus
// to itself, so always report the largest alt setting's bandwidth: the camera
// gets the fastest endpoint and the ring absorbs its bursts.
static void uvc_fix_payload_size(session_t *s, urb_t *u) {
    const uint8_t *su = u->setup;
    // GET_CUR, class request to an interface; wValue high byte 1 = VS_PROBE, 2 = VS_COMMIT
    if (su[0] != 0xA1 || su[1] != 0x81 || (su[3] != 1 && su[3] != 2) || u->done < 26) {
        return;
    }
    const uint8_t intf = su[4];
    bool is_vs = false;
    uint32_t best = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < s_dev.num_ifaces; i++) {
        if (s_dev.intf_nums[i] == intf && s_dev.ifaces[i].bInterfaceClass == 0x0E &&
            s_dev.ifaces[i].bInterfaceSubClass == 0x02) {
            is_vs = true;
        }
    }
    for (int i = 0; i < s_dev.num_eps; i++) {
        const ep_desc_info_t *e = &s_dev.eps[i];
        const uint32_t bw = (uint32_t)(e->mps & 0x7FF) * (((e->mps >> 11) & 0x3) + 1);
        if (e->intf == intf && (e->addr & 0x80) && (e->attr & 0x03) == EP_TYPE_ISOC && bw > best) {
            best = bw;
        }
    }
    xSemaphoreGive(s_lock);
    if (!is_vs || best == 0) {
        return;
    }
    uint8_t *f = u->buf + 22;
    uint32_t want = (uint32_t)f[0] | ((uint32_t)f[1] << 8) | ((uint32_t)f[2] << 16) | ((uint32_t)f[3] << 24);
    ESP_LOGD(TAG, "uvc intf %u: %s fmt %u frame %u interval %" PRIu32 " frame size %" PRIu32 " payload %" PRIu32, intf,
             su[3] == 1 ? "probe" : "commit", u->buf[2], u->buf[3],
             (uint32_t)u->buf[4] | ((uint32_t)u->buf[5] << 8) | ((uint32_t)u->buf[6] << 16) | ((uint32_t)u->buf[7] << 24),
             (uint32_t)u->buf[18] | ((uint32_t)u->buf[19] << 8) | ((uint32_t)u->buf[20] << 16) | ((uint32_t)u->buf[21] << 24),
             want);
    if (want != best) {
        f[0] = (uint8_t)best;
        f[1] = (uint8_t)(best >> 8);
        f[2] = 0;
        f[3] = 0;
    }
    (void)s;
}

// Remember the frame size the host committed on a UVC streaming interface
// (SET_CUR VS_COMMIT_CONTROL), to size the stream's ring buffer.
static void uvc_note_commit(session_t *s, const urb_t *u) {
    const uint8_t *su = u->setup;
    if (su[0] != 0x21 || su[1] != 0x01 || su[3] != 2 || u->len < 22 || u->buf == NULL || su[4] >= MAX_INTERFACES) {
        return;
    }
    const uint8_t *f = u->buf + 18;
    s->uvc_frame_size[su[4]] = (uint32_t)f[0] | ((uint32_t)f[1] << 8) | ((uint32_t)f[2] << 16) | ((uint32_t)f[3] << 24);
}

// Host-side follow-up for control requests that reset device-side state.
static void control_post_process(session_t *s, const uint8_t *setup) {
    const uint8_t bm = setup[0], req = setup[1];
    const uint16_t wvalue = (uint16_t)(setup[2] | (setup[3] << 8));
    const uint16_t windex = (uint16_t)(setup[4] | (setup[5] << 8));

    if (bm == 0x02 && req == 0x01 && wvalue == 0) {
        // CLEAR_FEATURE(ENDPOINT_HALT): device toggle is DATA0 again.
        uint8_t ep = (uint8_t)(windex & 0xFF);
        ep_slot_t *sl = &s->slots[slot_index_addr(ep)];
        if ((ep & 0x0F) != 0 && sl->valid) {
            ESP_LOGD(TAG, "clear-halt ep %02x: toggle reset", ep);
            pipe_recover(s->hdl, sl->addr, true);
        }
    } else if (bm == 0x00 && req == 0x09) {
        // SET_CONFIGURATION: every endpoint toggle restarts at DATA0.
        ESP_LOGI(TAG, "SET_CONFIGURATION %u: resetting endpoint toggles", wvalue);
        for (int i = 1; i < NUM_SLOTS; i++) {
            if (s->slots[i].valid) {
                pipe_recover(s->hdl, s->slots[i].addr, true);
            }
        }
    } else if (bm == 0x01 && req == 0x0B) {
        // SET_INTERFACE(intf, alt)
        uint8_t intf = (uint8_t)windex, alt = (uint8_t)wvalue;
        int k = -1;
        for (int i = 0; i < s->n_intfs; i++) {
            if (s->intf_nums[i] == intf) {
                k = i;
            }
        }
        if (k < 0) {
            return;
        }
        // Streams of the old alt setting end here (the client has already
        // unlinked its URBs before sending SET_INTERFACE).
        for (int i = 1; i < NUM_SLOTS; i++) {
            ep_slot_t *sl = &s->slots[i];
            if (sl->valid && sl->intf == intf && sl->type == EP_TYPE_ISOC) {
                iso_stop(s, sl);
                slot_fail_queued(s, sl, -LX_ESHUTDOWN);
            }
        }
        if (s->intf_alt[k] != alt) {
            bool busy = false;
            for (int i = 1; i < NUM_SLOTS; i++) {
                if (s->slots[i].valid && s->slots[i].intf == intf && (s->slots[i].busy || s->slots[i].head)) {
                    busy = true;
                }
            }
            if (busy) {
                ESP_LOGW(TAG, "SET_INTERFACE %u/%u with URBs pending: endpoint map not updated", intf, alt);
            } else {
                usb_host_client_handle_t client = usbhs_get_client();
                for (int i = 1; i < NUM_SLOTS; i++) {
                    ep_slot_t *sl = &s->slots[i];
                    if (sl->valid && sl->intf == intf) {
                        if (sl->xfer) {
                            usb_host_transfer_free(sl->xfer);
                        }
                        memset(sl, 0, sizeof(*sl));
                    }
                }
                // Cancelled ISO transfers must be retired by the client task
                // before esp-usb lets the interface go.
                esp_err_t err = ESP_FAIL;
                for (int tries = 0; tries < 20; tries++) {
                    err = usb_host_interface_release(client, s->hdl, intf);
                    if (err != ESP_ERR_INVALID_STATE) {
                        break;
                    }
                    vTaskDelay(pdMS_TO_TICKS(5));
                }
                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "release intf %u: %s", intf, esp_err_to_name(err));
                }
                err = usb_host_interface_claim(client, s->hdl, intf, alt);
                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "claim intf %u alt %u: %s", intf, alt, esp_err_to_name(err));
                    alt = 0;
                    usb_host_interface_claim(client, s->hdl, intf, 0);
                }
                s->intf_alt[k] = alt;
                build_intf_slots(s, intf, alt);
                ESP_LOGI(TAG, "interface %u now at alt %u", intf, alt);
            }
        }
        for (int i = 1; i < NUM_SLOTS; i++) {
            if (s->slots[i].valid && s->slots[i].intf == intf) {
                pipe_recover(s->hdl, s->slots[i].addr, true);
            }
        }
    }
}

static void handle_xfer_done(session_t *s, const ev_t *ev) {
    if (ev->gen != s->gen) {
        // Completion of a transfer leaked by an earlier session.
        usb_host_transfer_free(ev->xfer);
        return;
    }
    s->n_inflight--;
    if (orphan_take(s, ev->xfer)) {
        usb_host_transfer_free(ev->xfer); // transfer of a stopped ISO stream
        return;
    }
    if (ev->iso) {
        // A live ISO stream transfer the callback could not resubmit.
        iso_stream_t *st = s->slots[ev->slot].iso;
        xSemaphoreTake(s_gen_lock, portMAX_DELAY);
        if (st && st->xfer[ev->xi] == ev->xfer) {
            st->xfer[ev->xi] = NULL;
            st->inflight[ev->xi] = false;
        }
        xSemaphoreGive(s_gen_lock);
        ESP_LOGW(TAG, "iso slot %u: transfer %u dropped out (status %d)", ev->slot, ev->xi,
                 (int)ev->xfer->status);
        usb_host_transfer_free(ev->xfer);
        return;
    }
    const int idx = ev->slot;
    if (idx >= NUM_SLOTS || ev->xfer != s->slots[idx].xfer || !s->slots[idx].busy) {
        ESP_LOGE(TAG, "unexpected completion on slot %d", idx);
        return;
    }
    ep_slot_t *sl = &s->slots[idx];
    sl->busy = false;
    urb_t *u = sl->head;
    usb_transfer_t *x = sl->xfer;
    const usb_transfer_status_t st = x->status;
    if (u == NULL) {
        return;
    }

    int got;
    if (sl->type == EP_TYPE_CTRL) {
        got = x->actual_num_bytes - 8;
        if (got < 0) {
            got = 0;
        }
        if (got > sl->chunk) {
            got = sl->chunk;
        }
        if (got > u->len) {
            got = u->len;
        }
        if (u->is_in && got > 0) {
            memcpy(u->buf, x->data_buffer + 8, (size_t)got);
        }
        u->done = got;
        if (!u->is_in && st == USB_TRANSFER_STATUS_COMPLETED) {
            u->done = u->len < sl->chunk ? u->len : sl->chunk;
        }
    } else {
        got = x->actual_num_bytes;
        if (got > sl->chunk) {
            got = sl->chunk; // device sent more than asked (rounding slack)
        }
        if (got < 0) {
            got = 0;
        }
        if (u->is_in && got > 0) {
            memcpy(u->buf + u->done, x->data_buffer, (size_t)got);
        }
        u->done += got;
    }

    if (s->closing) {
        slot_pop(sl);
        urb_free(s, u);
        return;
    }

    // More chunks to go?
    if (sl->type != EP_TYPE_CTRL && st == USB_TRANSFER_STATUS_COMPLETED && !u->unlinked &&
        u->done < u->len && got == sl->chunk) {
        int32_t e = submit_chunk(s, sl, idx, u);
        if (e == 0) {
            return;
        }
        slot_pop(sl);
        s->n_err++;
        send_ret_submit(s, u, e, u->done);
        urb_free(s, u);
        slot_kick(s, idx);
        return;
    }

    slot_pop(sl);
    if (u->unlinked) {
        send_ret_unlink(s, u->unlink_seq, -LX_ECONNRESET);
    } else {
        int32_t status = map_urb_status(st);
        if (st == USB_TRANSFER_STATUS_COMPLETED) {
            if (sl->type == EP_TYPE_CTRL) {
                control_post_process(s, u->setup);
                if (u->is_in) {
                    uvc_fix_payload_size(s, u);
                } else {
                    uvc_note_commit(s, u);
                }
            } else if (u->is_in && u->done < u->len && (u->flags & URB_SHORT_NOT_OK)) {
                status = -LX_EREMOTEIO;
            }
        } else {
            s->n_err++;
            // STALLs are routine (e.g. mass storage rejecting a SCSI command);
            // anything else is worth a warning.
            const esp_log_level_t lvl = (st == USB_TRANSFER_STATUS_STALL) ? ESP_LOG_DEBUG : ESP_LOG_WARN;
            if (sl->type == EP_TYPE_CTRL) {
                ESP_LOG_LEVEL_LOCAL(lvl, TAG, "seq %" PRIu32 " ctrl %02x %02x -> status %d", u->seqnum,
                                    u->setup[0], u->setup[1], (int)st);
            } else {
                ESP_LOG_LEVEL_LOCAL(lvl, TAG, "seq %" PRIu32 " ep %02x len %" PRId32 " -> status %d (done %" PRId32 ")",
                                    u->seqnum, sl->addr, u->len, (int)st, u->done);
            }
            // esp-usb halts the pipe on STALL/errors; make it usable again
            // (EP0 is recovered by esp-usb itself).
            if (sl->type != EP_TYPE_CTRL && st != USB_TRANSFER_STATUS_NO_DEVICE &&
                st != USB_TRANSFER_STATUS_CANCELED) {
                pipe_recover(s->hdl, sl->addr, false);
            }
        }
        send_ret_submit(s, u, status, u->done);
    }
    urb_free(s, u);
    slot_kick(s, idx);
}

static void handle_submit(session_t *s, urb_t *u) {
    s->n_submit++;
    if (u->status != 0) {
        s->n_err++;
        send_ret_submit(s, u, u->status, 0);
        urb_free(s, u);
        return;
    }
    int idx = slot_index(u->ep, u->is_in);
    ep_slot_t *sl = &s->slots[idx];
    if (sl->valid && sl->type == EP_TYPE_ISOC && u->is_in && u->np > 0) {
        if (sl->iso == NULL) {
            int32_t e = iso_start(s, sl, idx);
            if (e != 0) {
                s->n_err++;
                send_ret_submit(s, u, e, 0);
                urb_free(s, u);
                return;
            }
        }
        if (sl->tail) {
            sl->tail->next = u;
        } else {
            sl->head = u;
        }
        sl->tail = u;
        iso_fill(s, sl, false);
        return;
    }
    if (!sl->valid || sl->type == EP_TYPE_ISOC) {
        ESP_LOGW(TAG, "seq %" PRIu32 ": no usable endpoint %u %s", u->seqnum, u->ep, u->is_in ? "IN" : "OUT");
        s->n_err++;
        send_ret_submit(s, u, sl->valid ? -LX_EINVAL : -LX_EPIPE, 0);
        urb_free(s, u);
        return;
    }
    if (sl->tail) {
        sl->tail->next = u;
    } else {
        sl->head = u;
    }
    sl->tail = u;
    slot_kick(s, idx);
}

static void handle_unlink(session_t *s, uint32_t seq, uint32_t target) {
    s->n_unlink++;
    for (int i = 0; i < NUM_SLOTS; i++) {
        ep_slot_t *sl = &s->slots[i];
        urb_t *prev = NULL;
        for (urb_t *u = sl->head; u != NULL; prev = u, u = u->next) {
            if (u->seqnum != target) {
                continue;
            }
            if (u == sl->head && sl->busy) {
                // On the bus: cancel it; the completion answers RET_UNLINK.
                if (!u->unlinked) {
                    u->unlinked = true;
                    u->unlink_seq = seq;
                    if (sl->type != EP_TYPE_CTRL) {
                        pipe_recover(s->hdl, sl->addr, false);
                    }
                    // Control transfers cannot be cancelled: they finish on
                    // their own and are answered with RET_UNLINK then.
                }
                ESP_LOGD(TAG, "unlink seq %" PRIu32 " (in flight, ep %02x)", target, sl->addr);
                return;
            }
            // Still queued behind another URB: just drop it.
            if (prev) {
                prev->next = u->next;
            } else {
                sl->head = u->next;
            }
            if (sl->tail == u) {
                sl->tail = prev;
            }
            send_ret_unlink(s, seq, -LX_ECONNRESET);
            urb_free(s, u);
            ESP_LOGD(TAG, "unlink seq %" PRIu32 " (queued, ep %02x)", target, sl->addr);
            return;
        }
    }
    // Already answered (or never seen): the unlink comes too late.
    ESP_LOGD(TAG, "unlink seq %" PRIu32 ": not pending", target);
    send_ret_unlink(s, seq, 0);
}

// Log throughput of the active ISO streams every 10 seconds.
static void iso_report(session_t *s) {
    const TickType_t now = xTaskGetTickCount();
    for (int i = 1; i < NUM_SLOTS; i++) {
        iso_stream_t *st = s->slots[i].iso;
        if (st == NULL) {
            continue;
        }
        if (st->rep_tick == 0) {
            st->rep_tick = now; // new stream: first report after a full period
            continue;
        }
        const uint32_t ms = pdTICKS_TO_MS(now - st->rep_tick);
        if (ms < 10000) {
            continue;
        }
        xSemaphoreTake(s_gen_lock, portMAX_DELAY);
        const uint64_t b = st->bytes;
        const uint32_t p = st->packets, d = st->drops, fill = st->ring_count, rb = st->ring_bytes;
        const uint32_t uf = st->uvc_frames, us = st->uvc_skipped, ur = st->uvc_err;
        xSemaphoreGive(s_gen_lock);
        ESP_LOGI(TAG, "iso ep %02x: %" PRIu32 " kB/s, %" PRIu32 " pkt/s, ring %" PRIu32 "/%" PRIu32 " (%" PRIu32
                 " kB), dropped %" PRIu32,
                 s->slots[i].addr, (uint32_t)((b - st->rep_bytes) / ms),
                 (uint32_t)((uint64_t)(p - st->rep_pkts) * 1000 / ms), fill, st->ring_cap, rb / 1024,
                 d - st->rep_drops);
        if (st->uvc) {
            ESP_LOGI(TAG, "iso ep %02x: video frames %" PRIu32 " received, %" PRIu32 " skipped, %" PRIu32
                     " flagged bad by the camera",
                     s->slots[i].addr, uf, us, ur);
        }
        st->rep_tick = now;
        st->rep_bytes = b;
        st->rep_pkts = p;
        st->rep_drops = d;
    }
}

static void worker_task(void *arg) {
    session_t *s = (session_t *)arg;
    ev_t ev;
    for (;;) {
        iso_report(s);
        if (xQueueReceive(s_evq, &ev, pdMS_TO_TICKS(1000)) != pdTRUE) {
            continue;
        }
        if (ev.type != EV_XFER_DONE && ev.type != EV_ISO_DATA) {
            xSemaphoreGive(s_rx_credits);
        }
        if (ev.type == EV_SHUTDOWN) {
            break;
        }
        switch (ev.type) {
        case EV_SUBMIT:
            handle_submit(s, ev.urb);
            break;
        case EV_UNLINK:
            handle_unlink(s, ev.seq, ev.target);
            break;
        case EV_XFER_DONE:
            handle_xfer_done(s, &ev);
            break;
        case EV_ISO_DATA:
            if (ev.gen == s->gen && ev.slot < NUM_SLOTS) {
                iso_fill(s, &s->slots[ev.slot], true);
            }
            break;
        default:
            break;
        }
    }

    // Teardown: cancel everything that is on the bus and wait for the
    // completions so the transfers can be freed safely.
    s->closing = true;
    for (int i = 1; i < NUM_SLOTS; i++) {
        iso_stop(s, &s->slots[i]);
        if (s->slots[i].busy) {
            pipe_recover(s->hdl, s->slots[i].addr, false);
        }
    }
    TickType_t start = xTaskGetTickCount();
    while (s->n_inflight > 0 && (xTaskGetTickCount() - start) < pdMS_TO_TICKS(TEARDOWN_WAIT_MS)) {
        if (xQueueReceive(s_evq, &ev, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (ev.type == EV_XFER_DONE) {
                handle_xfer_done(s, &ev);
            } else if (ev.type == EV_ISO_DATA) {
                // stream already stopped
            } else {
                // No RX events can arrive after EV_SHUTDOWN; drop defensively.
                xSemaphoreGive(s_rx_credits);
                if (ev.type == EV_SUBMIT) {
                    urb_free(s, ev.urb);
                }
            }
        }
    }

    // Stop accepting completions for this session. Transfers still in flight
    // (an EP0 request the device never answers) are freed by xfer_cb.
    xSemaphoreTake(s_gen_lock, portMAX_DELAY);
    s_active_gen = 0;
    xSemaphoreGive(s_gen_lock);

    int leaked = 0;
    for (int i = 0; i < NUM_SLOTS; i++) {
        ep_slot_t *sl = &s->slots[i];
        urb_t *u;
        while ((u = slot_pop(sl)) != NULL) {
            urb_free(s, u);
        }
        if (sl->xfer) {
            if (sl->busy) {
                leaked++;
            } else {
                usb_host_transfer_free(sl->xfer);
            }
            sl->xfer = NULL;
        }
    }
    if (leaked || s->n_inflight > 0) {
        ESP_LOGW(TAG, "%d transfer(s) still in flight at teardown (%d unreturned)", leaked, s->n_inflight);
    }
    s->n_orphans = 0; // any that are still out are freed by xfer_cb
    ESP_LOGI(TAG, "session stats: %" PRIu32 " submits, %" PRIu32 " unlinks, %" PRIu32 " errors/stalls,"
             " internal heap free %u", s->n_submit, s->n_unlink, s->n_err,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    xSemaphoreGive(s->worker_done);
    vTaskDelete(NULL);
}

// ---------------------------------------------------------------------------
// RX side of an import session (runs in the connection task)
// ---------------------------------------------------------------------------

static void post_rx_event(const ev_t *ev) {
    xSemaphoreTake(s_rx_credits, portMAX_DELAY);
    xQueueSend(s_evq, ev, portMAX_DELAY);
}

static bool ep_is_isoc(uint8_t ep_num, bool is_in) {
    if (ep_num == 0) {
        return false;
    }
    uint8_t addr = (uint8_t)((is_in ? 0x80 : 0x00) | ep_num);
    bool iso = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < s_dev.num_eps; i++) {
        if (s_dev.eps[i].addr == addr && (s_dev.eps[i].attr & 0x03) == EP_TYPE_ISOC) {
            iso = true;
        }
    }
    xSemaphoreGive(s_lock);
    return iso;
}

// Read one CMD_SUBMIT body (OUT payload, ISO descriptors) and post it.
// Returns -1 if the connection must be dropped.
static int rx_submit(session_t *s, const usbip_header_t *hdr) {
    const usbip_header_cmd_submit_t *cmd = &hdr->u.cmd_submit;
    const bool is_in = hdr->base.direction == USBIP_DIR_IN;
    const uint32_t ep = hdr->base.ep;
    const int32_t len = cmd->transfer_buffer_length;

    if (ep > 15 || len < 0) {
        ESP_LOGE(TAG, "malformed submit (ep %" PRIu32 ", len %" PRId32 ")", ep, len);
        return -1;
    }
    // Bytes that follow the header on the wire: OUT payload, then (ISO only)
    // one 16-byte descriptor per packet.
    const bool iso = ep_is_isoc((uint8_t)ep, is_in);
    const int32_t np = iso ? cmd->number_of_packets : 0;
    if (iso && (np < 0 || np > ISO_URB_MAX_PKTS)) {
        ESP_LOGE(TAG, "malformed iso submit (%" PRId32 " packets)", np);
        return -1;
    }
    const size_t out_bytes = is_in ? 0 : (size_t)len;

    urb_t *u = (urb_t *)calloc(1, sizeof(urb_t));
    if (u == NULL) {
        return -1;
    }
    u->seqnum = hdr->base.seqnum;
    u->flags = cmd->transfer_flags;
    u->ep = (uint8_t)ep;
    u->is_in = is_in;
    u->len = len;
    u->np = (int)np;
    memcpy(u->setup, cmd->setup, 8);

    int32_t status = 0;
    if (iso && (!is_in || np == 0)) {
        status = -LX_EINVAL; // isochronous OUT is not supported
    } else if (len > URB_MAX_LEN) {
        status = -LX_EMSGSIZE;
    } else if (ep == 0) {
        const uint16_t wlen = (uint16_t)(cmd->setup[6] | ((uint16_t)cmd->setup[7] << 8));
        if (wlen > CONTROL_DATA_CAP || (!is_in && len < wlen)) {
            status = -LX_EINVAL;
        }
    }
    if (__atomic_load_n(&s_rx_urbs, __ATOMIC_RELAXED) >= MAX_URBS) {
        status = -LX_ENOMEM;
    }
    if (status == 0 && len > 0) {
        u->buf = (uint8_t *)malloc((size_t)len);
        if (u->buf == NULL) {
            status = -LX_ENOMEM;
        }
    }

    if (status == 0) {
        if (out_bytes > 0 && recv_full(s->sock, u->buf, out_bytes) != 0) {
            free(u->buf);
            free(u);
            return -1;
        }
    } else {
        free(u->buf);
        u->buf = NULL;
        u->len = 0;
        if (recv_discard(s->sock, out_bytes) != 0) {
            free(u);
            return -1;
        }
    }
    if (np > 0) {
        size_t dbytes = (size_t)np * 16;
        uint8_t *raw = (uint8_t *)malloc(dbytes);
        if (raw == NULL || recv_full(s->sock, raw, dbytes) != 0) {
            free(raw);
            free(u->buf);
            free(u);
            return -1;
        }
        // Kept for error replies too: vhci wants the descriptors back.
        u->iso = (struct iso_desc *)calloc((size_t)np, sizeof(struct iso_desc));
        if (u->iso == NULL) {
            status = -LX_ENOMEM;
        } else {
            for (int i = 0; i < np; i++) {
                u->iso[i].offset = usbip_get_u32(raw + i * 16 + 0);
                u->iso[i].length = usbip_get_u32(raw + i * 16 + 4);
                if ((uint64_t)u->iso[i].offset + u->iso[i].length > (uint64_t)len) {
                    status = -LX_EINVAL;
                }
            }
        }
        free(raw);
    }
    u->status = status;

    __atomic_add_fetch(&s_rx_urbs, 1, __ATOMIC_RELAXED);
    ev_t ev = { .type = EV_SUBMIT, .urb = u };
    post_rx_event(&ev);
    return 0;
}

static void run_session(session_t *s) {
    s->gen = s_next_gen++;
    if (s_next_gen > GEN_MASK) {
        s_next_gen = 1;
    }
    __atomic_store_n(&s_rx_urbs, 0, __ATOMIC_RELAXED);
    xSemaphoreTake(s_gen_lock, portMAX_DELAY);
    s_active_gen = s->gen;
    xSemaphoreGive(s_gen_lock);
    // Refill the RX credits (a previous session may have exited mid-way).
    while (uxSemaphoreGetCount(s_rx_credits) < RX_CREDITS) {
        xSemaphoreGive(s_rx_credits);
    }
    s->worker_done = xSemaphoreCreateBinary();
    if (s->worker_done == NULL ||
        xTaskCreate(worker_task, "usbip_urb", 6144, s, 6, NULL) != pdPASS) {
        ESP_LOGE(TAG, "worker task create failed");
        if (s->worker_done) {
            vSemaphoreDelete(s->worker_done);
        }
        return;
    }

    for (;;) {
        usbip_header_t hdr;
        if (recv_full(s->sock, &hdr, sizeof(hdr)) != 0) {
            break; // peer closed / error / shutdown
        }
        usbip_header_byteswap(&hdr);
        if (hdr.base.command == USBIP_CMD_SUBMIT) {
            if (rx_submit(s, &hdr) != 0) {
                break;
            }
        } else if (hdr.base.command == USBIP_CMD_UNLINK) {
            ev_t ev = {
                .type = EV_UNLINK,
                .seq = hdr.base.seqnum,
                .target = (uint32_t)hdr.u.cmd_unlink.seqnum,
            };
            post_rx_event(&ev);
        } else {
            ESP_LOGE(TAG, "unknown URB command %" PRIu32 ": dropping connection", hdr.base.command);
            break;
        }
    }

    ev_t ev = { .type = EV_SHUTDOWN };
    post_rx_event(&ev);
    xSemaphoreTake(s->worker_done, portMAX_DELAY);
    vSemaphoreDelete(s->worker_done);
    s->worker_done = NULL;
}

// ---------------------------------------------------------------------------
// Connection + listener tasks
// ---------------------------------------------------------------------------

static void conn_task(void *arg) {
    int sock = (int)(intptr_t)arg;

    uint8_t buf[8];
    uint16_t code = 0;
    uint32_t status = 0;
    if (recv_full(sock, buf, sizeof(buf)) == 0 &&
        usbip_unpack_op_common(buf, &code, &status) == 0) {
        if (code == OP_REQ_DEVLIST) {
            handle_devlist(sock);
        } else if (code == OP_REQ_IMPORT) {
            session_t *s = &s_sess;
            if (handle_import(sock, s) == 0) {
                run_session(s);
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_conn_sock = -1;
                xSemaphoreGive(s_lock);
                release_and_close_device(s);
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_session_busy = false;
                xSemaphoreGive(s_lock);
                ESP_LOGI(TAG, "import session ended");
            }
        } else {
            ESP_LOGW(TAG, "unknown request code 0x%04x", code);
        }
    }
    close(sock);
    vTaskDelete(NULL);
}

static void listener_task(void *arg) {
    (void)arg;
    struct sockaddr_in client_addr;
    for (;;) {
        socklen_t len = sizeof(client_addr);
        int sock = accept(s_listen_sock, (struct sockaddr *)&client_addr, &len);
        if (sock < 0) {
            ESP_LOGE(TAG, "accept failed (%d)", errno);
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        ESP_LOGI(TAG, "connection from %s", inet_ntoa(client_addr.sin_addr));

        // Small PDUs must go out immediately (Nagle would add up to 200 ms per
        // reply), dead peers must be noticed, and a stuck send must not block
        // the worker forever.
        int one = 1;
        setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
        int idle = 10, intvl = 5, cnt = 3;
        setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
        setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
        setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
        struct timeval tv = { .tv_sec = SEND_TIMEOUT_S, .tv_usec = 0 };
        setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        if (xTaskCreate(conn_task, "usbip_conn", 6144, (void *)(intptr_t)sock, 5, NULL) != pdPASS) {
            ESP_LOGE(TAG, "connection task create failed");
            close(sock);
        }
    }
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

esp_err_t usbip_server_init(void) {
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        s_gen_lock = xSemaphoreCreateMutex();
        s_evq = xQueueCreate(EVQ_DEPTH, sizeof(ev_t));
        s_rx_credits = xSemaphoreCreateCounting(RX_CREDITS, RX_CREDITS);
        if (s_lock == NULL || s_gen_lock == NULL || s_evq == NULL || s_rx_credits == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    memset(&s_dev, 0, sizeof(s_dev));
    usbhs_set_device_cb(device_cb);
    return ESP_OK;
}

esp_err_t usbip_server_start(void) {
    if (s_listen_sock >= 0) {
        return ESP_OK;
    }
    s_listen_sock = socket(AF_INET, SOCK_STREAM, 0);
    if (s_listen_sock < 0) {
        ESP_LOGE(TAG, "socket() failed");
        return ESP_FAIL;
    }
    int opt = 1;
    setsockopt(s_listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr = { 0 };
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(USBIP_PORT);
    if (bind(s_listen_sock, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        ESP_LOGE(TAG, "bind :%d failed (%d)", USBIP_PORT, errno);
        close(s_listen_sock);
        s_listen_sock = -1;
        return ESP_FAIL;
    }
    if (listen(s_listen_sock, 2) != 0) {
        ESP_LOGE(TAG, "listen failed (%d)", errno);
        close(s_listen_sock);
        s_listen_sock = -1;
        return ESP_FAIL;
    }
    if (xTaskCreate(listener_task, "usbip_lst", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "listener task create failed");
        close(s_listen_sock);
        s_listen_sock = -1;
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "USB/IP server listening on tcp port %d", USBIP_PORT);
    return ESP_OK;
}
