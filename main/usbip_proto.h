// USB/IP protocol v1.1.1 wire format definitions.
//
// All multi-byte fields on the wire are big-endian. The structs below describe
// the wire layout in host (little-endian on ESP32) order; every field that is
// more than one byte wide must be byte-swapped before putting it on the wire
// (and after reading it). The `setup[8]` packet of a control URB is raw USB
// data and is NEVER byte-swapped.
//
// Reference: Linux drivers/usb/usbip (include/uapi/linux/usb/usbip.h and
// drivers/usb/usbip/*.c). Verified field-by-field against those sources.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Protocol constants
// ---------------------------------------------------------------------------

#define USBIP_VERSION 0x0111 // v1.1.1

// op_common request/reply codes (high bit = request)
#define OP_REQUEST 0x8000
#define OP_REPLY   0x0000

#define OP_REQ_DEVLIST (OP_REQUEST | 0x05) // 0x8005
#define OP_REP_DEVLIST (OP_REPLY   | 0x05) // 0x0005
#define OP_REQ_IMPORT  (OP_REQUEST | 0x03) // 0x8003
#define OP_REP_IMPORT  (OP_REPLY   | 0x03) // 0x0003

// op_common status codes
#define ST_OK       0x00
#define ST_NA       0x01
#define ST_DEV_BUSY 0x02
#define ST_DEV_ERR  0x03
#define ST_NODEV    0x04
#define ST_ERROR    0x05

// URB PDU commands
#define USBIP_CMD_SUBMIT 0x0001
#define USBIP_CMD_UNLINK 0x0002
#define USBIP_RET_SUBMIT 0x0003
#define USBIP_RET_UNLINK 0x0004

// URB direction (matches the low bit of a USB endpoint address)
#define USBIP_DIR_OUT 0x00
#define USBIP_DIR_IN  0x01

// Speed values as carried in usbip_usb_device.speed (Linux USB speed enum)
#define USBIP_SPEED_UNKNOWN 0
#define USBIP_SPEED_LOW     1
#define USBIP_SPEED_FULL    2
#define USBIP_SPEED_HIGH    3

// sysfs string sizes used by the wire structs
#define SYSFS_PATH_MAX    256
#define SYSFS_BUS_ID_SIZE 32

// ---------------------------------------------------------------------------
// Wire structures (packed; multi-byte fields are big-endian on the wire)
// ---------------------------------------------------------------------------

#pragma pack(push, 1)

// 8 bytes: sent as the first PDU of every request/reply exchange.
typedef struct {
    uint16_t version; // USBIP_VERSION
    uint16_t code;    // OP_* code
    uint32_t status;  // ST_* (0 for requests)
} usbip_op_common_t;

// 20 bytes: common header of every URB PDU.
typedef struct {
    uint32_t command;   // USBIP_CMD_*/USBIP_RET_*
    uint32_t seqnum;    // per-connection monotonically increasing id
    uint32_t devid;     // (busnum << 16) | devnum; 0 on RET packets
    uint32_t direction; // USBIP_DIR_OUT / USBIP_DIR_IN; 0 on RET packets
    uint32_t ep;        // endpoint number (0 for control); 0 on RET packets
} usbip_header_basic_t;

// 28 bytes: body of USBIP_CMD_SUBMIT.
typedef struct {
    uint32_t transfer_flags;
    int32_t  transfer_buffer_length;
    int32_t  start_frame;
    int32_t  number_of_packets; // > 0 => isochronous
    int32_t  interval;
    uint8_t  setup[8];          // raw setup packet; never byte-swapped
} usbip_header_cmd_submit_t;

// 20 bytes: body of USBIP_RET_SUBMIT.
typedef struct {
    int32_t status;
    int32_t actual_length;
    int32_t start_frame;
    int32_t number_of_packets;
    int32_t error_count;
} usbip_header_ret_submit_t;

// 4 bytes: body of USBIP_CMD_UNLINK (seqnum of the URB to unlink).
typedef struct {
    int32_t seqnum;
} usbip_header_cmd_unlink_t;

// 4 bytes: body of USBIP_RET_UNLINK.
typedef struct {
    int32_t status;
} usbip_header_ret_unlink_t;

// 48 bytes total (20-byte base + 28-byte union).
typedef struct {
    usbip_header_basic_t base;
    union {
        usbip_header_cmd_submit_t cmd_submit;
        usbip_header_ret_submit_t ret_submit;
        usbip_header_cmd_unlink_t cmd_unlink;
        usbip_header_ret_unlink_t ret_unlink;
    } u;
} usbip_header_t;

// 4 bytes: per-interface descriptor in a DEVLIST reply.
typedef struct {
    uint8_t bInterfaceClass;
    uint8_t bInterfaceSubClass;
    uint8_t bInterfaceProtocol;
    uint8_t padding;
} usbip_usb_interface_t;

// 312 bytes: device descriptor in DEVLIST / IMPORT replies.
typedef struct {
    char     path[SYSFS_PATH_MAX];
    char     busid[SYSFS_BUS_ID_SIZE];
    uint32_t busnum;
    uint32_t devnum;
    uint32_t speed; // USBIP_SPEED_*
    uint16_t idVendor;
    uint16_t idProduct;
    uint16_t bcdDevice;
    uint8_t  bDeviceClass;
    uint8_t  bDeviceSubClass;
    uint8_t  bDeviceProtocol;
    uint8_t  bConfigurationValue;
    uint8_t  bNumConfigurations;
    uint8_t  bNumInterfaces;
} usbip_usb_device_t;

#pragma pack(pop)

// Sanity-check the wire layout against the sizes the Linux client expects.
_Static_assert(sizeof(usbip_op_common_t)        == 8,   "op_common must be 8 bytes");
_Static_assert(sizeof(usbip_header_basic_t)     == 20,  "header_basic must be 20 bytes");
_Static_assert(sizeof(usbip_header_cmd_submit_t) == 28, "cmd_submit must be 28 bytes");
_Static_assert(sizeof(usbip_header_ret_submit_t) == 20, "ret_submit must be 20 bytes");
_Static_assert(sizeof(usbip_header_cmd_unlink_t) == 4,  "cmd_unlink must be 4 bytes");
_Static_assert(sizeof(usbip_header_ret_unlink_t) == 4,  "ret_unlink must be 4 bytes");
_Static_assert(sizeof(usbip_header_t)           == 48,  "URB PDU header must be 48 bytes");
_Static_assert(sizeof(usbip_usb_interface_t)    == 4,   "usb_interface must be 4 bytes");
_Static_assert(sizeof(usbip_usb_device_t)       == 312, "usb_device must be 312 bytes");

// ---------------------------------------------------------------------------
// Byte-order helpers (wire is big-endian; ESP32 is little-endian)
// ---------------------------------------------------------------------------

static inline void usbip_put_u16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFF);
}

static inline void usbip_put_u32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v & 0xFF);
}

static inline uint16_t usbip_get_u16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static inline uint32_t usbip_get_u32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static inline int32_t usbip_get_s32(const uint8_t *p) {
    return (int32_t)usbip_get_u32(p);
}

// Byte-swap a multi-byte value in place (host <-> big-endian).
static inline uint16_t usbip_bswap16(uint16_t v) { return (uint16_t)(v >> 8) | (uint16_t)(v << 8); }
static inline uint32_t usbip_bswap32(uint32_t v) {
    return (v >> 24) | ((v >> 8) & 0x0000FF00) | ((v << 8) & 0x00FF0000) | (v << 24);
}

// ---------------------------------------------------------------------------
// Structure-level pack/unpack
// ---------------------------------------------------------------------------

// Serialize an op_common (version is filled in automatically). Returns nothing;
// buf must be at least 8 bytes.
static inline void usbip_pack_op_common(uint8_t *buf, uint16_t code, uint32_t status) {
    usbip_put_u16(buf + 0, USBIP_VERSION);
    usbip_put_u16(buf + 2, code);
    usbip_put_u32(buf + 4, status);
}

// Parse an 8-byte op_common. Returns 0 on success, -1 if the version is wrong.
// On success *code and *status hold host-order values.
static inline int usbip_unpack_op_common(const uint8_t *buf, uint16_t *code, uint32_t *status) {
    uint16_t version = usbip_get_u16(buf + 0);
    if (version != USBIP_VERSION) {
        return -1;
    }
    if (code) {
        *code = usbip_get_u16(buf + 2);
    }
    if (status) {
        *status = usbip_get_u32(buf + 4);
    }
    return 0;
}

// Serialize a 312-byte usbip_usb_device into buf (big-endian on the wire).
// The path/busid strings are copied verbatim (already NUL-terminated by caller).
static inline void usbip_pack_usb_device(uint8_t *buf, const usbip_usb_device_t *dev) {
    memcpy(buf + 0, dev->path, SYSFS_PATH_MAX);
    memcpy(buf + 256, dev->busid, SYSFS_BUS_ID_SIZE);
    usbip_put_u32(buf + 288, dev->busnum);
    usbip_put_u32(buf + 292, dev->devnum);
    usbip_put_u32(buf + 296, dev->speed);
    usbip_put_u16(buf + 300, dev->idVendor);
    usbip_put_u16(buf + 302, dev->idProduct);
    usbip_put_u16(buf + 304, dev->bcdDevice);
    buf[306] = dev->bDeviceClass;
    buf[307] = dev->bDeviceSubClass;
    buf[308] = dev->bDeviceProtocol;
    buf[309] = dev->bConfigurationValue;
    buf[310] = dev->bNumConfigurations;
    buf[311] = dev->bNumInterfaces;
}

// Serialize a 4-byte usbip_usb_interface into buf.
static inline void usbip_pack_usb_interface(uint8_t *buf, const usbip_usb_interface_t *inf) {
    buf[0] = inf->bInterfaceClass;
    buf[1] = inf->bInterfaceSubClass;
    buf[2] = inf->bInterfaceProtocol;
    buf[3] = inf->padding;
}

// Byte-swap every multi-byte field of a URB PDU header, in place, according to
// base.command. Mirrors the kernel's usbip_header_correct_endian(): the 8-byte
// setup packet of a control submit is left untouched. Call this right after
// reading a header off the wire (to get host order) and right before writing
// one out (to get wire order).
static inline void usbip_header_byteswap(usbip_header_t *h) {
    // Normalize the command to host order first. Off the wire (recv path) the
    // field holds the big-endian value; when preparing a reply (send path) it
    // already holds the host value. Switching on the post-swap field would
    // never match on the send path.
    uint32_t cmd = h->base.command;
    if (cmd != USBIP_CMD_SUBMIT && cmd != USBIP_CMD_UNLINK &&
        cmd != USBIP_RET_SUBMIT && cmd != USBIP_RET_UNLINK) {
        cmd = usbip_bswap32(cmd);
    }

    // base
    h->base.command   = usbip_bswap32(h->base.command);
    h->base.seqnum    = usbip_bswap32(h->base.seqnum);
    h->base.devid     = usbip_bswap32(h->base.devid);
    h->base.direction = usbip_bswap32(h->base.direction);
    h->base.ep        = usbip_bswap32(h->base.ep);

    switch (cmd) {
    case USBIP_CMD_SUBMIT:
        h->u.cmd_submit.transfer_flags         = usbip_bswap32(h->u.cmd_submit.transfer_flags);
        h->u.cmd_submit.transfer_buffer_length = (int32_t)usbip_bswap32((uint32_t)h->u.cmd_submit.transfer_buffer_length);
        h->u.cmd_submit.start_frame            = (int32_t)usbip_bswap32((uint32_t)h->u.cmd_submit.start_frame);
        h->u.cmd_submit.number_of_packets      = (int32_t)usbip_bswap32((uint32_t)h->u.cmd_submit.number_of_packets);
        h->u.cmd_submit.interval               = (int32_t)usbip_bswap32((uint32_t)h->u.cmd_submit.interval);
        // u.cmd_submit.setup[8] is raw USB data: do NOT swap.
        break;
    case USBIP_RET_SUBMIT:
        h->u.ret_submit.status            = (int32_t)usbip_bswap32((uint32_t)h->u.ret_submit.status);
        h->u.ret_submit.actual_length     = (int32_t)usbip_bswap32((uint32_t)h->u.ret_submit.actual_length);
        h->u.ret_submit.start_frame       = (int32_t)usbip_bswap32((uint32_t)h->u.ret_submit.start_frame);
        h->u.ret_submit.number_of_packets = (int32_t)usbip_bswap32((uint32_t)h->u.ret_submit.number_of_packets);
        h->u.ret_submit.error_count       = (int32_t)usbip_bswap32((uint32_t)h->u.ret_submit.error_count);
        break;
    case USBIP_CMD_UNLINK:
        h->u.cmd_unlink.seqnum = (int32_t)usbip_bswap32((uint32_t)h->u.cmd_unlink.seqnum);
        break;
    case USBIP_RET_UNLINK:
        h->u.ret_unlink.status = (int32_t)usbip_bswap32((uint32_t)h->u.ret_unlink.status);
        break;
    default:
        break;
    }
}

#ifdef __cplusplus
}
#endif