/*
 * The USB device stack on the host: the ST USB device library
 * (Middlewares/ST/STM32_USB_Device_Library: core, control requests and the
 * CDC class) with the firmware's descriptors and CDC interface
 * (USB_DEVICE/App), built against the real STM32F4 headers. The low-level
 * driver (USB_DEVICE/Target/usbd_conf.c, which needs the HAL) is replaced
 * by the recording USBD_LL_* functions below. C, like the code under test.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"
#include "usbd_ctlreq.h"
#include "usbd_desc.h"

/* ---- checks ---- */

static int failures;

static void check(int ok, const char *what) {
    if (!ok) {
        fprintf(stderr, "FAIL: %s\n", what);
        failures++;
    }
}

/* ---- the low-level driver, recorded ---- */

USBD_HandleTypeDef hUsbDeviceHS; /* usb_device.c's, which needs the HAL */

static struct {
    USBD_HandleTypeDef *last_dev; /* the device of the last call */
    uint8_t *last_buf;            /* the buffer of the last transfer */
    uint8_t last_stall;
    int stalls;
    int transmits;
    uint32_t last_transmit_size;
    int receives;
    void *static_block;
} ll;

USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *pdev) {
    ll.last_dev = pdev;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *pdev) {
    ll.last_dev = pdev;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *pdev) {
    ll.last_dev = pdev;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *pdev) {
    ll.last_dev = pdev;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr, uint8_t ep_type, uint16_t ep_mps) {
    ll.last_dev = pdev;
    (void)ep_addr;
    (void)ep_type;
    (void)ep_mps;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr) {
    ll.last_dev = pdev;
    (void)ep_addr;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr) {
    ll.last_dev = pdev;
    (void)ep_addr;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr) {
    ll.last_dev = pdev;
    ll.last_stall = ep_addr;
    ll.stalls++;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr) {
    ll.last_dev = pdev;
    (void)ep_addr;
    return USBD_OK;
}
uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr) {
    ll.last_dev = pdev;
    (void)ep_addr;
    return 0U;
}
USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *pdev, uint8_t dev_addr) {
    ll.last_dev = pdev;
    (void)dev_addr;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *pdev, uint8_t ep_addr, uint8_t *pbuf, uint32_t size) {
    ll.last_dev = pdev;
    (void)ep_addr;
    ll.last_buf = pbuf;
    ll.transmits++;
    ll.last_transmit_size = size;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *pdev, uint8_t ep_addr, uint8_t *pbuf, uint32_t size) {
    ll.last_dev = pdev;
    (void)ep_addr;
    ll.last_buf = pbuf;
    (void)size;
    ll.receives++;
    return USBD_OK;
}
uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *pdev, uint8_t ep_addr) {
    ll.last_dev = pdev;
    (void)ep_addr;
    return 0U;
}
void USBD_LL_Delay(uint32_t Delay) { (void)Delay; }

/* usbd_conf.c's one static block for the class data. */
void *USBD_static_malloc(uint32_t size) {
    (void)size;
    return ll.static_block;
}
void USBD_static_free(void *p) { (void)p; }

/* ---- a class that records which of its callbacks run ---- */

static struct {
    USBD_HandleTypeDef *last_dev; /* the device the last callback was for */
    int ep0_rx_ready;
    int ep0_tx_sent;
    int data_in;
    int data_out;
    int sof;
    int iso_in;
    int iso_out;
    int deinit;
} calls;

static uint8_t class_deinit(USBD_HandleTypeDef *pdev, uint8_t cfgidx) {
    calls.last_dev = pdev;
    (void)cfgidx;
    calls.deinit++;
    return USBD_OK;
}
static uint8_t class_ep0_tx_sent(USBD_HandleTypeDef *pdev) {
    calls.last_dev = pdev;
    calls.ep0_tx_sent++;
    return USBD_OK;
}
static uint8_t class_ep0_rx_ready(USBD_HandleTypeDef *pdev) {
    calls.last_dev = pdev;
    calls.ep0_rx_ready++;
    return USBD_OK;
}
static uint8_t class_data_in(USBD_HandleTypeDef *pdev, uint8_t epnum) {
    calls.last_dev = pdev;
    (void)epnum;
    calls.data_in++;
    return USBD_OK;
}
static uint8_t class_data_out(USBD_HandleTypeDef *pdev, uint8_t epnum) {
    calls.last_dev = pdev;
    (void)epnum;
    calls.data_out++;
    return USBD_OK;
}
static uint8_t class_sof(USBD_HandleTypeDef *pdev) {
    calls.last_dev = pdev;
    calls.sof++;
    return USBD_OK;
}
static uint8_t class_iso_in(USBD_HandleTypeDef *pdev, uint8_t epnum) {
    calls.last_dev = pdev;
    (void)epnum;
    calls.iso_in++;
    return USBD_OK;
}
static uint8_t class_iso_out(USBD_HandleTypeDef *pdev, uint8_t epnum) {
    calls.last_dev = pdev;
    (void)epnum;
    calls.iso_out++;
    return USBD_OK;
}

static USBD_ClassTypeDef recording_class = {
    .DeInit = class_deinit,
    .EP0_TxSent = class_ep0_tx_sent,
    .EP0_RxReady = class_ep0_rx_ready,
    .DataIn = class_data_in,
    .DataOut = class_data_out,
    .SOF = class_sof,
    .IsoINIncomplete = class_iso_in,
    .IsoOUTIncomplete = class_iso_out,
};
static USBD_ClassTypeDef silent_class; /* every callback NULL */

/* A device in state, with class; ep0 ready to finish a transfer in either direction. */
static void device(USBD_HandleTypeDef *dev, uint8_t state, USBD_ClassTypeDef *cls) {
    memset(dev, 0, sizeof(*dev));
    memset(&calls, 0, sizeof(calls));
    dev->dev_state = state;
    dev->pClass = cls;
    dev->ep_in[0].maxpacket = 64U;
    dev->ep_out[0].maxpacket = 64U;
}

/* ---- tests ---- */

/* usbd_core.c calls a class callback only in the configured state, and only if the class has one. */
static void test_core_callbacks(void) {
    static const struct {
        uint8_t state;
        int with_callbacks;
        int expect_calls;
    } cases[] = {
        {USBD_STATE_CONFIGURED, 1, 1},
        {USBD_STATE_CONFIGURED, 0, 0},
        {USBD_STATE_DEFAULT, 1, 0},
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        USBD_HandleTypeDef dev;
        device(&dev, cases[i].state, cases[i].with_callbacks ? &recording_class : &silent_class);
        const int n = cases[i].expect_calls;
        uint8_t data[8] = {0};

        dev.ep0_state = USBD_EP0_DATA_OUT;
        dev.ep_out[0].rem_length = 8U;
        check(USBD_LL_DataOutStage(&dev, 0U, data) == USBD_OK && calls.ep0_rx_ready == n, "EP0_RxReady");
        check(USBD_LL_DataOutStage(&dev, 1U, data) == USBD_OK && calls.data_out == n, "DataOut");

        dev.ep0_state = USBD_EP0_DATA_IN;
        dev.ep_in[0].rem_length = 8U;
        dev.ep_in[0].total_length = 8U;
        check(USBD_LL_DataInStage(&dev, 0U, data) == USBD_OK && calls.ep0_tx_sent == n, "EP0_TxSent");
        check(USBD_LL_DataInStage(&dev, 1U, data) == USBD_OK && calls.data_in == n, "DataIn");

        check(USBD_LL_SOF(&dev) == USBD_OK && calls.sof == n, "SOF");
        check(n == 0 || calls.last_dev == &dev, "callbacks get the device");
        check(USBD_LL_IsoINIncomplete(&dev, 1U) == USBD_OK && calls.iso_in == n, "IsoINIncomplete");
        check(USBD_LL_IsoOUTIncomplete(&dev, 1U) == USBD_OK && calls.iso_out == n, "IsoOUTIncomplete");
    }
}

/* A reset de-initialises the class only when it has class data and a DeInit. */
static void test_core_reset(void) {
    static uint32_t class_data;
    USBD_HandleTypeDef dev;
    device(&dev, USBD_STATE_CONFIGURED, &recording_class);
    dev.pClassData = &class_data;
    check(USBD_LL_Reset(&dev) == USBD_OK && calls.deinit == 1, "reset de-initialises the class");
    device(&dev, USBD_STATE_CONFIGURED, &recording_class);
    check(USBD_LL_Reset(&dev) == USBD_OK && calls.deinit == 0, "no class data, no DeInit");
    device(&dev, USBD_STATE_CONFIGURED, &silent_class);
    dev.pClassData = &class_data;
    check(USBD_LL_Reset(&dev) == USBD_OK && dev.dev_state == USBD_STATE_DEFAULT, "a class without DeInit is left");
}

/* A setup packet is little-endian on the wire. */
static void test_parse_setup(void) {
    uint8_t packet[8] = {0x21, 0x20, 0x34, 0x12, 0x78, 0x56, 0x07, 0x00};
    USBD_SetupReqTypedef req;
    USBD_ParseSetupRequest(&req, packet);
    check(req.bmRequest == 0x21 && req.bRequest == 0x20, "request type and request");
    check(req.wValue == 0x1234 && req.wIndex == 0x5678 && req.wLength == 7, "value, index and length");
}

/* SET_FEATURE(ENDPOINT_HALT) stalls a non-control endpoint, with no data stage, when configured. */
static void test_endpoint_halt(void) {
    static const struct {
        uint16_t feature;
        uint8_t ep;
        uint16_t length;
        int stalls;
    } cases[] = {
        {USB_FEATURE_EP_HALT, 0x81U, 0U, 1}, {USB_FEATURE_REMOTE_WAKEUP, 0x81U, 0U, 0},
        {USB_FEATURE_EP_HALT, 0x00U, 0U, 0}, {USB_FEATURE_EP_HALT, 0x80U, 0U, 0},
        {USB_FEATURE_EP_HALT, 0x81U, 1U, 0},
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        USBD_HandleTypeDef dev;
        device(&dev, USBD_STATE_CONFIGURED, &silent_class);
        USBD_SetupReqTypedef req = {
            .bmRequest = USB_REQ_TYPE_STANDARD | USB_REQ_RECIPIENT_ENDPOINT,
            .bRequest = USB_REQ_SET_FEATURE,
            .wValue = cases[i].feature,
            .wIndex = cases[i].ep,
            .wLength = cases[i].length,
        };
        memset(&ll, 0, sizeof(ll));
        (void)USBD_StdEPReq(&dev, &req);
        check((ll.stalls == 1 && ll.last_stall == cases[i].ep) == (cases[i].stalls == 1), "endpoint halt");
    }
}

/* SET_FEATURE(DEVICE_REMOTE_WAKEUP) arms remote wake-up. */
static void test_remote_wakeup(void) {
    USBD_HandleTypeDef dev;
    device(&dev, USBD_STATE_CONFIGURED, &silent_class);
    USBD_SetupReqTypedef req = {
        .bmRequest = USB_REQ_TYPE_STANDARD | USB_REQ_RECIPIENT_DEVICE,
        .bRequest = USB_REQ_SET_FEATURE,
        .wValue = USB_FEATURE_REMOTE_WAKEUP,
    };
    (void)USBD_StdDevReq(&dev, &req);
    check(dev.dev_remote_wakeup == 1U, "remote wake-up armed");
}

/* A string descriptor as text: its UTF-16LE code units, which must all be ASCII. */
static int descriptor_is(const uint8_t *desc, uint16_t length, const char *text) {
    const size_t n = strlen(text);
    if (length != 2U * n + 2U || desc[0] != length || desc[1] != USB_DESC_TYPE_STRING) {
        return 0;
    }
    for (size_t i = 0; i < n; i++) {
        if (desc[2 + 2 * i] != (uint8_t)text[i] || desc[3 + 2 * i] != 0U) {
            return 0;
        }
    }
    return 1;
}

/* The HS strings are the same at either speed. */
static void test_string_descriptors(void) {
    static const USBD_SpeedTypeDef speeds[] = {USBD_SPEED_HIGH, USBD_SPEED_FULL};
    for (size_t i = 0; i < sizeof speeds / sizeof speeds[0]; i++) {
        uint16_t length = 0;
        const uint8_t *desc = HS_Desc.GetProductStrDescriptor(speeds[i], &length);
        check(descriptor_is(desc, length, "STM32 Virtual ComPort"), "product string");
        desc = HS_Desc.GetConfigurationStrDescriptor(speeds[i], &length);
        check(descriptor_is(desc, length, "CDC Config"), "configuration string");
        desc = HS_Desc.GetInterfaceStrDescriptor(speeds[i], &length);
        check(descriptor_is(desc, length, "CDC Interface"), "interface string");
    }
}

/* The serial number is the chip's unique ID in hex: (ID1 + ID3) then the top half of ID2. */
static void test_serial_number(void) {
    /* Map the unique ID registers where the STM32F4 has them. */
    const uintptr_t page = UID_BASE & ~(uintptr_t)0xFFFU;
    void *mapped = mmap((void *)page, 0x1000U, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE,
                        -1, 0);
    check(mapped == (void *)page, "unique ID registers mapped");
    if (mapped != (void *)page) {
        return;
    }
    volatile uint32_t *uid = (volatile uint32_t *)UID_BASE;
    uid[0] = 0x12340000U;
    uid[1] = 0xABCD5678U;
    uid[2] = 0x0000BEEFU;
    uint16_t length = 0;
    const uint8_t *desc = HS_Desc.GetSerialStrDescriptor(USBD_SPEED_HIGH, &length);
    check(descriptor_is(desc, length, "1234BEEFABCD"), "serial number from the unique ID");
    munmap(mapped, 0x1000U);
}

/* ---- descriptors that say which one was asked for ---- */

/* Each descriptor is its own length, then its type; the first byte says which it is. */
static uint8_t desc_buf[8][4];

static uint8_t *desc_of(int which, uint16_t length, uint16_t *out_length) {
    desc_buf[which][0] = (uint8_t)which;
    *out_length = length;
    return desc_buf[which];
}
static uint8_t *device_desc(USBD_SpeedTypeDef speed, uint16_t *length) {
    (void)speed;
    return desc_of(0, 4U, length);
}
static uint8_t *langid_desc(USBD_SpeedTypeDef speed, uint16_t *length) {
    (void)speed;
    return desc_of(1, 4U, length);
}
static uint8_t *maker_desc(USBD_SpeedTypeDef speed, uint16_t *length) {
    (void)speed;
    return desc_of(2, 4U, length);
}
static uint8_t *product_desc(USBD_SpeedTypeDef speed, uint16_t *length) {
    (void)speed;
    return desc_of(3, 4U, length);
}
static uint8_t *serial_desc(USBD_SpeedTypeDef speed, uint16_t *length) {
    (void)speed;
    return desc_of(4, 4U, length);
}
static uint8_t *config_str_desc(USBD_SpeedTypeDef speed, uint16_t *length) {
    (void)speed;
    return desc_of(5, 4U, length);
}
static uint8_t *empty_interface_desc(USBD_SpeedTypeDef speed, uint16_t *length) {
    (void)speed;
    return desc_of(6, 0U, length); /* a descriptor of no bytes */
}
static uint8_t *hs_config_desc(uint16_t *length) { return desc_of(1, 4U, length); }
static uint8_t *fs_config_desc(uint16_t *length) { return desc_of(2, 4U, length); }
static uint8_t *other_speed_desc(uint16_t *length) { return desc_of(3, 4U, length); }
static uint8_t *qualifier_desc(uint16_t *length) { return desc_of(4, 4U, length); }

static USBD_DescriptorsTypeDef all_descs = {
    .GetDeviceDescriptor = device_desc,
    .GetLangIDStrDescriptor = langid_desc,
    .GetManufacturerStrDescriptor = maker_desc,
    .GetProductStrDescriptor = product_desc,
    .GetSerialStrDescriptor = serial_desc,
    .GetConfigurationStrDescriptor = config_str_desc,
    .GetInterfaceStrDescriptor = empty_interface_desc,
};
static USBD_DescriptorsTypeDef device_desc_only = {.GetDeviceDescriptor = device_desc};
static USBD_ClassTypeDef desc_class = {
    .GetHSConfigDescriptor = hs_config_desc,
    .GetFSConfigDescriptor = fs_config_desc,
    .GetOtherSpeedConfigDescriptor = other_speed_desc,
    .GetDeviceQualifierDescriptor = qualifier_desc,
};

/* GET_DESCRIPTOR sends the descriptor asked for, cut to the request's length, or stalls ep0. */
static void test_get_descriptor(void) {
    enum { STALL = -1, STATUS = -2 };
    static const struct {
        uint16_t value;
        uint16_t length;
        USBD_SpeedTypeDef speed;
        USBD_DescriptorsTypeDef *descs;
        int sent;          /* index of the descriptor sent, or STALL or STATUS */
        uint32_t size;     /* bytes sent */
        uint8_t type_byte; /* what the library wrote over its type byte, when it does */
    } cases[] = {
        {0x0100U, 64U, USBD_SPEED_HIGH, &all_descs, 0, 4U, 0U},
        {0x0100U, 2U, USBD_SPEED_HIGH, &all_descs, 0, 2U, 0U},
        {0x0100U, 0U, USBD_SPEED_HIGH, &all_descs, STATUS, 0U, 0U},
        {0x0200U, 64U, USBD_SPEED_HIGH, &all_descs, 1, 4U, USB_DESC_TYPE_CONFIGURATION},
        {0x0200U, 64U, USBD_SPEED_FULL, &all_descs, 2, 4U, USB_DESC_TYPE_CONFIGURATION},
        {0x0300U, 64U, USBD_SPEED_HIGH, &all_descs, 1, 4U, 0U},
        {0x0301U, 64U, USBD_SPEED_HIGH, &all_descs, 2, 4U, 0U},
        {0x0302U, 64U, USBD_SPEED_HIGH, &all_descs, 3, 4U, 0U},
        {0x0303U, 64U, USBD_SPEED_HIGH, &all_descs, 4, 4U, 0U},
        {0x0304U, 64U, USBD_SPEED_HIGH, &all_descs, 5, 4U, 0U},
        {0x0305U, 64U, USBD_SPEED_HIGH, &all_descs, STALL, 0U, 0U}, /* no bytes to send */
        {0x0306U, 64U, USBD_SPEED_HIGH, &all_descs, STALL, 0U, 0U}, /* no user strings */
        {0x0300U, 64U, USBD_SPEED_HIGH, &device_desc_only, STALL, 0U, 0U},
        {0x0302U, 64U, USBD_SPEED_HIGH, &device_desc_only, STALL, 0U, 0U},
        {0x0600U, 64U, USBD_SPEED_HIGH, &all_descs, 4, 4U, 0U},
        {0x0600U, 64U, USBD_SPEED_FULL, &all_descs, STALL, 0U, 0U},
        {0x0700U, 64U, USBD_SPEED_HIGH, &all_descs, 3, 4U, USB_DESC_TYPE_OTHER_SPEED_CONFIGURATION},
        {0x0700U, 64U, USBD_SPEED_FULL, &all_descs, STALL, 0U, 0U},
        {0x0900U, 64U, USBD_SPEED_HIGH, &all_descs, STALL, 0U, 0U},
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        USBD_HandleTypeDef dev;
        device(&dev, USBD_STATE_CONFIGURED, &desc_class);
        dev.pDesc = cases[i].descs;
        dev.dev_speed = cases[i].speed;
        USBD_SetupReqTypedef req = {
            .bmRequest = USB_REQ_TYPE_STANDARD | USB_REQ_RECIPIENT_DEVICE,
            .bRequest = USB_REQ_GET_DESCRIPTOR,
            .wValue = cases[i].value,
            .wLength = cases[i].length,
        };
        memset(&ll, 0, sizeof(ll));
        memset(desc_buf, 0xFF, sizeof(desc_buf));
        (void)USBD_StdDevReq(&dev, &req);
        char what[64];
        snprintf(what, sizeof what, "GET_DESCRIPTOR 0x%04X, case %zu", (unsigned)cases[i].value, i);
        if (cases[i].sent == STALL) {
            check(ll.stalls == 2 && ll.transmits == 0, what);
        } else if (cases[i].sent == STATUS) {
            check(ll.stalls == 0 && ll.transmits == 1 && ll.last_transmit_size == 0U && ll.last_buf == NULL, what);
        } else {
            const uint8_t *sent = ll.last_buf;
            check(ll.stalls == 0 && ll.transmits == 1 && ll.last_transmit_size == cases[i].size && sent != NULL &&
                      sent[0] == (uint8_t)cases[i].sent,
                  what);
            check(cases[i].type_byte == 0U || (sent != NULL && sent[1] == cases[i].type_byte), what);
        }
    }
}

/* The CDC interface keeps the line coding the host sets, and gives it back. */
static void test_line_coding(void) {
    uint8_t coding[7] = {0};
    check(USBD_Interface_fops_HS.Control(CDC_GET_LINE_CODING, coding, sizeof coding) == USBD_OK, "get line coding");
    static const uint8_t initial[7] = {0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08};
    check(memcmp(coding, initial, sizeof coding) == 0, "115200 8N1 until the host sets one");

    uint8_t set[7] = {0x80, 0x25, 0x00, 0x00, 0x02, 0x02, 0x07}; /* 9600 baud, 2 stop bits, even, 7 bits */
    check(USBD_Interface_fops_HS.Control(CDC_SET_LINE_CODING, set, sizeof set) == USBD_OK, "set line coding");
    memset(coding, 0, sizeof coding);
    (void)USBD_Interface_fops_HS.Control(CDC_GET_LINE_CODING, coding, sizeof coding);
    check(memcmp(coding, set, sizeof coding) == 0, "the host's line coding comes back");

    uint8_t short_set[3] = {1, 2, 3};
    (void)USBD_Interface_fops_HS.Control(CDC_SET_LINE_CODING, short_set, sizeof short_set);
    memset(coding, 0, sizeof coding);
    (void)USBD_Interface_fops_HS.Control(CDC_GET_LINE_CODING, coding, sizeof coding);
    check(memcmp(coding, set, sizeof coding) == 0, "a short SET_LINE_CODING is ignored");
}

/* The CDC class on a configured device: transmit, busy, and receive. */
static void test_cdc_transfers(void) {
    static USBD_CDC_HandleTypeDef cdc;
    memset(&cdc, 0, sizeof(cdc));
    ll.static_block = &cdc;
    device(&hUsbDeviceHS, USBD_STATE_CONFIGURED, &USBD_CDC);
    hUsbDeviceHS.dev_speed = USBD_SPEED_HIGH;
    check(USBD_CDC_RegisterInterface(&hUsbDeviceHS, &USBD_Interface_fops_HS) == USBD_OK, "interface registered");
    check(USBD_CDC.Init(&hUsbDeviceHS, 0U) == USBD_OK && hUsbDeviceHS.pClassData == &cdc, "class data allocated");

    uint8_t text[5] = {'h', 'e', 'l', 'l', 'o'};
    memset(&ll, 0, sizeof(ll));
    check(CDC_Transmit_HS(text, sizeof text) == USBD_OK && ll.transmits == 1 && ll.last_transmit_size == 5U,
          "a transmit goes out on the IN endpoint");
    check(ll.last_dev == &hUsbDeviceHS && ll.last_buf == text, "from the device's CDC buffer");
    check(CDC_Transmit_HS(text, sizeof text) == USBD_BUSY && ll.transmits == 1, "busy while one is in flight");

    cdc.RxLength = 4U;
    const int before = ll.receives;
    check(USBD_Interface_fops_HS.Receive(cdc.RxBuffer, &cdc.RxLength) == USBD_OK && ll.receives == before + 1,
          "a received packet re-arms the OUT endpoint");
    ll.static_block = NULL;
}

int main(void) {
    test_core_callbacks();
    test_core_reset();
    test_parse_setup();
    test_endpoint_halt();
    test_remote_wakeup();
    test_string_descriptors();
    test_get_descriptor();
    test_serial_number();
    test_line_coding();
    test_cdc_transfers();
    if (failures != 0) {
        fprintf(stderr, "%d expectation(s) failed\n", failures);
        return EXIT_FAILURE;
    }
    puts("all USB tests passed");
    return EXIT_SUCCESS;
}
