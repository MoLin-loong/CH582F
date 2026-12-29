#include "HAL.h"
#include "usb_debug.h"

#define PACKET_SIZE 64u
#define CDC_SET_LINE_CODING 0x20u
#define CDC_GET_LINE_CODING 0x21u
#define CDC_SET_CONTROL_LINE_STATE 0x22u

/* Local diagnostic device using the WCH SDK CDC example VID/PID. */
static const uint8_t device_descriptor[] = {
    18, 1, 0x00, 0x02, 0x02, 0x02, 0, PACKET_SIZE,
    0x86, 0x1a, 0x40, 0x80, 0x00, 0x01, 0, 1, 2, 1,
};
static const uint8_t config_descriptor[] = {
    9, 2, 67, 0, 2, 1, 0, 0x80, 50,
    9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01,
    5, 0x24, 0x01, 0x00, 1,
    4, 0x24, 0x02, 0x02,
    5, 0x24, 0x06, 0, 1,
    7, 5, 0x82, 0x03, 8, 0, 16,
    9, 4, 1, 0, 2, 0x0a, 0, 0, 0,
    7, 5, 0x01, 0x02, PACKET_SIZE, 0, 0,
    7, 5, 0x81, 0x02, PACKET_SIZE, 0, 0,
};
static const uint8_t lang_descriptor[] = {4, 3, 0x09, 0x04};
static const uint8_t product_descriptor[] = {
    40, 3, 'A', 0, 'I', 0, ' ', 0, 'R', 0, 'e', 0, 'f', 0, 'a', 0, 'c', 0, 'e', 0,
    ' ', 0, 'U', 0, 'S', 0, 'B', 0, ' ', 0, 'D', 0, 'e', 0, 'b', 0, 'u', 0, 'g', 0,
};
static uint8_t serial_descriptor[26] = {26, 3};
static uint8_t line_coding[7] = {0x00, 0xc2, 0x01, 0, 0, 0, 8};
static const uint8_t zeros[2];

static _Alignas(4) uint8_t control_buffer[PACKET_SIZE];
static _Alignas(4) uint8_t data_buffer[2 * PACKET_SIZE];
static _Alignas(4) uint8_t interrupt_buffer[PACKET_SIZE];
static const uint8_t *control_data;
static uint16_t control_remaining;
static uint8_t control_request;
static uint8_t pending_address;
static volatile uint8_t configuration;
static volatile uint8_t sending;
static volatile uint8_t broadcast_requested;
static uint8_t control_response;

static void reset_endpoints(void)
{
    R8_USB_DEV_AD = 0;
    R8_UEP0_CTRL = UEP_R_RES_ACK | UEP_T_RES_NAK;
    R8_UEP1_CTRL = RB_UEP_AUTO_TOG | UEP_R_RES_ACK | UEP_T_RES_NAK;
    R8_UEP2_CTRL = RB_UEP_AUTO_TOG | UEP_T_RES_NAK;
    control_remaining = 0;
    configuration = 0;
    sending = FALSE;
    broadcast_requested = FALSE;
}

static void send_control_packet(void)
{
    uint8_t length = control_remaining > PACKET_SIZE ? PACKET_SIZE : (uint8_t)control_remaining;
    if (length) {
        tmos_memcpy(control_buffer, control_data, length);
        control_data += length;
        control_remaining -= length;
    }
    R8_UEP0_T_LEN = length;
}

static uint16_t get_descriptor(uint16_t value)
{
    switch (value) {
        case 0x0100: control_data = device_descriptor; return sizeof(device_descriptor);
        case 0x0200: control_data = config_descriptor; return sizeof(config_descriptor);
        case 0x0300: control_data = lang_descriptor; return sizeof(lang_descriptor);
        case 0x0301: control_data = product_descriptor; return sizeof(product_descriptor);
        case 0x0302: control_data = serial_descriptor; return sizeof(serial_descriptor);
        default: return 0;
    }
}

static void setup_control(void)
{
    const uint16_t value = BUILD_UINT16(control_buffer[2], control_buffer[3]);
    const uint16_t requested = BUILD_UINT16(control_buffer[6], control_buffer[7]);
    uint16_t available = 0;
    control_remaining = 0;
    control_request = control_buffer[1];
    switch (control_request) {
        case USB_GET_DESCRIPTOR:
            available = get_descriptor(value);
            if (!available) {
                goto stall;
            }
            break;
        case USB_SET_ADDRESS:
            pending_address = value & 0x7fu;
            break;
        case USB_SET_CONFIGURATION:
            configuration = (uint8_t)value;
            break;
        case USB_GET_CONFIGURATION:
            control_response = configuration;
            control_data = &control_response;
            available = 1;
            break;
        case USB_GET_STATUS:
            control_data = zeros;
            available = sizeof(zeros);
            break;
        case USB_GET_INTERFACE:
            control_data = zeros;
            available = 1;
            break;
        case USB_SET_INTERFACE:
            break;
        case CDC_GET_LINE_CODING:
            control_data = line_coding;
            available = sizeof(line_coding);
            break;
        case CDC_SET_LINE_CODING:
            R8_UEP0_CTRL = RB_UEP_R_TOG | RB_UEP_T_TOG | UEP_R_RES_ACK | UEP_T_RES_NAK;
            return;
        case CDC_SET_CONTROL_LINE_STATE:
            break;
        default:
            goto stall;
    }
    control_remaining = available < requested ? available : requested;
    send_control_packet();
    R8_UEP0_CTRL = RB_UEP_R_TOG | RB_UEP_T_TOG | UEP_R_RES_ACK | UEP_T_RES_ACK;
    return;

stall:
    R8_UEP0_CTRL = UEP_R_RES_STALL | UEP_T_RES_STALL;
}

__INTERRUPT
__HIGH_CODE
void USB_IRQHandler(void)
{
    const uint8_t flags = R8_USB_INT_FG;
    if (flags & RB_UIF_BUS_RST) {
        reset_endpoints();
    } else if (flags & RB_UIF_TRANSFER) {
        const uint8_t status = R8_USB_INT_ST;
        /* On USB1 the token field can retain its previous value during SETUP. */
        if (status & RB_UIS_SETUP_ACT) {
            setup_control();
            R8_USB_INT_FG = RB_UIF_TRANSFER;
            return;
        }
        switch (status & (MASK_UIS_TOKEN | MASK_UIS_ENDP)) {
            case UIS_TOKEN_IN:
                if (control_remaining) {
                    send_control_packet();
                    R8_UEP0_CTRL ^= RB_UEP_T_TOG;
                } else {
                    if (control_request == USB_SET_ADDRESS) {
                        R8_USB_DEV_AD = pending_address;
                    }
                    R8_UEP0_CTRL = UEP_R_RES_ACK | UEP_T_RES_NAK;
                }
                break;
            case UIS_TOKEN_OUT:
                if (control_request == CDC_SET_LINE_CODING && R8_USB_RX_LEN == sizeof(line_coding)) {
                    tmos_memcpy(line_coding, control_buffer, sizeof(line_coding));
                    R8_UEP0_T_LEN = 0;
                    R8_UEP0_CTRL = RB_UEP_T_TOG | UEP_R_RES_ACK | UEP_T_RES_ACK;
                } else {
                    R8_UEP0_CTRL = UEP_R_RES_ACK | UEP_T_RES_NAK;
                }
                break;
            case UIS_TOKEN_IN | 1u:
                R8_UEP1_CTRL = (R8_UEP1_CTRL & ~MASK_UEP_T_RES) | UEP_T_RES_NAK;
                sending = FALSE;
                break;
            case UIS_TOKEN_OUT | 1u:
                if ((status & RB_UIS_TOG_OK) && R8_USB_RX_LEN == 1 && data_buffer[0] == 'a') {
                    broadcast_requested = TRUE;
                }
                break;
            default:
                break;
        }
    }
    R8_USB_INT_FG = flags & (RB_UIF_BUS_RST | RB_UIF_TRANSFER | RB_UIF_SUSPEND);
}

void UsbDebug_Init(void)
{
    static const char hex[] = "0123456789ABCDEF";
    _Alignas(4) uint8_t address[B_ADDR_LEN];
    GetMACAddress(address);
    for (uint8_t i = 0; i < B_ADDR_LEN; ++i) {
        const uint8_t octet = address[B_ADDR_LEN - 1u - i];
        serial_descriptor[2u + 4u * i] = hex[octet >> 4];
        serial_descriptor[4u + 4u * i] = hex[octet & 0x0fu];
    }
    R8_USB_CTRL = 0;
    R8_UEP4_1_MOD = RB_UEP1_RX_EN | RB_UEP1_TX_EN;
    R8_UEP2_3_MOD = RB_UEP2_TX_EN;
    R16_UEP0_DMA = (uint16_t)(uintptr_t)control_buffer;
    R16_UEP1_DMA = (uint16_t)(uintptr_t)data_buffer;
    R16_UEP2_DMA = (uint16_t)(uintptr_t)interrupt_buffer;
    reset_endpoints();
    R16_PIN_ANALOG_IE |= RB_PIN_USB_IE | RB_PIN_USB_DP_PU;
    R8_USB_INT_FG = 0xff;
    R8_USB_INT_EN = RB_UIE_TRANSFER | RB_UIE_BUS_RST;
    R8_UDEV_CTRL = RB_UD_PD_DIS | RB_UD_PORT_EN;
    R8_USB_CTRL = RB_UC_DEV_PU_EN | RB_UC_INT_BUSY | RB_UC_DMA_EN;
    PFIC_EnableIRQ(USB_IRQn);
}

void UsbDebug_Stop(void)
{
    PFIC_DisableIRQ(USB_IRQn);
    configuration = 0;
    sending = FALSE;
    R8_USB_INT_EN = 0;
    R8_USB_CTRL = 0;
    R8_UDEV_CTRL = RB_UD_PD_DIS;
    R16_PIN_ANALOG_IE &= ~(RB_PIN_USB_IE | RB_PIN_USB_DP_PU);
}

uint8_t UsbDebug_TryWrite(const char *text, uint8_t length)
{
    if (!configuration || length == 0 || length > PACKET_SIZE) {
        return FALSE;
    }
    PFIC_DisableIRQ(USB_IRQn);
    const uint8_t ready = configuration && !sending;
    if (ready) {
        tmos_memcpy(data_buffer + PACKET_SIZE, text, length);
        sending = TRUE;
        DevEP1_IN_Deal(length);
    }
    PFIC_EnableIRQ(USB_IRQn);
    return ready;
}

uint8_t UsbDebug_TakeBroadcastRequest(void)
{
    const uint8_t requested = broadcast_requested;
    broadcast_requested = FALSE;
    return requested;
}
