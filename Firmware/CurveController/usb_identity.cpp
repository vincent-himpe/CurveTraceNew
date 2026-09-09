#include "usb_identity.h"

extern "C" {
#include "usbd_desc.h"
#include "usbd_ctlreq.h"
}

//----------------------------------------------------------------------------
// Identity
//----------------------------------------------------------------------------

static const char PRODUCT_STRING[] = "CT9084";

// 8 hex characters from the first CRC pass, 4 from the second.
static const uint8_t SERIAL_LEN = 12;

static char    serialStr[SERIAL_LEN + 1];
static uint8_t serialDesc[2 + SERIAL_LEN * 2];          // USB string descriptors
static uint16_t serialDescLen = 0;                      // are UTF-16LE, hence *2
static uint8_t  productDesc[2 + (sizeof(PRODUCT_STRING) - 1) * 2];
static uint16_t productDescLen = 0;

static char hexDigit(uint8_t v)
{
    v &= 0x0Fu;
    return (char)(v < 10U ? ('0' + v) : ('A' + (v - 10U)));
}

//----------------------------------------------------------------------------
// Serial number derived from the full 96 bit UID
//
// ST's Get_SerialNum() is not safe to rely on. It folds UID[0]+UID[2] into the
// first eight characters and takes the last four from the TOP sixteen bits of
// UID[1] -- which are LOT_NUM[23:8], identical across an entire lot. WAF_NUM,
// UID[1] bits 7:0, is discarded outright. Two dice at the same X/Y position on
// different wafers of one lot therefore get byte-identical serials.
//
// So the serial is derived here instead: two hardware CRC32 passes over all
// three UID words, the second with the words rotated so it is a genuinely
// independent function of the same input. Every one of the 96 UID bits reaches
// both passes, which is the whole point -- WAF_NUM is no longer thrown away, so
// same-lot different-wafer dice can no longer collide.
//
// Forty-eight bits of output. Birthday bound at ten thousand units is about
// 2e-7. Twenty-four characters would make it exactly zero if that is ever
// wanted; USB permits up to 126, and the twelve character convention is a Mass
// Storage rule that does not bind a CDC device.
//
// The G4 CRC unit comes out of reset as CRC-32 (0x04C11DB7), init 0xFFFFFFFF,
// no input or output bit reversal, so no configuration is needed beyond the
// clock and the reset.
//----------------------------------------------------------------------------
static void deriveSerial(void)
{
    const uint32_t w0 = *(volatile uint32_t *)(UID_BASE + 0U);
    const uint32_t w1 = *(volatile uint32_t *)(UID_BASE + 4U);
    const uint32_t w2 = *(volatile uint32_t *)(UID_BASE + 8U);

    __HAL_RCC_CRC_CLK_ENABLE();

    CRC->CR = CRC_CR_RESET;
    CRC->DR = w0;  CRC->DR = w1;  CRC->DR = w2;
    const uint32_t a = CRC->DR;

    CRC->CR = CRC_CR_RESET;
    CRC->DR = w2;  CRC->DR = w0;  CRC->DR = w1;
    const uint32_t b = CRC->DR;

    for (uint8_t i = 0; i < 8; i++) {
        serialStr[i] = hexDigit((uint8_t)(a >> (28 - 4 * i)));
    }
    for (uint8_t i = 0; i < 4; i++) {
        serialStr[8 + i] = hexDigit((uint8_t)(b >> (28 - 4 * i)));
    }
    serialStr[SERIAL_LEN] = '\0';
}

//----------------------------------------------------------------------------
// Descriptor hooks
//
// USBD_Desc is the core's table of descriptor callbacks. Swapping two entries
// is enough; everything else keeps the stock implementation.
//----------------------------------------------------------------------------

static uint8_t *serialDescriptorHook(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    *length = serialDescLen;
    return serialDesc;
}

static uint8_t *productDescriptorHook(USBD_SpeedTypeDef speed, uint16_t *length)
{
    (void)speed;
    *length = productDescLen;
    return productDesc;
}

void usbIdentityBegin(void)
{
    deriveSerial();

    // USBD_GetString does the UTF-16LE conversion and writes the descriptor
    // header, so nothing has to be encoded by hand. Local buffers are used
    // rather than the core's USBD_StringSerial, which is a fixed 26 bytes.
    USBD_GetString((uint8_t *)serialStr,      serialDesc,  &serialDescLen);
    USBD_GetString((uint8_t *)PRODUCT_STRING, productDesc, &productDescLen);

    USBD_Desc.GetSerialStrDescriptor  = serialDescriptorHook;
    USBD_Desc.GetProductStrDescriptor = productDescriptorHook;
}

const char *usbSerialString(void)  { return serialStr; }
const char *usbProductString(void) { return PRODUCT_STRING; }
