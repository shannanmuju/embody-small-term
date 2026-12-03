#include "ssd1306.h"
#include "app_day4.h"
#include "cmsis_os2.h"
#include "i2c.h"
#include <string.h>

#define OLED_I2C_ADDR   0x78u          /* 0x3C << 1 */

static volatile uint32_t last_response_ms;
static volatile uint8_t responded;

uint8_t OLED_IsOnline(void)
{
  return responded && HAL_GetTick() - last_response_ms < 1200U;
}

static HAL_StatusTypeDef oled_transmit(const uint8_t *data, uint16_t size)
{
  if (osMutexAcquire(I2cMutex, 10U) != osOK)
  {
    return HAL_BUSY;
  }
  HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&hi2c3, OLED_I2C_ADDR,
                                                      (uint8_t *)data, size, 5U);
  if (status == HAL_OK)
  {
    last_response_ms = HAL_GetTick();
    responded = 1U;
  }
  (void)osMutexRelease(I2cMutex);
  return status;
}

static void oled_cmd(uint8_t c)
{
  const uint8_t tx[] = { 0x00U, c };
  (void)oled_transmit(tx, sizeof(tx));
}

static void oled_setpos(uint8_t x, uint8_t page)
{
  const uint8_t tx[] = { 0x00U, (uint8_t)(0xB0U | (page & 0x07U)),
                         (uint8_t)(x & 0x0FU),
                         (uint8_t)(0x10U | ((x >> 4) & 0x0FU)) };
  (void)oled_transmit(tx, sizeof(tx));
}

void OLED_Init(void)
{
  static const uint8_t seq[] = {
    0xAE,             /* display off            */
    0xD5, 0x80,       /* clock divide           */
    0xA8, 0x3F,       /* multiplex = 63         */
    0xD3, 0x00,       /* display offset         */
    0x40,             /* start line 0           */
    0x8D, 0x14,       /* charge pump on         */
    0x20, 0x02,       /* page addressing mode   */
    0xA1,             /* segment remap          */
    0xC8,             /* COM scan dec           */
    0xDA, 0x12,       /* COM pins               */
    0x81, 0xCF,       /* contrast               */
    0xD9, 0xF1,       /* pre-charge             */
    0xDB, 0x40,       /* VCOMH                  */
    0xA4,             /* resume RAM content     */
    0xA6,             /* normal display         */
    0xAF              /* display on             */
  };
  uint32_t i;
  (void)osDelay(80U);

  for (i = 0; i < sizeof(seq); i++)
  {
    oled_cmd(seq[i]);
  }
  OLED_Clear();
}

void OLED_Clear(void)
{
  uint8_t tx[129] = { 0x40U };

  for (uint8_t page = 0U; page < 8U; page++)
  {
    oled_setpos(0U, page);
    (void)oled_transmit(tx, sizeof(tx));
  }
}

/* 5x7 font : column data, bit0 = top row */
static const uint8_t *font5x7(char c)
{
  static const uint8_t sp[5]  = {0x00,0x00,0x00,0x00,0x00};
  static const uint8_t pct[5] = {0x23,0x13,0x08,0x64,0x62};
  static const uint8_t plus[5]= {0x08,0x08,0x3E,0x08,0x08};
  static const uint8_t col[5] = {0x00,0x36,0x36,0x00,0x00};
  static const uint8_t dot[5] = {0x00,0x60,0x60,0x00,0x00};
  static const uint8_t dash[5]= {0x08,0x08,0x08,0x08,0x08};
  static const uint8_t d0[5] = {0x3E,0x51,0x49,0x45,0x3E};
  static const uint8_t d1[5] = {0x00,0x42,0x7F,0x40,0x00};
  static const uint8_t d2[5] = {0x42,0x61,0x51,0x49,0x46};
  static const uint8_t d3[5] = {0x21,0x41,0x45,0x4B,0x31};
  static const uint8_t d4[5] = {0x18,0x14,0x12,0x7F,0x10};
  static const uint8_t d5[5] = {0x27,0x45,0x45,0x45,0x39};
  static const uint8_t d6[5] = {0x3C,0x4A,0x49,0x49,0x30};
  static const uint8_t d7[5] = {0x01,0x71,0x09,0x05,0x03};
  static const uint8_t d8[5] = {0x36,0x49,0x49,0x49,0x36};
  static const uint8_t d9[5] = {0x06,0x49,0x49,0x29,0x1E};
  static const uint8_t A[5]  = {0x7E,0x11,0x11,0x11,0x7E};
  static const uint8_t C[5]  = {0x3E,0x41,0x41,0x41,0x22};
  static const uint8_t D[5]  = {0x7F,0x41,0x41,0x22,0x1C};
  static const uint8_t E[5]  = {0x7F,0x49,0x49,0x49,0x41};
  static const uint8_t F[5]  = {0x7F,0x09,0x09,0x09,0x01};
  static const uint8_t H[5]  = {0x7F,0x08,0x08,0x08,0x7F};
  static const uint8_t I[5]  = {0x00,0x41,0x7F,0x41,0x00};
  static const uint8_t L[5]  = {0x7F,0x40,0x40,0x40,0x40};
  static const uint8_t M[5]  = {0x7F,0x02,0x0C,0x02,0x7F};
  static const uint8_t N[5]  = {0x7F,0x04,0x08,0x10,0x7F};
  static const uint8_t O[5]  = {0x3E,0x41,0x41,0x41,0x3E};
  static const uint8_t P[5]  = {0x7F,0x09,0x09,0x09,0x06};
  static const uint8_t R[5]  = {0x7F,0x09,0x19,0x29,0x46};
  static const uint8_t S[5]  = {0x46,0x49,0x49,0x49,0x31};
  static const uint8_t T[5]  = {0x01,0x01,0x7F,0x01,0x01};
  static const uint8_t V[5]  = {0x1F,0x20,0x40,0x20,0x1F};
  static const uint8_t W[5]  = {0x3F,0x40,0x38,0x40,0x3F};
  static const uint8_t X[5]  = {0x63,0x14,0x08,0x14,0x63};
  static const uint8_t Y[5]  = {0x07,0x08,0x70,0x08,0x07};
  static const uint8_t Z[5]  = {0x61,0x51,0x49,0x45,0x43};

  switch (c)
  {
    case ' ': return sp;
    case '%': return pct;
    case '+': return plus;
    case ':': return col;
    case '.': return dot;
    case '-': return dash;
    case '0': return d0;
    case '1': return d1;
    case '2': return d2;
    case '3': return d3;
    case '4': return d4;
    case '5': return d5;
    case '6': return d6;
    case '7': return d7;
    case '8': return d8;
    case '9': return d9;
    case 'A': return A;
    case 'C': return C;
    case 'D': return D;
    case 'E': return E;
    case 'F': return F;
    case 'H': return H;
    case 'I': return I;
    case 'L': return L;
    case 'M': return M;
    case 'N': return N;
    case 'O': return O;
    case 'P': return P;
    case 'R': return R;
    case 'S': return S;
    case 'T': return T;
    case 'V': return V;
    case 'W': return W;
    case 'X': return X;
    case 'Y': return Y;
    case 'Z': return Z;
    default:  return sp;
  }
}

static void oled_write_string(uint8_t x, uint8_t page, const char *str,
                              uint8_t clear_tail)
{
  uint16_t column = x;
  uint8_t tx[129];
  uint16_t length = 1U;

  if ((x >= 128u) || (page >= 8u) || (str == NULL))
  {
    return;
  }

  tx[0] = 0x40U;
  /* Clip at the right edge; never let the controller wrap text to column 0. */
  while ((*str != '\0') && ((column + 6u) <= 128u))
  {
    const uint8_t *g = font5x7(*str++);
    uint8_t i;
    for (i = 0; i < 5u; i++)
    {
      tx[length++] = g[i];
    }
    tx[length++] = 0x00u;
    column += 6u;
  }
  /* Clear in the same write, so shorter values cannot leave old digits behind. */
  while ((clear_tail != 0u) && (column < 128u))
  {
    tx[length++] = 0x00u;
    column++;
  }
  oled_setpos(x, page);
  (void)oled_transmit(tx, length);
}

void OLED_ShowString(uint8_t x, uint8_t page, const char *str)
{
  oled_write_string(x, page, str, 0u);
}

void OLED_ShowLine(uint8_t page, const char *str)
{
  oled_write_string(0u, page, str, 1u);
}
