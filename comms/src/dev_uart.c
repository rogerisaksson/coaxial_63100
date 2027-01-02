/** dev_uart.c - The three serial ports; the only file touching a USART. */
#include "comms_limits.h"
#include "board.h"
#include "board_irq.h"
#include "dev_serial.h"

#include "main.h"
#include "board_units.h"

/* Defined in main.c by the MX_*_Init functions. */
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart5;

#define DEV_ERR_FLAGS (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)
#define DEV_ERR_CLEAR (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF)
/* The most characters a purge takes, and the wait for a transmitter: a twentieth of a second's cycles. */
#define DEV_PURGE_CAP 32U
#define DEV_TX_DIV    20U
#define DEV_ECHO_SPAN 2U
/** What came back for a byte sent (echo_one): nothing, another byte, the byte itself. */
#define ECHO_NONE     0U
#define ECHO_OTHER    1U
#define ECHO_SAME     2U

typedef struct
{
  uint8_t  byte;
  uint32_t tick;      /**< DWT->CYCCNT when the character arrived */
} dev_stamped_t;

struct dev_port
{
  UART_HandleTypeDef *uart;
  bool                echoes;      /**< RS485 with RE tied low */
  bool                interrupt;   /**< receives through the ISR below */
  IRQn_Type           irq;
  const char         *name;

  volatile dev_stamped_t ring[DEV_RING];
  volatile uint16_t      head;     /**< written by the ISR */
  volatile uint16_t      tail;     /**< written by the main loop */
  volatile bool          faulted;
  volatile uint32_t      dropped;  /**< bytes the ring had no room for */
};

static dev_port_t s_ports[DEV_UART_COUNT] =
{
  { .echoes = false, .interrupt = true,  .irq = USART3_IRQn,
    .name = "USART3" },
  { .echoes = true,  .interrupt = true,  .irq = USART2_IRQn,
    .name = "USART2" },
  { .echoes = true,  .interrupt = true,  .irq = UART5_IRQn,
    .name = "UART5"  },
};

static dev_serial_t s_devs[DEV_UART_COUNT];
static bool         s_built;

/* A byte and its tick into the ring, or counted as dropped when the main
   loop is not draining - said so rather than overwritten. */
static void ring_push(dev_port_t *p, uint8_t byte, uint32_t tick)
{
  const uint16_t next = (uint16_t)((p->head + 1U) % DEV_RING);

  if (next != p->tail)
  {
    p->ring[p->head].byte = byte;
    p->ring[p->head].tick = tick;
    p->head = next;
  }
  else
  {
    p->dropped++;
  }
}

/* The oldest byte and its tick out of the ring; false on an empty one. */
static bool ring_pop(dev_port_t *p, uint8_t *byte, uint32_t *tick)
{
  const bool have = (p->tail != p->head);

  if (have)
  {
    *byte = p->ring[p->tail].byte;
    *tick = p->ring[p->tail].tick;
    p->tail = (uint16_t)((p->tail + 1U) % DEV_RING);
  }
  return have;
}

/* The whole interrupt. */
static void on_irq(dev_port_t *p)
{
  USART_TypeDef *u = p->uart->Instance;
  const uint32_t isr = u->ISR;

  if ((isr & DEV_ERR_FLAGS) != 0U)
  {
    u->ICR = DEV_ERR_CLEAR;
    p->faulted = true;
  }

  if ((isr & USART_ISR_RXNE_RXFNE) != 0U)
  {
    const uint32_t tick = DWT->CYCCNT;
    const uint8_t  byte = (uint8_t)(u->RDR & 0xFFU);

    ring_push(p, byte, tick);
  }
}

/* The vector table's (startup_stm32h753xx.s), declared where they are defined. */
void USART3_IRQHandler(void);
void USART2_IRQHandler(void);
void UART5_IRQHandler(void);

/* Port 0 is USART3, the debug probe's VCP - the wire the host and the
   console both use. */
void USART3_IRQHandler(void)
{
  on_irq(&s_ports[0]);
}

void USART2_IRQHandler(void)
{
  on_irq(&s_ports[1]);
}

void UART5_IRQHandler(void)
{
  on_irq(&s_ports[2]);
}

static bool u_get(dev_port_t *p, uint8_t *byte, uint32_t *tick)
{
  USART_TypeDef *u = p->uart->Instance;
  const bool polled = !p->interrupt && ((u->ISR & USART_ISR_RXNE_RXFNE) != 0U);

  if (polled)
  {
    /* The polled fallback. */
    *tick = DWT->CYCCNT;
    *byte = (uint8_t)(u->RDR & 0xFFU);
  }
  return p->interrupt ? ring_pop(p, byte, tick) : polled;
}

static bool u_fault(dev_port_t *p)
{
  USART_TypeDef *u = p->uart->Instance;
  const bool caught = p->interrupt && p->faulted;
  const bool polled = !p->interrupt && ((u->ISR & DEV_ERR_FLAGS) != 0U);

  if (caught)
  {
    p->faulted = false;      /* the ISR already cleared the hardware flags */
  }
  if (polled)
  {
    /* Clear the flags first, then drop the byte that came with them. */
    u->ICR = DEV_ERR_CLEAR;
  }
  if (polled && ((u->ISR & USART_ISR_RXNE_RXFNE) != 0U))
  {
    (void)u->RDR;
  }
  return caught || polled;
}

static void u_purge(dev_port_t *p)
{
  USART_TypeDef *u = p->uart->Instance;
  const uint32_t masked = Board_IrqHold();

  u->ICR = DEV_ERR_CLEAR;

  for (uint32_t spins = 0U;
       (spins < DEV_PURGE_CAP) && ((u->ISR & USART_ISR_RXNE_RXFNE) != 0U);
       spins++)
  {
    (void)u->RDR;
  }

  p->tail    = p->head;
  p->faulted = false;
  Board_IrqRelease(masked);
}

/* The status `flag` awaited for `limit` cycles at the most, the pump and the acquisition kept going: whether it came. */
static bool u_awaited(const USART_TypeDef *u, uint32_t flag, uint32_t limit)
{
  const uint32_t t0 = DWT->CYCCNT;
  bool late = false;

  while (!late && ((u->ISR & flag) == 0U))
  {
    late = (uint32_t)(DWT->CYCCNT - t0) > limit;
    if (!late)
    {
      Board_StoKeepalive();
      Board_DaqPoll();
    }
  }
  return !late;
}

static void u_put(dev_port_t *p, const uint8_t *data, uint16_t len)
{
  USART_TypeDef *u = p->uart->Instance;
  const uint32_t limit = (SystemCoreClock / DEV_TX_DIV) + 1U;
  bool sent = true;
  bool put_any = false;

  /* Register level like the receive side, and for a second reason on top of
     that one: HAL_UART_Transmit blocks for the whole frame. */
  for (uint16_t i = 0U; sent && (i < len); i++)
  {
    sent = u_awaited(u, USART_ISR_TXE_TXFNF, limit);
    if (sent)
    {
      u->TDR = data[i];
      put_any = true;
    }
  }

  if (put_any)
  {
    (void)u_awaited(u, USART_ISR_TC, limit);
  }

  /* Everything just sent came back in on the RS485 ports, through the
     interrupt and into the ring. */
  if (put_any && p->echoes)
  {
    u_purge(p);
  }
}

static uint32_t u_ticks(dev_port_t *ctx)
{
  (void)ctx;
  /* Raw cycle counter, enabled at boot by ClockStability_Init(). */
  return DWT->CYCCNT;
}

static uint32_t u_ticks_per_us(dev_port_t *ctx)
{
  (void)ctx;
  const uint32_t per = SystemCoreClock / US_PER_S;
  return (per == 0U) ? 1U : per;
}

/** Receive on interrupt. */
static void arm_rx_irq(const dev_port_t *p)
{
  HAL_NVIC_SetPriority(p->irq, 5U, 0U);
  HAL_NVIC_EnableIRQ(p->irq);
  SET_BIT(p->uart->Instance->CR1, USART_CR1_RXNEIE_RXFNEIE);
  SET_BIT(p->uart->Instance->CR3, USART_CR3_EIE);
}

/** Built on first use rather than as a static initialiser: huart2, huart3
    and huart5 are not constant expressions. */
static void build_ports(void)
{
  s_ports[0].uart = &huart3;
  s_ports[1].uart = &huart2;
  s_ports[2].uart = &huart5;

  for (uint8_t i = 0U; i < DEV_UART_COUNT; i++)
  {
    s_devs[i].get          = u_get;
    s_devs[i].fault        = u_fault;
    s_devs[i].put          = u_put;
    s_devs[i].ticks        = u_ticks;
    s_devs[i].ticks_per_us = u_ticks_per_us;
    s_devs[i].purge        = u_purge;
    s_devs[i].ctx          = &s_ports[i];

    if (s_ports[i].interrupt)
    {
      arm_rx_irq(&s_ports[i]);
    }
  }

  s_built = true;
}

const dev_serial_t *dev_uart(uint8_t index)
{
  const bool here = index < DEV_UART_COUNT;

  if (here && !s_built)
  {
    build_ports();
  }
  return here ? &s_devs[index] : NULL;
}

/** Send one byte and wait for one back: ECHO_NONE, ECHO_OTHER or ECHO_SAME. */
static uint8_t echo_one(const dev_serial_t *dev, uint8_t byte)
{
  dev_port_t *p = dev->ctx;
  uint8_t got = 0U;
  uint32_t tick = 0U;
  uint8_t came = ECHO_NONE;

  u_purge(dev->ctx);
  (void)HAL_UART_Transmit(p->uart, &byte, 1U, 10U);

  const uint32_t start = HAL_GetTick();

  while ((came == ECHO_NONE) && ((uint32_t)(HAL_GetTick() - start) <= DEV_ECHO_SPAN))
  {
    if (u_get(dev->ctx, &got, &tick))
    {
      came = (got == byte) ? ECHO_SAME : ECHO_OTHER;
    }
    else
    {
      Board_StoKeepalive();
    }
  }
  return came;
}

uint8_t dev_uart_echo(uint8_t index, uint8_t *seen)
{
  /* Four patterns, one byte at a time. */
  static const uint8_t DEV_ECHO_PATTERN[4] = { 0x00U, 0xFFU, 0x5AU, 0xA5U };
  const dev_serial_t *dev = dev_uart(index);
  uint8_t matched = 0U;
  uint8_t back = 0U;

  for (uint8_t i = 0U; (dev != NULL) && (i < 4U); i++)
  {
    const uint8_t came = echo_one(dev, DEV_ECHO_PATTERN[i]);

    back = (uint8_t)(back + ((came != ECHO_NONE) ? 1U : 0U));
    matched = (came == ECHO_SAME) ? (matched | (uint8_t)(1U << i)) : matched;
  }
  if (dev != NULL)
  {
    u_purge(dev->ctx);
  }
  if ((dev != NULL) && (seen != NULL))
  {
    *seen = back;
  }
  return matched;
}

uint32_t dev_uart_dropped(uint8_t index)
{
  return (index < DEV_UART_COUNT) ? s_ports[index].dropped : 0U;
}

const char *dev_uart_name(uint8_t index)
{
  return (index < DEV_UART_COUNT) ? s_ports[index].name : "?";
}

bool dev_uart_rs485(uint8_t index)
{
  return (index < DEV_UART_COUNT) && s_ports[index].echoes;
}

bool dev_uart_rx_pending(void)
{
  bool pending = false;

  for (uint8_t i = 0U; i < DEV_UART_COUNT; i++)
  {
    if ((s_ports[i].head != s_ports[i].tail) || s_ports[i].faulted)
    {
      pending = true;
      break;
    }
  }
  return pending;
}

/* The RS485 pair's runtime rate. */
static uint32_t s_rs485_baud = DEV_UART_BAUD;

uint32_t dev_uart_baud(void)
{
  return DEV_UART_BAUD;
}

uint32_t dev_uart_port_baud(uint8_t index)
{
  /* Index 0 is USART3, the debug probe's VCP: 115200 whatever the record
     says, so a mistyped rate cannot take the recovery path with it. */
  return (index == 0U) ? DEV_UART_BAUD : s_rs485_baud;
}

bool dev_uart_set_rs485_baud(uint32_t baud)
{
  /* Re-init both RS485 ports at the asked rate. */
  UART_HandleTypeDef *pair[2] = { &huart2, &huart5 };
  bool ok = (baud >= LINK_RS485_BAUD_LEAST) && (baud <= LINK_RS485_BAUD_MOST);
  uint8_t reinit = 0U;

  for (uint8_t i = 0U; ok && (i < 2U); i++)
  {
    pair[i]->Init.BaudRate = baud;
    reinit++;
    ok = (HAL_RS485Ex_Init(pair[i], UART_DE_POLARITY_HIGH, 0U, 0U) == HAL_OK)
         && (HAL_UARTEx_SetTxFifoThreshold(pair[i], UART_TXFIFO_THRESHOLD_1_8) == HAL_OK)
         && (HAL_UARTEx_SetRxFifoThreshold(pair[i], UART_RXFIFO_THRESHOLD_1_8) == HAL_OK)
         && (HAL_UARTEx_DisableFifoMode(pair[i]) == HAL_OK);
  }

  s_rs485_baud = ok ? baud : s_rs485_baud;
  for (uint8_t i = 1U; s_built && (i <= reinit) && (i < DEV_UART_COUNT); i++)
  {
    if (s_ports[i].interrupt)
    {
      arm_rx_irq(&s_ports[i]);
    }
  }
  return ok;
}
