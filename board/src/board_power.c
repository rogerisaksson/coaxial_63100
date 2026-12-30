/** board_power.c - Reference-counted rails. */
#include "board.h"
#include "board_hw.h"
#include "board_power.h"
#include "link.h"

/* One bit per user in a uint8_t. */
_Static_assert((uint8_t)BOARD_USER_COUNT <= 8U, "the users mask is one uint8_t");

/** One bitmask per rail. A bit is a user, so a leak names itself. */
static uint8_t s_users[BOARD_RAIL_COUNT];

/** When each hold runs out, HAL ticks. */
static uint32_t s_expires[BOARD_RAIL_COUNT][BOARD_USER_COUNT];

static uint8_t bit_of(board_user_t user)
{
  return (uint8_t)(1U << (uint8_t)user);
}

static uint8_t count_bits(uint8_t mask)
{
  uint8_t rest = mask;
  uint8_t n = 0U;

  while (rest != 0U)
  {
    rest = (uint8_t)(rest & (uint8_t)(rest - 1U));
    n++;
  }
  return n;
}

/** Whether taking @p rail now would drop something that must not be dropped. */
static bool blocked(board_rail_t rail)
{
  return (rail == BOARD_RAIL_AFE) && Board_PwmIsEnabled();
}

/** The rail as its holds have it. An armed stage goes before its front end: its current sense, its STO pilot and its
    drivers' supply are the rail's, and with the break bypassed nothing else would drop it. */
static void apply(board_rail_t rail)
{
  const bool afe = rail == BOARD_RAIL_AFE;
  const bool on = s_users[rail] != 0U;

  if (afe && !on && Board_PwmIsEnabled())
  {
    Board_PwmSessionDrop();
  }
  if (afe)
  {
    Board_SetAfeOn(on);
  }
}

bool Board_PowerAcquire(board_rail_t rail, board_user_t user)
{
  const bool    known = (rail < BOARD_RAIL_COUNT) && (user < BOARD_USER_COUNT);
  const uint8_t bit = known ? bit_of(user) : 0U;
  /* Only a new hold can be refused. */
  const bool    held = known && (((s_users[rail] & bit) != 0U) || !blocked(rail));

  if (held)
  {
    s_users[rail] |= bit;

    /* Zero is the sentinel for "never expires", so a lease that lands exactly
       on it would never be collected - a 3 s window once every 49.7 days where
       a leaked hold becomes permanent. */
    uint32_t at = HAL_GetTick() + BOARD_POWER_LEASE_MS;

    at = (at == 0U) ? 1U : at;
    s_expires[rail][user] = (user == BOARD_USER_HOST) ? 0U : at;
    apply(rail);
  }
  return held;
}

bool Board_PowerRelease(board_rail_t rail, board_user_t user)
{
  bool off = false;

  if ((rail < BOARD_RAIL_COUNT) && (user < BOARD_USER_COUNT))
  {
    s_users[rail] &= (uint8_t)~bit_of(user);
    s_expires[rail][user] = 0U;
    apply(rail);
    off = (s_users[rail] == 0U);
  }
  return off;
}

bool Board_PowerAlone(board_rail_t rail, board_user_t user)
{
  return (rail < BOARD_RAIL_COUNT) && (user < BOARD_USER_COUNT)
         && (s_users[rail] == bit_of(user));
}

bool Board_PowerState(board_rail_t rail, board_rail_state_t *out)
{
  bool known = false;

  if ((rail < BOARD_RAIL_COUNT) && (out != NULL))
  {
    /* The pin, read back. */
    out->on = (rail == BOARD_RAIL_AFE) ? Board_AfeOn() : false;
    out->users = s_users[rail];
    out->count = count_bits(s_users[rail]);
    out->blocked = blocked(rail);

    out->leased = 0U;
    for (uint8_t user = 0U; user < (uint8_t)BOARD_USER_COUNT; user++)
    {
      out->leased |= (s_expires[rail][user] != 0U) ? bit_of((board_user_t)user) : 0U;
    }
    known = true;
  }
  return known;
}

/** The host's hold of a rail gone, where it had one. */
static void host_lets_go(board_rail_t rail)
{
  if ((s_users[rail] & bit_of(BOARD_USER_HOST)) != 0U)
  {
    s_users[rail] &= (uint8_t)~bit_of(BOARD_USER_HOST);
    s_expires[rail][BOARD_USER_HOST] = 0U;
    apply(rail);
  }
}

/** The host's holds die with the host: with its requests to this board, not with the bytes on its bus. */
static void drop_host_claims(uint32_t now)
{
  static uint32_t seen_count;
  static uint32_t seen_at;
  static bool     told;
  const uint32_t heard = link_served_count();

  if (heard != seen_count)
  {
    seen_count = heard;
    seen_at = now;
    told = false;
  }
  if (!told && ((uint32_t)(now - seen_at) > BOARD_POWER_HOST_QUIET_MS))
  {
    told = true;
    for (uint8_t rail = 0U; rail < (uint8_t)BOARD_RAIL_COUNT; rail++)
    {
      host_lets_go((board_rail_t)rail);
    }
    /* The rest of the session's footprint: an armed stage must not outlive the
       host that armed it. */
    Board_PwmSessionDrop();
  }
}

/** Every lease past its expiry is released. */
static void expire_leases(uint32_t now)
{
  for (uint8_t rail = 0U; rail < (uint8_t)BOARD_RAIL_COUNT; rail++)
  {
    for (uint8_t user = 0U; user < (uint8_t)BOARD_USER_COUNT; user++)
    {
      const uint32_t at = s_expires[rail][user];
      const uint32_t past = now - at;

      if ((at != 0U) && ((int32_t)past >= 0))
      {
        s_users[rail] &= (uint8_t)~bit_of((board_user_t)user);
        s_expires[rail][user] = 0U;
        apply((board_rail_t)rail);
      }
    }
  }
}

void Board_PowerPoll(void)
{
  const uint32_t now = HAL_GetTick();

  drop_host_claims(now);
  expire_leases(now);
  /* And the stage's lease: a host whose link the broker keeps up, its motion stopped. */
  Board_PwmLeasePoll(now);
}

void Board_PowerReleaseAll(void)
{
  for (uint8_t rail = 0U; rail < (uint8_t)BOARD_RAIL_COUNT; rail++)
  {
    s_users[rail] = 0U;
    for (uint8_t user = 0U; user < (uint8_t)BOARD_USER_COUNT; user++)
    {
      s_expires[rail][user] = 0U;
    }
    apply((board_rail_t)rail);
  }
}
