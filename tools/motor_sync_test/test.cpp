/* Host harness for Core/Src/chassis.cpp.
 * Compiles the REAL setMotors()/HostMessageParse() against stubs, replaces the
 * RTOS with a simulated microsecond clock and the UART with a 868 us per frame
 * delay, then measures how far apart the four wheel commands land.
 *
 * Built twice: with the new chassis.cpp and with the pre-fix version from git,
 * to show the difference instead of claiming it. */
#include <chassis.hpp>
#include <cstdio>
#include <cstring>
#include <vector>
#include <cstdint>

/* ------------------------------------------------------------------ world */
static uint64_t g_us = 0;			/* simulated time */
static const uint64_t FRAME_TX_US = 868;	/* 10 bytes @115200 8N1 */
static int g_crit = 0;

struct Tx { uint64_t us; uint8_t id; int16_t rpm; };
static std::vector<Tx> g_tx;

static void (*g_yield_hook)(void) = nullptr;	/* stands in for Feedback_Task */

void taskENTER_CRITICAL(void) { ++g_crit; }
void taskEXIT_CRITICAL(void)   { --g_crit; }

void vTaskDelay(TickType_t ticks)
{
	g_us += (uint64_t)ticks * 1000;
	if (g_yield_hook) g_yield_hook();	/* other tasks get the CPU here */
}

void vTaskDelayUntil(TickType_t *prev, const TickType_t inc)
{
	uint64_t target = (uint64_t)(*prev + inc) * 1000;
	if (target > g_us) g_us = target;	/* never shortens the period */
	*prev += inc;
	if (g_yield_hook) g_yield_hook();
}

TickType_t xTaskGetTickCount(void) { return (TickType_t)(g_us / 1000); }

/* --------------------------------------------------------- HAL stubs */
UART_HandleTypeDef huart1, huart2, huart3;
GPIO_TypeDef fw_gpio_a, fw_gpio_b, fw_gpio_c;
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *p, uint16_t n, uint32_t t)
{
	(void)h; (void)p; (void)t;
	g_us += (uint64_t)n * 10ull * 1000000ull / 115200ull;	/* 10 bits/byte */
	return HAL_OK;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin) { (void)port; (void)pin; return GPIO_PIN_SET; }
uint16_t HCSR04_Read_l(void) { return 0; }
uint16_t HCSR04_Read_r(void) { return 0; }
uint8_t gy95_Init(uint8_t) { return 1; }
void gy95_All(gy *out) { (void)out; }
uint8_t crc8(uint8_t *d, uint16_t l) { (void)d; (void)l; return 0; }
volatile uint8_t scanRequest = 0;	/* freertos.cpp */

/* ------------------------------------------------- mock DDSM115 (real timing) */
DDSM115::DDSM115(uint8_t _id) { id = _id; }

void DDSM115::send(uint8_t crc)
{
	(void)crc;
	g_tx.push_back(Tx{g_us, commandBuffer[0],
	                   (int16_t)(((uint16_t)commandBuffer[2] << 8) | commandBuffer[3])});
	g_us += FRAME_TX_US;	/* HAL_UART_Transmit() blocks for the frame */
}

uint8_t DDSM115::setVelocity(int16_t v, uint8_t acceleration)
{
	if (v > MAX_VELOCITY)  v = MAX_VELOCITY;
	if (v < MIN_VELOCITY)  v = MIN_VELOCITY;
	commandBuffer[0] = id;
	commandBuffer[1] = 0x64;
	commandBuffer[2] = (uint8_t)((v >> 8) & 0xFF);
	commandBuffer[3] = (uint8_t)(v & 0xFF);
	commandBuffer[6] = acceleration;
	send(0);
	return 1;
}

void    DDSM115::setMode(ddsm115_mode_t m) { mode = m; }
uint8_t DDSM115::checkCRC(uint8_t *)       { return 1; }
void    DDSM115::parse_buffer_DMA(uint8_t *, uint8_t) { }
void    DDSM115::sort(short *, int)        { }
short   DDSM115::mid_filter(short, short *, short *) { return 0; }

/* ------------------------------------------------------------- host side */
static uint8_t g_frame[14];

static void make_frame(int16_t a, int16_t b, int16_t c, int16_t d)
{
	int16_t s[4] = {a, b, c, d};
	memset(g_frame, 0, sizeof(g_frame));
	for (int i = 0; i < 4; ++i)
	{
		g_frame[1 + 3 * i] = (uint8_t)(i + 1);			/* drive id */
		g_frame[2 + 3 * i] = (uint8_t)((s[i] >> 8) & 0xFF);
		g_frame[3 + 3 * i] = (uint8_t)(s[i] & 0xFF);
	}
	uint8_t sum = 0;
	for (int i = 0; i < 13; ++i) sum = (uint8_t)(sum + g_frame[i]);
	g_frame[13] = sum;
}

static Chassis *g_ch = nullptr;
static uint64_t  g_bucket = (uint64_t)-1;
static int16_t (*g_profile)(uint64_t) = nullptr;

static void publish_if_due(void)		/* host publishes cmd_vel at 100 Hz */
{
	if (g_ch == nullptr || g_profile == nullptr) return;
	uint64_t b = g_us / 10000;
	if (b == g_bucket) return;
	g_bucket = b;
	int16_t r = g_profile(g_us);
	make_frame(r, r, r, r);			/* straight line: 4 equal targets */
	g_ch->HostMessageParse(g_frame);
}

static int g_inject_pending = 0;
static void inject_hook(void)			/* a newer host frame preempts mid-group */
{
	if (!g_inject_pending) return;
	g_inject_pending = 0;
	make_frame(200, 200, 200, 200);
	g_ch->HostMessageParse(g_frame);
}

static double g_integral[4];
static void compute_integrals(uint64_t end_us)
{
	double   acc[4]   = {0, 0, 0, 0};
	uint64_t since[4] = {0, 0, 0, 0};
	int16_t  cur[4]   = {0, 0, 0, 0};
	int      have[4]  = {0, 0, 0, 0};
	for (size_t i = 0; i < g_tx.size(); ++i)
	{
		const Tx &e = g_tx[i];
		int k = (int)e.id - 1;
		if (k < 0 || k > 3) continue;
		if (have[k]) acc[k] += (double)cur[k] * (double)(e.us - since[k]) / 1000.0;
		cur[k] = e.rpm; since[k] = e.us; have[k] = 1;
	}
	for (int k = 0; k < 4; ++k)
	{
		if (have[k]) acc[k] += (double)cur[k] * (double)(end_us - since[k]) / 1000.0;
		g_integral[k] = acc[k];
	}
}

static int16_t mission_profile(uint64_t us)
{
	uint64_t ms = us / 1000;
	if (ms < 100) return 100;
	if (ms < 300) return 200;
	if (ms < 400) return 0;
	return -150;
}

/* starts and ends at standstill: any wheel-to-wheel difference left over is a
 * real rate mismatch, not the phase offset of a command that is still moving */
static int16_t return_profile(uint64_t us)
{
	uint64_t ms = us / 1000;
	if (ms < 100) return 0;
	if (ms < 400) return 150;
	return 0;
}

static void run_mission(Chassis &ch, uint64_t dur_us)
{
#ifdef OLD_FW
	/* mirrors the pre-fix Serial_Task: while (1) { setMotors(); vTaskDelay(5); } */
	while (g_us < dur_us) { ch.setMotors(); vTaskDelay(5); }
#else
	/* mirrors the new Serial_Task: fixed 10 ms cadence */
	TickType_t last = xTaskGetTickCount();
	while (g_us < dur_us) { ch.setMotors(); vTaskDelayUntil(&last, 10); }
#endif
}

/* ----------------------------------------------------------------- tests */
static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); ++g_fail; } } while (0)

int main(void)
{
	uint8_t ids[4] = {1, 2, 3, 4};
	Chassis ch(ids, 4);
	g_ch = &ch;

#ifdef OLD_FW
	printf("=== PRE-FIX firmware (git HEAD) ===\n");
#else
	printf("=== FIXED firmware ===\n");
#endif

	/* -- 1. how far apart do the four wheel commands land? ---------------- */
	make_frame(120, 120, 120, 120);
	ch.HostMessageParse(g_frame);
	g_tx.clear();
	uint64_t t0 = g_us;
	ch.setMotors();
	const Tx &a = g_tx.front();
	const Tx &z = g_tx.back();
	const uint64_t span_us = z.us - a.us;	/* references die with the next clear() */
	printf("\n[1] one command group, 4 drives, 115200 baud\n");
	for (size_t i = 0; i < g_tx.size(); ++i)
		printf("    drive %u: %6llu us after group start, %4d rpm\n",
		       g_tx[i].id, (unsigned long long)(g_tx[i].us - t0), g_tx[i].rpm);
	printf("    -> skew first->last wheel: %.1f ms\n", (double)span_us / 1000.0);
#ifdef OLD_FW
	printf("    (expected ~32.6 ms = 3 x (10 ms gap + 0.87 ms frame))\n");
#else
	printf("    (expected ~8.6 ms = 3 x (2 ms gap + 0.87 ms frame))\n");
	CHECK(span_us <= 9000, "group span %.0f us > 9 ms", (double)span_us);
	CHECK(g_tx.size() == 4, "expected 4 frames, got %zu", g_tx.size());
#endif

	/* -- 2. a newer host frame arriving mid-group ------------------------ */
	make_frame(100, 100, 100, 100);		/* generation A */
	ch.HostMessageParse(g_frame);
	g_tx.clear();
	g_inject_pending = 1;			/* generation B lands during the group */
	g_yield_hook = inject_hook;
	ch.setMotors();
	g_yield_hook = nullptr;
	printf("\n[2] host frame (200 rpm) arrives while the group is being sent\n");
	for (size_t i = 0; i < g_tx.size(); ++i)
		printf("    drive %u: %4d rpm\n", g_tx[i].id, g_tx[i].rpm);
	bool torn = false;
	for (size_t i = 0; i < g_tx.size(); ++i)
		if (g_tx[i].rpm != g_tx.front().rpm) torn = true;
	printf("    -> group %s (all four from one host frame: %s)\n",
	       torn ? "TORN" : "consistent", torn ? "no" : "yes");
#ifndef OLD_FW
	CHECK(!torn, "group was torn: wheels ran different host frames");
	CHECK(g_tx.front().rpm == 100, "snapshot should hold the old generation, got %d", g_tx.front().rpm);
#endif

	/* -- 3. 500 ms mission at 100 Hz host rate --------------------------- */
	g_us = 0; g_tx.clear(); g_bucket = (uint64_t)-1;
	g_profile = mission_profile;
	g_yield_hook = publish_if_due;
	run_mission(ch, 500000);
	g_yield_hook = nullptr;
	compute_integrals(g_us);

	printf("\n[3] 500 ms mission (100 -> 200 -> 0 -> -150 rpm, host at 100 Hz)\n");
	printf("    wheel integral:");
	for (int k = 0; k < 4; ++k) printf(" %8.1f", g_integral[k]);
	printf("  rpm*ms\n");
	double lo = g_integral[0], hi = g_integral[0];
	for (int k = 1; k < 4; ++k)
	{
		if (g_integral[k] < lo) lo = g_integral[k];
		if (g_integral[k] > hi) hi = g_integral[k];
	}
	printf("    -> worst wheel-to-wheel spread: %.1f rpm*ms = %.2f mm of travel\n",
	       hi - lo, (hi - lo) * 3.14159265 * 50.0 / 60000.0);
	printf("    -> %zu speed frames in 500 ms (%.0f frames/s)\n",
	       g_tx.size(), (double)g_tx.size() / 0.5);
	/* A group whose wheels are commanded a few ms apart is a time-shifted copy
	 * of the same profile, so what is left is bounded by
	 *     skew x (speed at the end - speed at the start). */
	{
		double skew_ms = (double)span_us / 1000.0;
		double bound   = skew_ms * (double)(mission_profile(500000) - mission_profile(0));
		if (bound < 0) bound = -bound;
		printf("    -> bound for a %.1f ms phase offset over this profile: %.1f rpm*ms\n", skew_ms, bound);
		CHECK(hi - lo <= bound * 1.2 + 200.0,
		      "spread %.1f rpm*ms exceeds the phase-offset bound %.1f", hi - lo, bound);
	}

	/* -- 4. same motion, back to standstill: no drift allowed ------------- */
	g_us = 0; g_tx.clear(); g_bucket = (uint64_t)-1;
	g_profile = return_profile;
	g_yield_hook = publish_if_due;
	run_mission(ch, 500000);
	g_yield_hook = nullptr;
	compute_integrals(g_us);
	lo = g_integral[0]; hi = g_integral[0];
	for (int k = 1; k < 4; ++k)
	{
		if (g_integral[k] < lo) lo = g_integral[k];
		if (g_integral[k] > hi) hi = g_integral[k];
	}
	printf("\n[4] 500 ms mission that starts and ends at standstill (150 rpm in between)\n");
	printf("    wheel integral:");
	for (int k = 0; k < 4; ++k) printf(" %8.1f", g_integral[k]);
	printf("  rpm*ms\n");
	printf("    -> leftover spread: %.1f rpm*ms = %.2f mm of travel\n",
	       hi - lo, (hi - lo) * 3.14159265 * 50.0 / 60000.0);
	CHECK(hi - lo < 60.0, "wheels drifted apart: spread %.1f rpm*ms", hi - lo);

	printf("\n%s\n", g_fail == 0 ? "RESULT: PASS" : "RESULT: FAIL");
	return g_fail == 0 ? 0 : 1;
}

