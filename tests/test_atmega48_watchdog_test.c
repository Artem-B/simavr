#include "tests.h"

static void (*orig_reset)(avr_t *avr);
static int reset_count;
static avr_cycle_count_t second_reset_cycles;

static void watchdog_reset_hook(avr_t *avr) {
	if (orig_reset)
		orig_reset(avr);
	if (++reset_count == 2)
		second_reset_cycles = avr->cycle;
}

int main(int argc, char **argv) {
	tests_init(argc, argv);

	static const char *expected =
		"Watchdog is active.\r\n"
		"Waiting for Watchdog to kick.\r\n"
		"Watchdog kicked us!\r\n"
		"Watchdog reset MCU.\r\n"
		"Watchdog reset MCU again.\r\n";

	avr_t *avr = tests_init_avr("atmega48_watchdog_test.axf");
	orig_reset = avr->reset;
	avr->reset = watchdog_reset_hook;
	tests_assert_uart_receive_avr(avr, 1000000, expected, '0');
	if (reset_count != 2 || second_reset_cycles == 0 || second_reset_cycles > 500000)
		fail("Expected 2nd watchdog reset within 500000 cycles, got %d resets (%"
			 PRI_avr_cycle_count " cycles)", reset_count, second_reset_cycles);
	tests_success();
	return 0;
}
