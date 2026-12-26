/* The console's last output (serial_tail.c): rows for the screen, chunks for the card. */
#include <stdio.h>
#include <string.h>

#include "serial_tail.h"

static int fail;
#define CHECK(c, what) do { if (!(c)) { printf("FAIL: %s\n", what); fail++; } } while (0)

static void put(struct serial_tail *t, const char *s) { serial_put(t, s, strlen(s)); }

int main(void)
{
	static struct serial_tail t;
	char r[4][11], c[16];
	uint32_t lost;

	CHECK(serial_rows(&t, r[0], 4, 10) == 0, "nothing yet");
	put(&t, "lte> \x01""diag\t1\r\n\x1b""ok\n");
	CHECK(serial_rows(&t, r[0], 4, 10) == 3 && !strcmp(r[0], "lte> diag ") && !strcmp(r[1], "1") && !strcmp(r[2], "ok"),
	      "text only, wrapped");
	memset(&t, 0, sizeof(t));
	put(&t, "0123456789AB\n\nlast");
	CHECK(serial_rows(&t, r[0], 4, 10) == 4 && !strcmp(r[0], "0123456789") && !strcmp(r[1], "AB") && !r[2][0] && !strcmp(r[3], "last"),
	      "wrapped, empty line kept");
	CHECK(serial_rows(&t, r[0], 2, 10) == 2 && !r[0][0] && !strcmp(r[1], "last"), "the last rows");
	put(&t, "\n");
	CHECK(serial_rows(&t, r[0], 1, 10) == 1 && !strcmp(r[0], "last"), "no empty row for the last line feed");
	memset(&t, 0, sizeof(t));
	put(&t, "0123456789\nx");
	CHECK(serial_rows(&t, r[0], 4, 10) == 2 && !strcmp(r[1], "x"), "a full row and its line feed are one row");

	memset(&t, 0, sizeof(t));
	put(&t, "0123456789abcdefXYZ");
	CHECK(serial_take(&t, c, sizeof(c), &lost) == 15 && !lost && !strcmp(c, "0123456789abcde"), "a chunk");
	CHECK(serial_take(&t, c, sizeof(c), &lost) == 4 && !strcmp(c, "fXYZ") && !serial_waiting(&t), "the rest");
	/* over the end of the counters and of the ring */
	t.in = t.out = 0xfffffff0u;
	for (int i = 0; i < SERIAL_ROOM + 5; i++) serial_put(&t, i % 2 ? "b" : "a", 1);
	CHECK(serial_waiting(&t) == SERIAL_ROOM + 5, "waiting");
	CHECK(serial_take(&t, c, sizeof(c), &lost) == 15 && lost == 5 && c[0] == 'b' && serial_waiting(&t) == SERIAL_ROOM - 15, "lost ones counted");
	serial_skip(&t);
	CHECK(!serial_waiting(&t) && serial_take(&t, c, sizeof(c), &lost) == 0 && !c[0], "skip");

	/* what came in is marked in the rows, not in the log */
	memset(&t, 0, sizeof(t));
	put(&t, "> ");
	serial_put_in(&t, "ab\n", 3);
	put(&t, "ok");
	serial_put_command(&t, "stop", 4);
	CHECK(serial_rows(&t, r[0], 4, 10) == 3 && !strcmp(r[0], "> \xe1\xe2") && !strcmp(r[1], "ok") && !strcmp(r[2], "\xbe\xa0\xf3\xf4\xef\xf0"),
	      "input marked, a command on its own line");
	CHECK(serial_take(&t, c, sizeof(c), &lost) == 15 && !strcmp(c, "> ab\nok\n> stop\n"), "no marks in the log");

	printf(fail ? "%d FAILED\n" : "serial tail ok\n", fail);
	return fail ? 1 : 0;
}
