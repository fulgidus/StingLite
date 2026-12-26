/* The console while a scan runs: only `stop` and Ctrl-C stop it. */
#include <stdio.h>
#include <string.h>

#include "busy_line.h"

static int fail;
#define CHECK(c, what) do { if (!(c)) { printf("FAIL: %s\n", what); fail++; } } while (0)

static bool type(struct busy_line *b, const char *s, uint32_t ms)
{
	bool stop = false;
	for (; *s; s++) stop |= busy_line_add(b, *s, ms);
	return stop;
}

int main(void)
{
	struct busy_line b = {0};

	CHECK(!type(&b, "x \033[A\r\n\n", 0), "keys do not stop");
	CHECK(type(&b, "stop\n", 1) && type(&b, "stop\r", 1) && type(&b, "\003", 1), "stop, Ctrl-C");
	CHECK(type(&b, "stoo\bp\n", 1), "backspace");
	CHECK(!type(&b, "stop it\nnonstop\n", 1), "other words are no stop");
	CHECK(!type(&b, "logs full.csv 20\r\n", 1) && !strcmp(b.wait, "logs full.csv 20"), "a command waits");
	CHECK(type(&b, "cells\nstop\n", 1) && !strcmp(b.wait, "cells"), "stop passes a waiting command");
	b.wait[0] = '\0';
	CHECK(!type(&b, "a line that is far too long for any of the commands here stop\n", 1) && !b.wait[0], "too long: dropped");
	CHECK(type(&b, "stop\n", 1), "and the next one counts");
	CHECK(!type(&b, "scan: 2169.2 MHz, 3 cells\ncan: 2", 1), "our own output, sent back");
	CHECK(type(&b, "stop\n", 12000), "its rest is forgotten");
	printf(fail ? "%d FAILED\n" : "busy line ok\n", fail);
	return fail != 0;
}
