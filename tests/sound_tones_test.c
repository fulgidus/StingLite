/* The scanner's sounds: they end, do not click or clip, and have the pitches they should.
 * With a file name: also written there, one after another, as a WAV to listen to. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sound_tones.h"

static int fail;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); puts(""); fail++; } } while (0)
enum { max = SOUND_RATE * 3 };
static int16_t s[max + 4096];

/* Upward zero crossings per second between two times, in ms */
static int pitch(int from, int to)
{
	int n = 0;
	for (int i = from * 48 + 1; i < to * 48; i++) n += s[i - 1] <= 0 && s[i] > 0;
	return n * 1000 / (to - from);
}
static bool near(int got, int want) { return abs(got - want) * 100 <= want * 6; }

/* Separate bursts of sound, 20 ms of silence between them at least */
static int bursts(int n)
{
	int k = 0, quiet = 48 * 20;
	for (int i = 0; i < n; i++) {
		if (!s[i]) { quiet++; continue; }
		if (quiet >= 48 * 20) k++;
		quiet = 0;
	}
	return k;
}

int main(int argc, char **argv)
{
	static const int ms[CP_SOUND_COUNT] = {560, 500, 860, 850}, count[CP_SOUND_COUNT] = {1, 1, 6, 2};
	FILE *f = argc > 1 ? fopen(argv[1], "wb") : NULL;
	uint32_t bytes = 0;
	if (f) fseek(f, 44, SEEK_SET);
	for (int kind = 0; kind < CP_SOUND_COUNT; kind++) {
		struct sound_tone t;
		int n = 0, peak = 0;
		sound_tone_start(&t, (enum cp_sound_kind)kind);
		while (n < max && sound_tone_fill(&t, s + n, 120)) n += 120;
		CHECK(abs(n / 48 - ms[kind]) <= 3, "sound %d lasts %d ms", kind, n / 48);
		for (int i = 0; i < n; i++) if (abs(s[i]) > peak) peak = abs(s[i]);
		CHECK(peak > 7000 && peak <= 16000, "sound %d peak %d", kind, peak);
		CHECK(abs(s[0]) < 200 && abs(s[n - 1]) < 200, "sound %d starts and ends at rest", kind);
		CHECK(bursts(n) == count[kind], "sound %d has %d bursts", kind, bursts(n));
		if (kind == CP_SOUND_NEW) CHECK(near(pitch(10, 70), 988) && near(pitch(100, 400), 1319), "coin %d, %d Hz", pitch(10, 70), pitch(100, 400));
		if (kind == CP_SOUND_HINT) CHECK(near(pitch(5, 55), 600) && near(pitch(805, 855), 600), "beeps %d Hz", pitch(5, 55));
		if (kind == CP_SOUND_ALARM) {
			int last = 0;
			for (int at = 10; at < 350; at += 60) {
				CHECK(pitch(at, at + 50) > last, "whoop rises at %d ms", at);
				last = pitch(at, at + 50);
			}
			CHECK(pitch(5, 45) < 700 && pitch(335, 375) > 1500, "whoop %d to %d Hz", pitch(5, 45), pitch(335, 375));
		}
		if (f) {
			memset(s + n, 0, 48 * 2 * 40); /* rest between them */
			bytes += 2 * (uint32_t)fwrite(s, 2, (size_t)n, f);
			static const int16_t rest[SOUND_RATE * 7 / 10];
			bytes += 2 * (uint32_t)fwrite(rest, 2, SOUND_RATE * 7 / 10, f);
		}
	}
	if (f) {
		const uint32_t h[11] = {0x46464952, 36 + bytes, 0x45564157, 0x20746d66, 16, 0x00010001, SOUND_RATE, SOUND_RATE * 2,
					0x00100002, 0x61746164, bytes};
		rewind(f);
		fwrite(h, 4, 11, f);
		fclose(f);
	}
	printf(fail ? "%d FAILED\n" : "sound tones ok\n", fail);
	return fail != 0;
}
