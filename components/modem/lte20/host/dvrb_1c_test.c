/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host unit test calling the production DVRB, DCI 1A/1C and SI RV helpers in sib1_1c.h.
 * Build: cc -std=c11 -Wall -Wextra -Werror -Icomponents/modem/lte20
 *        components/modem/lte20/host/dvrb_1c_test.c -o /tmp/dvrb_1c_test && /tmp/dvrb_1c_test */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "sib1_1c.h"

static unsigned encode_riv(unsigned radix, unsigned s, unsigned l)
{
	if (l - 1U <= radix / 2U) return radix * (l - 1U) + s;
	return radix * (radix - l + 1U) + (radix - 1U - s);
}

static unsigned riv_bits_for(unsigned nprb)
{
	return nprb > 90U ? 13U : (nprb > 60U ? 12U : (nprb > 35U ? 11U : 9U));
}

static void put_bits(uint8_t *b, unsigned n, unsigned v)
{
	for (unsigned i = 0U; i < n; i++) b[i] = (uint8_t)((v >> (n - 1U - i)) & 1U);
}

static unsigned popcount4(const uint32_t m[4])
{
	unsigned total = 0U;

	for (int w = 0; w < 4; w++) total += (unsigned)__builtin_popcount(m[w]);
	return total;
}

static void check_bijections(void)
{
	static const unsigned widths[4] = {25U, 50U, 75U, 100U};

	for (int wi = 0; wi < 4; wi++) {
		const unsigned nprb = widths[wi];

		for (int g = 0; g < 2; g++) {
			const bool ngap1 = g == 0;

			if (!ngap1 && nprb < 50U) continue;
			const unsigned nv = lte20_nvrb_dl(nprb, ngap1);
			uint32_t seen0[4] = {0}, seen1[4] = {0};

			assert(nv > 0U && nv <= nprb);
			for (unsigned v = 0U; v < nv; v++) {
				uint32_t prb0[4], prb1[4];

				assert(lte20_dvrb_map(nprb, v, 1U, ngap1, prb0, prb1));
				assert(popcount4(prb0) == 1U && popcount4(prb1) == 1U);
				for (int w = 0; w < 4; w++) {
					assert((seen0[w] & prb0[w]) == 0U);
					assert((seen1[w] & prb1[w]) == 0U);
					seen0[w] |= prb0[w];
					seen1[w] |= prb1[w];
				}
			}
			assert(popcount4(seen0) == nv && popcount4(seen1) == nv);
		}
	}
}

static void check_dci1c(void)
{
	static const unsigned widths[4] = {25U, 50U, 75U, 100U};
	static const unsigned exp_len[4] = {12U, 13U, 14U, 15U};

	assert(lte20_dci1c_len(0U) == 0U);
	for (int wi = 0; wi < 4; wi++) {
		const unsigned nprb = widths[wi];
		const unsigned len = lte20_dci1c_len(nprb);
		const unsigned rbits = lte20_dci1c_riv_bits(nprb);
		const unsigned step = lte20_dci1c_step(nprb);

		assert(len == exp_len[wi]);
		uint32_t prb0[4], prb1[4];
		uint8_t mcs = 0U;
		uint16_t tbs = 0U;

		assert(!lte20_dci1c_map(nprb, 1U << len, prb0, prb1, &mcs, &tbs));
		for (unsigned g = 0U; g < (nprb >= 50U ? 2U : 1U); g++) {
			const bool ngap1 = g == 0U;
			const unsigned nv = lte20_nvrb_dl(nprb, ngap1) / step;
			const unsigned riv = encode_riv(nv, 1U, 2U);
			const unsigned word = (g << (len - 1U)) | (riv << 5U) | 7U;

			assert(lte20_dci1c_map(nprb, word, prb0, prb1, &mcs, &tbs));
			assert(mcs == 7U && tbs == 208U);
			assert(popcount4(prb0) == 2U * step && popcount4(prb1) == 2U * step);
			if (nprb == 75U || nprb == 100U) {
				uint32_t sprb[4];
				uint16_t stbs = 0U;

				assert(sib1_1c_width(nprb) == len);
				assert(sib1_1c_map(nprb, word, sprb, &stbs));
				assert(stbs == tbs && memcmp(sprb, prb0, sizeof(prb0)) == 0);
			}
			const unsigned bad_riv = nv * (nv + 1U) / 2U;
			if (bad_riv < (1U << rbits)) {
				const unsigned bad_word = (g << (len - 1U)) | (bad_riv << 5U) | 7U;
				assert(!lte20_dci1c_map(nprb, bad_word, prb0, prb1, &mcs, &tbs));
			}
		}
	}
}

static void check_dci1a_dvrb(void)
{
	static const unsigned widths[4] = {25U, 50U, 75U, 100U};

	for (int wi = 0; wi < 4; wi++) {
		const unsigned nprb = widths[wi];
		const unsigned rbits = riv_bits_for(nprb);

		for (int c = 0; c < 2; c++) {
			const bool common = c == 0;
			uint8_t b[32] = {0};
			uint32_t prb0[4], prb1[4];
			uint8_t ndi = 9U;

			b[0] = 1U;
			b[1] = 1U;
			if (common) {
				put_bits(b + 2, rbits, encode_riv(nprb, 2U, 4U));
				b[10U + rbits] = 0U; /* Ngap1 for common RNTI when >= 50 PRB */
				assert(lte20_dci1a_dvrb(nprb, false, true, rbits, b, prb0, prb1, &ndi));
				assert(ndi == 0U && popcount4(prb0) == 4U && popcount4(prb1) == 4U);
				if (nprb >= 50U) {
					b[10U + rbits] = 1U; /* Ngap2 */
					assert(lte20_dci1a_dvrb(nprb, false, true, rbits, b, prb0, prb1, &ndi));
					assert(ndi == 0U && popcount4(prb0) == 4U && popcount4(prb1) == 4U);
				}
			} else {
				const bool user_gap = nprb >= 50U;
				const unsigned r_len = rbits - (user_gap ? 1U : 0U);
				b[2] = 0U;
				put_bits(b + (user_gap ? 3U : 2U), r_len, encode_riv(nprb, 2U, 4U));
				b[10U + rbits] = 1U;
				assert(lte20_dci1a_dvrb(nprb, false, false, rbits, b, prb0, prb1, &ndi));
				assert(ndi == 1U && popcount4(prb0) == 4U && popcount4(prb1) == 4U);
			}
			/* Invalid RIV must be rejected. */
			if (common || nprb < 50U) {
				memset(b + 2, 1, rbits);
				assert(!lte20_dci1a_dvrb(nprb, false, common, rbits, b, prb0, prb1, &ndi));
			} else {
				const unsigned nv = lte20_nvrb_dl(nprb, true);
				b[2] = 0U;
				put_bits(b + 3, rbits - 1U, nv); /* s = nv, l = 1 -> out of range */
				assert(!lte20_dci1a_dvrb(nprb, false, false, rbits, b, prb0, prb1, &ndi));
			}
		}
	}
}

static void check_si_rv(void)
{
	static const unsigned expected[4] = {0U, 2U, 3U, 1U};

	for (unsigned k = 0U; k < 16U; k++) {
		assert(sib1_1c_rv(2U * k) == expected[k & 3U]);
	}
}

int main(void)
{
	check_bijections();
	check_dci1c();
	check_dci1a_dvrb();
	check_si_rv();
	puts("PASS dvrb_1c_test (real sib1_1c.h: DVRB bijections + DCI 1A/1C + SI RV)");
	return 0;
}
