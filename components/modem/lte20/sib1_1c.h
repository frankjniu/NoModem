/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Pure C11 distributed VRB, DCI format 1A distributed, and DCI format 1C helpers.
 * Receive-only: callers must verify the RNTI CRC mask, transport CRC and payload. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* 36.213 table 7.1.6.1-1 RBG size P for {25, 50, 75, 100} PRB. */
static inline unsigned lte20_rbg_size(unsigned nprb)
{
	return nprb <= 26U ? 2U : (nprb <= 63U ? 3U : 4U);
}

/* 36.211 table 6.2.3.2-1 RB gap values for {25, 50, 75, 100} PRB. */
static inline unsigned lte20_ngap(unsigned nprb, bool ngap1)
{
	if (nprb <= 26U) return 12U;
	if (nprb <= 63U) return ngap1 ? 27U : 9U;
	if (nprb <= 79U) return ngap1 ? 32U : 16U;
	return ngap1 ? 48U : 16U;
}

static inline unsigned lte20_nvrb_dl(unsigned nprb, bool ngap1)
{
	const unsigned ng = lte20_ngap(nprb, ngap1);

	if (ngap1) {
		if (nprb <= ng) return 0U;
		const unsigned side = ng < nprb - ng ? ng : nprb - ng;
		return 2U * side;
	}
	return (nprb / (2U * ng)) * (2U * ng);
}

/* 36.213 7.1.6.3 Type 2 RIV decode with caller-supplied radix and VRB limit. */
static inline bool lte20_dvrb_from_riv(unsigned riv, unsigned radix, unsigned nvrb_max,
				       uint32_t *rb_start, uint32_t *l_crb)
{
	if (radix == 0U || riv >= radix * (radix + 1U) / 2U) return false;
	uint32_t l = riv / radix + 1U, s = riv % radix;

	if (s + l > nvrb_max) {
		l = radix + 2U - l;
		s = radix - 1U - s;
	}
	if (l == 0U || s >= nvrb_max || s + l > nvrb_max) return false;
	*rb_start = s;
	*l_crb = l;
	return true;
}

/* 36.211 6.2.3.2 distributed VRB -> slot-0 / slot-1 PRB bitmaps. */
static inline bool lte20_dvrb_map(unsigned nprb, unsigned rb_start, unsigned l_crb, bool ngap1,
				  uint32_t prb0[4], uint32_t prb1[4])
{
	if (nprb < 25U || nprb > 110U || l_crb == 0U) return false;
	const int P = (int)lte20_rbg_size(nprb);
	const int ngap = (int)lte20_ngap(nprb, ngap1);
	const int nt_vrb = ngap1 ? (int)lte20_nvrb_dl(nprb, true) : 2 * ngap;
	if (nt_vrb <= 0) return false;
	const int nrow = ((nt_vrb + 4 * P - 1) / (4 * P)) * P;
	const int nnull = 4 * nrow - nt_vrb, half = nt_vrb / 2;

	memset(prb0, 0, 4U * sizeof(prb0[0]));
	memset(prb1, 0, 4U * sizeof(prb1[0]));
	for (unsigned i = 0U; i < l_crb; i++) {
		const int n_vrb = (int)(rb_start + i);
		const int ntv = n_vrb % nt_vrb, base = nt_vrb * (n_vrb / nt_vrb);
		const int ntp = 2 * nrow * (ntv % 2) + ntv / 2 + base;
		const int ntp2 = nrow * (ntv % 4) + ntv / 4 + base;
		int odd = ntp2;

		if (nnull != 0 && ntv >= (nt_vrb - nnull) && (ntv % 2) == 1) odd = ntp - nrow;
		else if (nnull != 0 && ntv >= (nt_vrb - nnull) && (ntv % 2) == 0) odd = ntp - nrow + nnull / 2;
		else if (nnull != 0 && ntv < (nt_vrb - nnull) && (ntv % 4) >= 2) odd = ntp2 - nnull / 2;
		const int even = (odd + half) % nt_vrb + base;
		const int p0 = odd < half ? odd : odd + ngap - half;
		const int p1 = even < half ? even : even + ngap - half;

		if (p0 < 0 || (unsigned)p0 >= nprb || p1 < 0 || (unsigned)p1 >= nprb) return false;
		prb0[p0 / 32] |= UINT32_C(1) << (p0 % 32);
		prb1[p1 / 32] |= UINT32_C(1) << (p1 % 32);
	}
	return true;
}

/* 36.212 5.3.3.1.4 DCI format 1C sizing. */
static inline unsigned lte20_dci1c_step(unsigned nprb)
{
	return nprb < 50U ? 2U : 4U;
}

static inline unsigned lte20_dci1c_riv_bits(unsigned nprb)
{
	const unsigned n = lte20_nvrb_dl(nprb, true) / lte20_dci1c_step(nprb);
	const unsigned maxv = n * (n + 1U) / 2U;
	unsigned bits = 0U;

	for (unsigned v = 1U; v < maxv && bits < 16U; v <<= 1U) bits++;
	return bits;
}

static inline unsigned lte20_dci1c_len(unsigned nprb)
{
	if (nprb < 25U || nprb > 110U) return 0U;
	return (nprb >= 50U ? 1U : 0U) + lte20_dci1c_riv_bits(nprb) + 5U;
}

/* 36.212 5.3.3.1.4 & 36.213 table 7.1.7.2.3-1: DCI format 1C (distributed VRB, common RNTI). */
static inline bool lte20_dci1c_map(unsigned nprb, unsigned bits, uint32_t prb0[4], uint32_t prb1[4],
				   uint8_t *mcs, uint16_t *tbs)
{
	static const uint16_t tbs_1c[32] = {
		40, 56, 72, 120, 136, 144, 176, 208, 224, 256, 280, 296, 328, 336, 392, 488,
		552, 600, 632, 696, 776, 840, 904, 1000, 1064, 1128, 1224, 1288, 1384, 1480, 1608, 1736,
	};
	const unsigned width = lte20_dci1c_len(nprb);

	if (width == 0U || width >= 31U || (bits >> width)) return false;
	const unsigned rbits = lte20_dci1c_riv_bits(nprb);
	const bool ngap1 = nprb < 50U || (bits >> (width - 1U)) == 0U;
	const unsigned step = lte20_dci1c_step(nprb);
	const unsigned nvrb = lte20_nvrb_dl(nprb, ngap1) / step;
	const unsigned riv = (bits >> 5U) & ((1U << rbits) - 1U);
	uint32_t start = 0U, len = 0U;

	if (!lte20_dvrb_from_riv(riv, nvrb, nvrb, &start, &len) ||
	    !lte20_dvrb_map(nprb, start * step, len * step, ngap1, prb0, prb1)) {
		return false;
	}
	const uint8_t idx = (uint8_t)(bits & 31U);

	if (mcs != NULL) *mcs = idx;
	*tbs = tbs_1c[idx];
	return true;
}

/* 36.212 5.3.3.1.3 & 36.213 7.1.6.3: distributed VRB resource allocation in DCI format 1A. */
static inline bool lte20_dci1a_dvrb(unsigned nprb, bool tdd, bool common, unsigned riv_bits,
				    const uint8_t *b, uint32_t prb0[4], uint32_t prb1[4], uint8_t *ndi)
{
	const unsigned t = tdd ? 1U : 0U, r = riv_bits + t;
	const bool user_gap = !common && nprb >= 50U;
	const bool ngap1 = nprb < 50U ? true : (common ? b[10U + r] == 0U : b[2] == 0U);
	const unsigned r_off = user_gap ? 3U : 2U;
	const unsigned r_len = riv_bits - (user_gap ? 1U : 0U);
	unsigned riv = 0U;
	uint32_t start = 0U, len = 0U;

	if (riv_bits < 2U || riv_bits > 16U) return false;
	for (unsigned i = 0U; i < r_len; i++) riv = (riv << 1U) | (b[r_off + i] & 1U);
	if (!lte20_dvrb_from_riv(riv, nprb, lte20_nvrb_dl(nprb, ngap1), &start, &len) ||
	    !lte20_dvrb_map(nprb, start, len, ngap1, prb0, prb1)) {
		return false;
	}
	*ndi = common ? 0U : b[10U + r];
	return true;
}

/* SIB1 DCI 1C compatibility wrappers for 75/100 PRB (apps/cell_scan/tests/test_sib1_1c.c). */
static inline unsigned sib1_1c_width(unsigned nrb)
{
	return (nrb == 75U || nrb == 100U) ? lte20_dci1c_len(nrb) : 0U;
}

/* 36.321 5.3.1: k = floor(SFN / 2) mod 4 for SIB1, ceil(3k/2) mod 4. */
static inline unsigned sib1_1c_rv(unsigned sfn)
{
	const unsigned k = (sfn >> 1) & 3U;

	return ((3U * k + 1U) >> 1) & 3U;
}

static inline bool sib1_1c_map(unsigned nrb, unsigned bits, uint32_t prbs[4], uint16_t *tbs)
{
	uint32_t prb1[4];

	if (!sib1_1c_width(nrb)) return false;
	return lte20_dci1c_map(nrb, bits, prbs, prb1, NULL, tbs);
}
