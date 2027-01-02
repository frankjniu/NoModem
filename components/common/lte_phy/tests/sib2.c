/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host test exercising the real esp_sdr_sib2_parse() on Rel-8 and extended SIB2 payloads. */
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <esp_sdr/dl_decode.h>

struct bw {
	uint8_t buf[128];
	size_t pos;
};

static void bw_put(struct bw *w, unsigned n, uint32_t v)
{
	for (unsigned i = 0; i < n; i++) {
		const unsigned bit = (v >> (n - 1U - i)) & 1U;
		const size_t byte = w->pos / 8U;
		const unsigned shift = 7U - (unsigned)(w->pos % 8U);
		if (bit) w->buf[byte] |= (uint8_t)(1U << shift);
		w->pos++;
	}
}

static void bw_ext(struct bw *w, unsigned count, unsigned mask, const uint8_t *const *payloads, const size_t *lens)
{
	bw_put(w, 1, 0); /* normally small number (< 64) */
	bw_put(w, 6, count - 1U);
	for (unsigned i = 0; i < count; i++) bw_put(w, 1, (mask >> i) & 1U);
	for (unsigned i = 0; i < count; i++) {
		if (!((mask >> i) & 1U)) continue;
		bw_put(w, 8, (uint32_t)lens[i]);
		for (size_t j = 0; j < lens[i]; j++) bw_put(w, 8, payloads[i][j]);
	}
}

static size_t build_sib2(uint8_t out[128], bool rach_ext, bool ga_ext, bool rr_ext, bool timers_ext)
{
	static const uint8_t ext1[] = {0xaa, 0x55};
	static const uint8_t ext2[] = {0x11, 0x22, 0x33};
	static const uint8_t *const p1[] = {ext1};
	static const size_t l1[] = {sizeof(ext1)};
	static const uint8_t *const p2[] = {ext1, ext2};
	static const size_t l2[] = {sizeof(ext1), sizeof(ext2)};
	struct bw w = {0};

	bw_put(&w, 3, 0); /* SystemInformation-r8 */
	bw_put(&w, 6, 0); /* nonCriticalExtension + sib-TypeAndInfo len=1 */
	bw_put(&w, 5, 0); /* SIB2 */
	bw_put(&w, 1, 0); /* SIB2 ext flag */
	bw_put(&w, 2, 1); /* ac-Barring=0, mbsfn=1 */
	bw_put(&w, 1, rr_ext ? 1U : 0U); /* RadioResourceConfigCommonSIB ext */
	bw_put(&w, 1, rach_ext ? 1U : 0U); /* RACH-ConfigCommon ext */
	bw_put(&w, 1, 1); /* groupA present */
	bw_put(&w, 4, 15); /* numberOfRA-Preambles = 64 */
	bw_put(&w, 1, ga_ext ? 1U : 0U); /* preamblesGroupAConfig ext */
	bw_put(&w, 4, 12); /* sizeOfRA-PreamblesGroupA = 52 */
	bw_put(&w, 5, 0); /* messageSizeGroupA + messagePowerOffsetGroupB */
	if (ga_ext) bw_ext(&w, 1, 1, p1, l1);
	bw_put(&w, 10, 0); /* powerRamping + preambleTransMax */
	bw_put(&w, 3, 7); /* rar_window = 10 */
	bw_put(&w, 3, 7); /* contention_timer = 64 */
	bw_put(&w, 3, 3); /* max_msg3_tx = 4 */
	if (rach_ext) bw_ext(&w, 2, 3, p2, l2);
	bw_put(&w, 2, 0); /* BCCH mod period */
	bw_put(&w, 2, 2); /* paging_cycle = 128 */
	bw_put(&w, 3, 2); /* paging_nb = 32 */
	bw_put(&w, 10, 245); /* rootSequenceIndex */
	bw_put(&w, 6, 4); /* prach-ConfigIndex */
	bw_put(&w, 1, 0); /* highSpeedFlag */
	bw_put(&w, 4, 12); /* zeroCorrelationZoneConfig */
	bw_put(&w, 7, 28); /* prach-FreqOffset */
	bw_put(&w, 20, 0); /* PDSCH + basic PUSCH */
	bw_put(&w, 1, 1); /* groupHoppingEnabled */
	bw_put(&w, 5, 0); /* groupAssignmentPUSCH */
	bw_put(&w, 1, 0); /* sequenceHoppingEnabled */
	bw_put(&w, 3, 0); /* cyclicShift */
	bw_put(&w, 2, 0); /* deltaPUCCH-Shift = 1 */
	bw_put(&w, 7, 52); /* nRB-CQI */
	bw_put(&w, 3, 0); /* nCS-AN */
	bw_put(&w, 11, 8); /* n1PUCCH-AN */
	bw_put(&w, 1, 0); /* SRS release */
	bw_put(&w, 29, 0); /* uplinkPowerControlCommon */
	bw_put(&w, 1, 0); /* extended_ul_cp */
	if (rr_ext) bw_ext(&w, 2, 3, p2, l2);
	bw_put(&w, 1, timers_ext ? 1U : 0U); /* ue-TimersAndConstants ext */
	bw_put(&w, 18, 0); /* 6 x 3-bit timers/constants */
	if (timers_ext) bw_ext(&w, 1, 1, p1, l1);
	bw_put(&w, 2, 0); /* freqInfo optional flags */
	bw_put(&w, 5, 0); /* additionalSpectrumEmission */
	bw_put(&w, 10, 0); /* mbsfn entry: oneFrame every frame */
	bw_put(&w, 6, 0x21); /* subframes 1 and 8 -> 0x102 */
	const size_t bytes = (w.pos + 7U) / 8U;
	memcpy(out, w.buf, bytes);
	return bytes;
}

static int check_case(const char *name, bool rach_ext, bool ga_ext, bool rr_ext, bool timers_ext)
{
	uint8_t buf[128] = {0};
	const size_t n = build_sib2(buf, rach_ext, ga_ext, rr_ext, timers_ext);
	struct esp_sdr_sib2_rach r = {0};
	const int rc = esp_sdr_sib2_parse(buf, n, &r);
	const bool ok = rc == 0 && r.group_a_preambles == 52 && r.rar_window == 10 &&
			r.contention_timer == 64 && r.max_msg3_tx == 4 &&
			r.paging_cycle == 128 && r.paging_nb == 32 &&
			r.root == 245 && r.prach_index == 4 && r.zcz == 12 &&
			r.prach_rb == 28 && r.group_hopping == 1 &&
			r.pucch_delta_shift == 1 && r.pucch_cqi_prbs == 52 &&
			r.n1pucch == 8 && r.mbsfn == 0x0102;
	printf("  %-36s %s (rc=%d mbsfn=0x%04x)\n", name, ok ? "ok" : "FAIL", rc, r.mbsfn);
	return ok ? 0 : 1;
}

int main(void)
{
	int fails = 0;
	fails += check_case("rel8 baseline", false, false, false, false);
	fails += check_case("rach + groupA + rr extensions", true, true, true, false);
	fails += check_case("ue-TimersAndConstants extension", false, false, false, true);
	fails += check_case("all four extensions + mbsfn", true, true, true, true);

	uint8_t trunc[128] = {0};
	const size_t full_n = build_sib2(trunc, true, true, true, true);
	struct esp_sdr_sib2_rach r = {0};
	const int rc_t = esp_sdr_sib2_parse(trunc, full_n - 4U, &r);
	const bool trunc_ok = rc_t == -EBADMSG || (rc_t == 0 && r.mbsfn == 0);
	printf("  %-36s %s (rc=%d mbsfn=0x%04x)\n", "truncated extension payload", trunc_ok ? "ok" : "FAIL", rc_t, r.mbsfn);
	fails += trunc_ok ? 0 : 1;

	/* Also truncate inside ue-TimersAndConstants extension payload */
	uint8_t trunc2[128] = {0};
	const size_t n2 = build_sib2(trunc2, false, false, false, true);
	struct esp_sdr_sib2_rach r2 = {0};
	const int rc_t2 = esp_sdr_sib2_parse(trunc2, n2 - 3U, &r2);
	const bool trunc2_ok = rc_t2 == -EBADMSG || (rc_t2 == 0 && r2.mbsfn == 0);
	printf("  %-36s %s (rc=%d mbsfn=0x%04x)\n", "truncated timers extension", trunc2_ok ? "ok" : "FAIL", rc_t2, r2.mbsfn);
	fails += trunc2_ok ? 0 : 1;

	printf("sib2: %s (%d failed)\n", fails ? "FAIL" : "PASS", fails);
	return fails != 0;
}
