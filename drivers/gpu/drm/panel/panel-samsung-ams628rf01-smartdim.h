/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Smart Dimming gamma generator for Samsung S6E3FA7 AMS628RF01 (revC).
 * Matches stock Samsung SM-A920F S6E3FA7_AMS628RF01 Smart Dimming math
 * while avoiding signed-char / stack-index / zero-division hazards.
 */

#ifndef _PANEL_SAMSUNG_AMS628RF01_SMARTDIM_H_
#define _PANEL_SAMSUNG_AMS628RF01_SMARTDIM_H_

#ifdef __KERNEL__
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>
#endif

#include "panel-samsung-ams628rf01-tables.h"

struct ams628rf01_smartdim_state {
	s32 mtp[AMS628RF01_TP_MAX][3];
	u32 rgb_output[AMS628RF01_TP_MAX][3];
	u32 gray[AMS628RF01_GRAY_MAX][3];
	u8 gamma_lut[AMS628RF01_LUMINANCE_MAX][AMS628RF01_GAMMA_CMD_LEN];
	u8 hbm_gamma_lut[AMS628RF01_HBM_STEPS][AMS628RF01_GAMMA_CMD_LEN];
};

static inline s32 ams628rf01_sign_mag_to_s32(u8 val)
{
	if (val & 0x80)
		return -(s32)(val & 0x7f);
	return (s32)val;
}

static inline u8 ams628rf01_clamp_u8(s32 val)
{
	if (val < 0)
		return 0;
	if (val > 255)
		return 255;
	return (u8)val;
}

static inline u32 ams628rf01_vt_voltage_calc(u32 vreg1, s32 coef, const int fraction[2])
{
	u64 val1 = (u64)coef << AMS628RF01_BIT_SHIFT;
	u64 val2;

	do_div(val1, fraction[1]);
	val2 = ((u64)vreg1 * val1) >> AMS628RF01_BIT_SHIFT;
	return (u32)(vreg1 - val2);
}

static inline u32 ams628rf01_v255_voltage_calc(u32 vreg1, s32 output_gamma, const int fraction[2])
{
	u64 val1 = (u64)(fraction[0] + output_gamma) << AMS628RF01_BIT_SHIFT;
	u64 val2;

	do_div(val1, fraction[1]);
	val2 = ((u64)vreg1 * val1) >> AMS628RF01_BIT_SHIFT;
	return (u32)(vreg1 - val2);
}

static inline u32 ams628rf01_other_voltage_calc(u32 vt, u32 v_next, s32 output_gamma,
						const int fraction[2])
{
	u64 val1 = (u64)(vt - v_next);
	u64 val2 = (u64)(fraction[0] + output_gamma) << AMS628RF01_BIT_SHIFT;
	u64 val3;

	do_div(val2, fraction[1]);
	val3 = (val1 * val2) >> AMS628RF01_BIT_SHIFT;
	return (u32)(vt - val3);
}

static inline u32 ams628rf01_gray_scale_calc(u32 v_up, u32 v_down, u32 num, u32 den)
{
	u64 val1 = (u64)(v_up - v_down);
	u64 val2 = (val1 * num) << AMS628RF01_BIT_SHIFT;

	if (unlikely(den == 0))
		return v_down;

	do_div(val2, den);
	val2 >>= AMS628RF01_BIT_SHIFT;
	return (u32)(val2 + v_down);
}

static inline u64 ams628rf01_v255_code_calc(u32 vreg, u32 gray, const int fraction[2])
{
	u64 val1 = (u64)(vreg - gray);
	u64 val2 = val1 * (u64)fraction[1];

	do_div(val2, vreg);
	return val2 - (u64)fraction[0];
}

static inline u64 ams628rf01_other_code_calc(s32 vt, s32 gray, s32 next_gray, const int fraction[2])
{
	s64 num_diff = (s64)vt - (s64)gray;
	s64 den_diff = (s64)vt - (s64)next_gray;
	s32 num_sign = (num_diff < 0) ? -1 : 1;
	s32 den_sign = (den_diff < 0) ? -1 : 1;

	if (unlikely(den_diff == 0))
		return 0;

	if (unlikely(num_sign < 0 || den_sign < 0)) {
		u64 mag_num = (u64)(num_diff * num_sign) * (u64)fraction[1];
		u32 mag_den = (u32)(den_diff * den_sign);
		s64 s_val;

		do_div(mag_num, mag_den);
		s_val = (s64)mag_num * (num_sign * den_sign) - (s64)fraction[0];
		return (u64)s_val;
	} else {
		u64 val2 = (u64)num_diff * (u64)fraction[1];

		do_div(val2, (u32)den_diff);
		return val2 - (u64)fraction[0];
	}
}

static inline int ams628rf01_search_curve(u64 candela)
{
	int cnt;

	for (cnt = 0; cnt < AMS628RF01_GRAY_MAX - 1; cnt++) {
		s64 delta_1 = (s64)candela - (s64)ams628rf01_curve_2p2_420[cnt];
		s64 delta_2 = (s64)candela - (s64)ams628rf01_curve_2p2_420[cnt + 1];

		if (delta_2 < 0)
			return (delta_1 + delta_2) <= 0 ? cnt : (cnt + 1);
		if (delta_1 == 0)
			return cnt;
		if (delta_2 == 0)
			return cnt + 1;
	}

	return AMS628RF01_GRAY_MAX - 1;
}

static inline void ams628rf01_pack_ca_payload(const u8 tmp[AMS628RF01_GAMMA_TMP_LEN],
					      u8 out[AMS628RF01_GAMMA_CMD_LEN])
{
	int i;

	/* VT RGB */
	out[0] = tmp[33] & 0xf0;
	out[1] = ((tmp[33] & 0x0f) << 4) | (tmp[34] & 0x0f);

	/* V255 RGB */
	out[0] |= (tmp[0] & 0x0f) << 2;
	out[2] = tmp[1];
	out[0] |= (tmp[2] & 0x0f) << 1;
	out[3] = tmp[3];
	out[0] |= (tmp[4] & 0x0f) << 0;
	out[5] = tmp[5];

	/* CA 5th param = 0x00 */
	out[4] = 0x00;

	/* V203 ~ V1 */
	for (i = 6; i < AMS628RF01_GAMMA_CMD_LEN; i++)
		out[i] = tmp[i];
}

static inline void ams628rf01_compute_gamma_tables(struct ams628rf01_smartdim_state *st,
						   const u8 mtp_c8[AMS628RF01_MTP_READ_LEN],
						   const u8 hbm_b3[AMS628RF01_HBM_READ_LEN])
{
	u8 max_lux_table[AMS628RF01_GAMMA_TMP_LEN] = { 0 };
	u8 hbm_payload[AMS628RF01_GAMMA_CMD_LEN];
	int i, j, cnt, lux_loop;
	u32 vreg = AMS628RF01_VREG0_REF_6P5;
	int hbm_gamma[30], max_gamma[30];

	/* 1. Unpack 0xC8 MTP offsets (32 bytes) */
	st->mtp[TP_V255][0] = (mtp_c8[0] & 0x04) ? -(s32)mtp_c8[2] : (s32)mtp_c8[2];
	st->mtp[TP_V255][1] = (mtp_c8[0] & 0x02) ? -(s32)mtp_c8[3] : (s32)mtp_c8[3];
	st->mtp[TP_V255][2] = (mtp_c8[0] & 0x01) ? -(s32)mtp_c8[4] : (s32)mtp_c8[4];

	cnt = 5;
	for (i = TP_V203; i > TP_VT; i--) {
		for (j = 0; j < 3; j++)
			st->mtp[i][j] = ams628rf01_sign_mag_to_s32(mtp_c8[cnt++]);
	}

	st->mtp[TP_VT][0] = ams628rf01_sign_mag_to_s32((mtp_c8[0] & 0xf0) >> 4);
	st->mtp[TP_VT][1] = ams628rf01_sign_mag_to_s32((mtp_c8[1] & 0xf0) >> 4);
	st->mtp[TP_VT][2] = ams628rf01_sign_mag_to_s32(mtp_c8[1] & 0x0f);

	/* 2. Compute TP voltage ladder */
	for (j = 0; j < 3; j++) {
		s32 off = clamp_val(st->mtp[TP_VT][j], 0, (s32)ARRAY_SIZE(ams628rf01_vt_coeff) - 1);

		st->rgb_output[TP_VT][j] = ams628rf01_vt_voltage_calc(
			vreg, ams628rf01_vt_coeff[off], ams628rf01_fraction[TP_VT]);
	}

	for (j = 0; j < 3; j++) {
		s32 out_g = st->mtp[TP_V255][j] + ams628rf01_center_gamma[TP_V255][j];

		st->rgb_output[TP_V255][j] = ams628rf01_v255_voltage_calc(
			vreg, out_g, ams628rf01_fraction[TP_V255]);
	}

	for (i = TP_V203; i >= TP_V11; i--) {
		for (j = 0; j < 3; j++) {
			s32 out_g = st->mtp[i][j] + ams628rf01_center_gamma[i][j];

			st->rgb_output[i][j] = ams628rf01_other_voltage_calc(
				st->rgb_output[TP_VT][j],
				st->rgb_output[i + 1][j],
				out_g,
				ams628rf01_fraction[i]);
		}
	}

	for (i = TP_V7; i >= TP_V1; i--) {
		for (j = 0; j < 3; j++) {
			s32 out_g = st->mtp[i][j] + ams628rf01_center_gamma[i][j];

			st->rgb_output[i][j] = ams628rf01_other_voltage_calc(
				vreg,
				st->rgb_output[i + 1][j],
				out_g,
				ams628rf01_fraction[i]);
		}
	}

	/* 3. Interpolate 0..255 gray scale voltages */
	for (j = 0; j < 3; j++)
		st->gray[0][j] = vreg;
	for (i = 1; i < AMS628RF01_TP_MAX; i++) {
		for (j = 0; j < 3; j++)
			st->gray[ams628rf01_inflection_v[i]][j] = st->rgb_output[i][j];
	}

	{
		int v_idx = TP_V1;
		int cal_cnt = 0;

		for (cnt = 0; cnt < AMS628RF01_GRAY_MAX; cnt++) {
			if (cnt == ams628rf01_inflection_v[v_idx]) {
				cal_cnt = 1;
				v_idx++;
			} else {
				u32 lo = ams628rf01_inflection_v[v_idx - 1];
				u32 hi = ams628rf01_inflection_v[v_idx];
				u32 den = hi - lo;

				for (j = 0; j < 3; j++)
					st->gray[cnt][j] = ams628rf01_gray_scale_calc(
						st->gray[lo][j], st->gray[hi][j],
						den - cal_cnt, den);
				cal_cnt++;
			}
		}
	}

	/* 4. Generate 74 normal gamma tables */
	for (lux_loop = 0; lux_loop < AMS628RF01_LUMINANCE_MAX - 1; lux_loop++) {
		u16 cd = ams628rf01_candela_map[lux_loop].cd;
		s32 base_level = ams628rf01_base_lum_revC[lux_loop];
		int m_gray[AMS628RF01_TP_MAX] = { 0 };
		s32 gamma_tmp[AMS628RF01_GAMMA_TMP_LEN] = { 0 };
		u8 gamma_u8[AMS628RF01_GAMMA_TMP_LEN];
		const u32 *coeff = (cd < 420) ? ams628rf01_candela_coeff_2p15 :
						ams628rf01_candela_coeff_2p2;

		m_gray[TP_VT] = 0;
		m_gray[TP_V1] = 1;
		for (i = TP_V7; i < AMS628RF01_TP_MAX; i++) {
			u64 L = (u64)coeff[ams628rf01_inflection_v[i]] * (u64)base_level;

			m_gray[i] = ams628rf01_search_curve(L);
		}
		for (i = TP_V255; i >= TP_V7; i--)
			m_gray[i] += ams628rf01_gradation_offset_revC[lux_loop][TP_V255 - i];

		cnt = 0;
		for (j = 0; j < 3; j++) {
			u64 code = ams628rf01_v255_code_calc(
				vreg, st->gray[m_gray[TP_V255]][j],
				ams628rf01_fraction[TP_V255]);

			gamma_tmp[cnt++] = (code & 0xff00) >> 8;
			gamma_tmp[cnt++] = code & 0xff;
		}
		for (i = TP_V203; i >= TP_V11; i--) {
			for (j = 0; j < 3; j++) {
				gamma_tmp[cnt++] = (s32)ams628rf01_other_code_calc(
					st->rgb_output[TP_VT][j],
					st->gray[m_gray[i]][j],
					st->gray[m_gray[i + 1]][j],
					ams628rf01_fraction[i]);
			}
		}
		for (i = TP_V7; i >= TP_V1; i--) {
			for (j = 0; j < 3; j++) {
				gamma_tmp[cnt++] = (s32)ams628rf01_other_code_calc(
					vreg,
					st->gray[m_gray[i]][j],
					st->gray[m_gray[i + 1]][j],
					ams628rf01_fraction[i]);
			}
		}
		gamma_tmp[cnt++] = ams628rf01_center_gamma[TP_VT][1];
		gamma_tmp[cnt++] = ams628rf01_center_gamma[TP_VT][2];

		for (i = 0; i < AMS628RF01_RGB_COMP_CNT; i++) {
			s32 rgb_off = ams628rf01_rgb_offset_revC[lux_loop][i];

			if (i < 3) {
				s32 v255 = (gamma_tmp[i * 2] << 8) | gamma_tmp[i * 2 + 1];

				v255 += rgb_off;
				gamma_tmp[i * 2] = (v255 / 256) & 0xff;
				gamma_tmp[i * 2 + 1] = v255 & 0xff;
			} else {
				gamma_tmp[i + 3] += rgb_off;
			}
		}

		cnt = 0;
		for (j = 0; j < 3; j++) {
			s32 v255 = (gamma_tmp[cnt] << 8) | gamma_tmp[cnt + 1];

			v255 -= st->mtp[TP_V255][j];
			gamma_tmp[cnt] = (v255 / 256) & 0xff;
			gamma_tmp[cnt + 1] = v255 & 0xff;
			cnt += 2;
		}
		for (i = TP_V203; i >= TP_V1; i--) {
			for (j = 0; j < 3; j++) {
				gamma_tmp[cnt] = ams628rf01_clamp_u8(gamma_tmp[cnt] - st->mtp[i][j]);
				cnt++;
			}
		}

		for (i = 0; i < AMS628RF01_GAMMA_TMP_LEN; i++)
			gamma_u8[i] = (u8)gamma_tmp[i];

		ams628rf01_pack_ca_payload(gamma_u8, st->gamma_lut[lux_loop]);
	}

	/* 5. Max normal lux (420 cd) matches stock set_max_lux_table() */
	for (i = 0, j = 0; i < 6; i += 2, j++) {
		max_lux_table[i] = (ams628rf01_center_gamma[TP_V255][j] & 0xf00) >> 8;
		max_lux_table[i + 1] = ams628rf01_center_gamma[TP_V255][j] & 0xff;
	}
	for (i = 6, j = 0; i < AMS628RF01_GAMMA_TMP_LEN; i++, j++)
		max_lux_table[i] = (u8)ams628rf01_center_gamma[AMS628RF01_TP_MAX - i / 3][j % 3];

	ams628rf01_pack_ca_payload(max_lux_table, st->gamma_lut[AMS628RF01_LUMINANCE_MAX - 1]);

	/* 6. Unpack 0xB3 HBM OTP and interpolate 443..600 cd */
	hbm_payload[0] = (hbm_b3[0] & 0x04) >> 2;
	hbm_payload[1] = hbm_b3[2];
	hbm_payload[2] = (hbm_b3[0] & 0x02) >> 1;
	hbm_payload[3] = hbm_b3[3];
	hbm_payload[4] = (hbm_b3[0] & 0x01) >> 0;
	hbm_payload[5] = hbm_b3[4];
	for (i = 6, j = 5; i < AMS628RF01_GAMMA_CMD_LEN; i++, j++)
		hbm_payload[i] = hbm_b3[j];

	for (i = 0, j = 0; j < AMS628RF01_GAMMA_CMD_LEN;) {
		if (j < 6) {
			hbm_gamma[i++] = (hbm_payload[j] << 8) + hbm_payload[j + 1];
			j += 2;
		} else {
			hbm_gamma[i++] = hbm_payload[j++];
		}
	}
	for (i = 0, j = 0; j < AMS628RF01_GAMMA_CMD_LEN;) {
		if (j < 6) {
			max_gamma[i++] = (max_lux_table[j] << 8) + max_lux_table[j + 1];
			j += 2;
		} else {
			max_gamma[i++] = max_lux_table[j++];
		}
	}

	{
		int normal_max = ams628rf01_candela_map[AMS628RF01_LUMINANCE_MAX - 1].cd;

		for (lux_loop = 0; lux_loop < AMS628RF01_HBM_STEPS; lux_loop++) {
			u8 hbm_tmp[AMS628RF01_GAMMA_TMP_LEN] = { 0 };
			int rate = (((int)ams628rf01_hbm_candela_map[lux_loop].cd - normal_max) *
				    (1 << AMS628RF01_BIT_SHIFT)) /
				   (AMS628RF01_HBM_MAX_CD - normal_max);

			for (i = 0; i < 30; i++) {
				int val = (lux_loop == AMS628RF01_HBM_STEPS - 1) ?
					  hbm_gamma[i] :
					  max_gamma[i] +
					  ((hbm_gamma[i] - max_gamma[i]) * rate) /
					  (1 << AMS628RF01_BIT_SHIFT);

				if (i < 3) {
					hbm_tmp[i * 2] = (val & 0xf00) >> 8;
					hbm_tmp[i * 2 + 1] = val & 0xff;
				} else {
					hbm_tmp[i + 3] = (u8)val;
				}
			}
			ams628rf01_pack_ca_payload(hbm_tmp, st->hbm_gamma_lut[lux_loop]);
		}
	}
}

#endif /* _PANEL_SAMSUNG_AMS628RF01_SMARTDIM_H_ */
